"""Hardware-isolated tests: every socket opened by these tests is a fake."""
import errno
import math
from pathlib import Path
import socket
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import wheel_odometry_can as adapter


class Clock:
    def __init__(self):
        self.now = 1000.0
        self.wall_offset_ns = 1_700_000_000_000_000_000

    def mono(self):
        return self.now

    def wall(self):
        return self.wall_offset_ns + round(self.now * 1e9)

    def advance(self, dt):
        self.now += dt


class ReceiveOnlySocket:
    """Deliberately has no send, sendto or write operation."""
    def __init__(self, incoming=(), bind_error=None):
        self.incoming = list(incoming)
        self.bind_error = bind_error
        self.options = []
        self.closed = False
        self.receives = 0

    def setsockopt(self, *args):
        self.options.append(args)

    def bind(self, address):
        self.address = address
        if self.bind_error:
            raise self.bind_error

    def setblocking(self, value):
        self.blocking = value

    def recvmsg(self, size, ancsize, flags):
        self.receives += 1
        assert size == adapter.FRAME.size
        assert ancsize >= adapter.STAMP.size
        assert flags == socket.MSG_DONTWAIT
        if not self.incoming:
            raise BlockingIOError(errno.EAGAIN, 'no more data')
        entry = self.incoming.pop(0)
        if isinstance(entry, BaseException):
            raise entry
        return entry

    def close(self):
        self.closed = True


class PassiveWheelFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.zeros = [.1, -.2, .3, -.4]
        self.feedback = adapter.PassiveWheelFeedback(
            self.zeros, clock=self.clock.mono, wall_clock_ns=self.clock.wall)
        # Unpatched hardware access fails even if a regression tries to open it.
        self.hardware_guard = patch.object(adapter.socket, 'socket',
                                            side_effect=AssertionError('real hardware forbidden'))
        self.hardware_guard.start()
        self.addCleanup(self.hardware_guard.stop)

    def stamp(self, age=0.):
        ns = self.clock.wall() - round(age * 1e9)
        return [(socket.SOL_SOCKET, adapter.SO_TIMESTAMPNS,
                 adapter.STAMP.pack(ns // 1_000_000_000, ns % 1_000_000_000))]

    @staticmethod
    def drive(node=0x581, index=0x606C, sub=3, value=(-10, 20), command=0x43):
        payload = struct.pack('<hh', *value) if isinstance(value, (tuple, list)) else int(value).to_bytes(
            4, 'little', signed=value < 0)
        return adapter.FRAME.pack(node, 8, bytes([command, index & 255, index >> 8, sub]) + payload)

    @staticmethod
    def steer(motor=0x65, raw=32767, fault=0, mode=2, msg_type=2, host=255):
        cid = adapter.EFF | (msg_type << 24) | (mode << 22) | (fault << 16) | (motor << 8) | host
        return adapter.FRAME.pack(cid, 8, struct.pack('>HHHH', raw, 32767, 32767, 250))

    def receive(self, frame, interface='can3', age=0., ancillary=None, flags=0):
        return self.feedback.ingest(interface, frame,
                                    self.stamp(age) if ancillary is None else ancillary, flags)

    def fresh(self, age=0., omit=(), front=(-10, 20), rear=(-30, -40)):
        for motor in adapter.STEER_IDS:
            if ('steer', motor) not in omit:
                self.receive(self.steer(motor), 'can2', age)
        for node, speed in zip(adapter.DRIVE_IDS, (front, rear)):
            if ('rpm', node) not in omit:
                self.receive(self.drive(node, value=speed), age=age)
            if ('fault', node) not in omit:
                self.receive(self.drive(node, 0x603F, 0, 0), age=age)

    def test_constructor_does_not_open_hardware_and_validates_configuration(self):
        adapter.PassiveWheelFeedback([0, 0, 0, 0])
        for zeros in ([], [0, 0, 0], [0, 0, 0, True], [0, 0, 0, math.nan], [0, 0, 0, math.inf]):
            with self.subTest(zeros=zeros), self.assertRaises(ValueError):
                adapter.PassiveWheelFeedback(zeros)
        with self.assertRaises(ValueError):
            adapter.PassiveWheelFeedback([0] * 4, can_steer='can2', can_drive='can2')

    def test_no_samples_are_missing_instead_of_invented_zero(self):
        s = self.feedback.snapshot()
        self.assertFalse(s['valid'])
        for name, size in [('raw_rpm_0p1', 4), ('wheel_rpm', 4), ('steering_rad', 4),
                           ('source_times_s', 8), ('encoder_counts', 4)]:
            self.assertEqual(s[name], [None] * size)
        self.assertIsNone(s['sample_time_s'])

    def test_physical_rpm_mapping_has_front_swap_and_preserves_sub_rpm(self):
        self.fresh(front=(-5, 7), rear=(-9, 11))
        s = self.feedback.snapshot()
        self.assertTrue(s['valid'], s['reason'])
        self.assertEqual(s['raw_rpm_0p1'], [-5, 7, -9, 11])
        self.assertEqual(s['wheel_rpm'], [.7, .5, .9, -1.1])
        self.assertEqual(s['source_times_s'], [self.clock.now] * 8)
        self.assertEqual(s['reason'], 'OK')
        self.assertFalse(s['encoder_valid'])  # Optional, not fabricated.

    def test_zero_speed_is_a_real_sample_and_reversal_keeps_sign(self):
        self.fresh()
        self.clock.advance(.01)
        self.fresh(front=(100, -200), rear=(300, 400))
        self.assertEqual(self.feedback.snapshot()['wheel_rpm'], [-20., -10., -30., -40.])
        self.clock.advance(.01)
        self.fresh(front=(0, 0), rear=(0, 0))
        self.assertEqual(self.feedback.snapshot()['wheel_rpm'], [0.] * 4)
        self.assertTrue(self.feedback.snapshot()['valid'])

    def test_steering_decode_raw_zero_and_wrap_are_physical_order(self):
        self.fresh(omit={('steer', m) for m in adapter.STEER_IDS})
        raw_values = [0, 32767, 65534, 65535]
        for motor, raw in zip(adapter.STEER_IDS, raw_values):
            self.assertTrue(self.receive(self.steer(motor, raw=raw), 'can2'))
        s = self.feedback.snapshot()
        for i, raw in enumerate(raw_values):
            expected_raw = (raw / 32767. - 1.) * 4 * math.pi
            self.assertAlmostEqual(s['raw_steering_rad'][i], expected_raw)
            self.assertAlmostEqual(s['steering_rad'][i], adapter.wrap_to_pi(expected_raw - self.zeros[i]))
            self.assertGreaterEqual(s['steering_rad'][i], -math.pi)
            self.assertLess(s['steering_rad'][i], math.pi)

    def test_every_missing_wheel_or_hub_blocks_validity(self):
        for key in ([('steer', m) for m in adapter.STEER_IDS] +
                    [('rpm', n) for n in adapter.DRIVE_IDS] +
                    [('fault', n) for n in adapter.DRIVE_IDS]):
            with self.subTest(key=key):
                self.feedback.samples.clear()
                self.fresh(omit={key})
                self.assertFalse(self.feedback.snapshot()['valid'])

    def test_encoder_permutation_raw_sign_and_i32_boundaries(self):
        self.fresh()
        channels = [(0x581, 1, -2147483648), (0x581, 2, 2147483647),
                    (0x582, 1, -123), (0x582, 2, 456)]
        for node, sub, count in channels:
            self.assertTrue(self.receive(self.drive(node, 0x6064, sub, count)))
        s = self.feedback.snapshot()
        self.assertEqual(s['encoder_counts'], [2147483647, -2147483648, -123, 456])
        self.assertEqual(s['encoder_source_times_s'], [self.clock.now] * 4)
        self.assertTrue(s['encoder_valid'])
        self.clock.advance(.26)
        self.fresh()
        self.assertTrue(self.feedback.snapshot()['valid'])
        self.assertFalse(self.feedback.snapshot()['encoder_valid'])

    def test_kernel_timestamps_not_poll_time_determine_age_and_sample_time(self):
        self.fresh(age=.08)
        self.receive(self.drive(0x581, value=(-11, 21)), age=.03)
        s = self.feedback.snapshot()
        expected = [self.clock.now - .03] * 2 + [self.clock.now - .08] * 6
        for actual, wanted in zip(s['source_times_s'], expected):
            self.assertAlmostEqual(actual, wanted)
        self.assertAlmostEqual(s['sample_time_s'], self.clock.now - .08)
        self.assertAlmostEqual(s['max_age_s'], .08)
        self.assertAlmostEqual(s['skew_s'], .05)
        self.clock.advance(.18)
        s = self.feedback.snapshot()
        self.assertFalse(s['valid'])
        self.assertIn('STALE_OR_FUTURE_WHEEL_FEEDBACK', s['reason'])

    def test_source_skew_blocks_even_when_each_sample_fresh(self):
        self.fresh(age=.15)
        self.assertTrue(self.receive(self.drive(0x581), age=.01))
        s = self.feedback.snapshot()
        self.assertFalse(s['valid'])
        self.assertIn('WHEEL_FEEDBACK_SKEW', s['reason'])
        self.assertAlmostEqual(s['skew_s'], .14)

    def test_freshness_expiry_is_not_refreshed_by_snapshot(self):
        self.fresh()
        self.assertTrue(self.feedback.snapshot(self.clock.now + .249)['valid'])
        self.assertFalse(self.feedback.snapshot(self.clock.now + .251)['valid'])
        self.assertEqual(self.feedback.snapshot()['source_times_s'], [self.clock.now] * 8)
        for invalid in (math.nan, math.inf, True, 'now'):
            with self.assertRaises(ValueError):
                self.feedback.snapshot(invalid)

    def test_drive_fault_rejects_current_state_then_recovers(self):
        self.fresh()
        self.clock.advance(.01)
        self.receive(self.drive(0x581, 0x603F, 0, 0x80000001))
        s = self.feedback.snapshot()
        self.assertFalse(s['valid'])
        self.assertIn('DRIVE_FAULT', s['reason'])
        self.assertEqual(s['fault_codes']['front'], 0x80000001)
        self.clock.advance(.01)
        self.receive(self.drive(0x581, 0x603F, 0, 0))
        self.assertTrue(self.feedback.snapshot()['valid'])

    def test_steering_fault_recovers_without_reopen(self):
        self.fresh()
        self.clock.advance(.01)
        self.receive(self.steer(0x67, fault=0x21), 'can2')
        self.assertIn('STEERING_FAULT', self.feedback.snapshot()['reason'])
        self.assertEqual(self.feedback.snapshot()['fault_codes']['steering'], [0, 0, 0x21, 0])
        self.clock.advance(.01)
        self.receive(self.steer(0x67), 'can2')
        self.assertTrue(self.feedback.snapshot()['valid'])

    def test_stale_fault_status_blocks_fresh_motion_data(self):
        self.fresh()
        self.clock.advance(.26)
        self.fresh(omit={('fault', 0x581)})
        s = self.feedback.snapshot()
        self.assertFalse(s['valid'])
        self.assertIn('STALE_OR_FUTURE_DRIVE_FAULT_STATUS', s['reason'])

    def test_parameter_reply_never_refreshes_type2_steering(self):
        self.fresh()
        self.clock.advance(.24)
        for motor in adapter.STEER_IDS:
            self.assertFalse(self.receive(self.steer(motor, msg_type=17), 'can2'))
        self.fresh(omit={('steer', m) for m in adapter.STEER_IDS})
        self.clock.advance(.02)
        self.assertIn('STALE_OR_FUTURE_WHEEL_FEEDBACK', self.feedback.snapshot()['reason'])
        self.assertEqual(self.feedback.snapshot()['source_times_s'][4:], [1000.] * 4)

    def test_echo_truncation_fd_rtr_error_and_unknown_frames_are_rejected(self):
        good = self.drive()
        cid, length, data = adapter.FRAME.unpack(good)
        cases = [(good, 'can3', socket.MSG_DONTROUTE),
                 (good, 'can3', socket.MSG_TRUNC), (good, 'can3', socket.MSG_CTRUNC),
                 (good + bytes(56), 'can3', 0), (good[:-1], 'can3', 0),
                 (adapter.FRAME.pack(cid, 7, data), 'can3', 0),
                 (adapter.FRAME.pack(cid | adapter.RTR, 8, data), 'can3', 0),
                 (adapter.FRAME.pack(cid | adapter.ERR, 8, data), 'can3', 0),
                 (adapter.FRAME.pack(cid | adapter.EFF, 8, data), 'can3', 0),
                 (self.drive(node=0x583), 'can3', 0), (good, 'can0', 0),
                 (self.steer(motor=0x69), 'can2', 0),
                 (self.steer(msg_type=1), 'can2', 0),
                 (self.drive(index=0x6077), 'can3', 0),
                 (self.drive(command=0x80), 'can3', 0)]
        for frame, interface, flags in cases:
            with self.subTest(interface=interface, flags=flags, frame=frame.hex()):
                self.assertFalse(self.receive(frame, interface, flags=flags))
                self.assertEqual(self.feedback.accepted_frames, 0)
        self.assertEqual(self.feedback.samples, {})

    def test_timestamp_is_mandatory_unique_and_well_formed(self):
        malformed = [[], self.stamp() * 2,
                     [(socket.SOL_SOCKET, adapter.SO_TIMESTAMPNS, bytes(3))],
                     [(socket.SOL_SOCKET, adapter.SO_TIMESTAMPNS, adapter.STAMP.pack(1, 1_000_000_000))],
                     [(socket.SOL_SOCKET, adapter.SO_TIMESTAMPNS, adapter.STAMP.pack(-1, 0))]]
        for ancillary in malformed:
            with self.subTest(ancillary=ancillary):
                self.assertFalse(self.receive(self.drive(), ancillary=ancillary))
        self.assertEqual(self.feedback.samples, {})

    def test_queued_old_or_future_frames_cannot_refresh_feedback(self):
        for age, reason in ((.251, 'QUEUED_FEEDBACK_TOO_OLD'), (-.002, 'FUTURE_KERNEL_TIMESTAMP')):
            self.assertFalse(self.receive(self.drive(), age=age))
            self.assertEqual(self.feedback.last_rejection, reason)
        self.assertEqual(self.feedback.samples, {})

    def test_duplicate_and_regressed_timestamps_do_not_change_value_or_time(self):
        self.assertTrue(self.receive(self.drive(), age=.04))
        initial = dict(self.feedback.samples[('rpm', 0x581)])
        for age in (.04, .05):
            self.assertFalse(self.receive(self.drive(value=(123, 456)), age=age))
            self.assertEqual(self.feedback.samples[('rpm', 0x581)], initial)

    def test_wall_clock_step_invalidates_all_cached_state_then_recovers(self):
        self.fresh()
        self.assertTrue(self.feedback.snapshot()['valid'])
        self.clock.wall_offset_ns += 1_000_000_000
        self.assertFalse(self.receive(self.drive()))
        self.assertEqual(self.feedback.last_rejection, 'RECEIVE_CLOCK_DISCONTINUITY')
        self.assertFalse(self.feedback.snapshot()['valid'])
        self.assertEqual(self.feedback.samples, {})
        self.fresh()
        self.assertTrue(self.feedback.snapshot()['valid'])

    def open_fakes(self, *sockets):
        with patch.object(adapter.socket, 'socket', side_effect=sockets) as factory:
            self.feedback.open()
            self.assertEqual(factory.call_count, 2)
        return sockets

    def test_open_installs_rx_filters_without_err_mask_or_transmissions(self):
        steer, drive = self.open_fakes(ReceiveOnlySocket(), ReceiveOnlySocket())
        for sock, interface in ((steer, 'can2'), (drive, 'can3')):
            self.assertEqual(sock.address, (interface,))
            self.assertFalse(sock.blocking)
            self.assertIn((socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0), sock.options)
            self.assertIn((socket.SOL_SOCKET, adapter.SO_TIMESTAMPNS, 1), sock.options)
            filters = next(v for level, opt, v in sock.options if
                           level == socket.SOL_CAN_RAW and opt == socket.CAN_RAW_FILTER)
            decoded = list(struct.iter_unpack('=II', filters))
            self.assertEqual(len(decoded), 4 if interface == 'can2' else 2)
            for can_id, mask in decoded:
                self.assertEqual(mask & adapter.ERR, 0)
                self.assertTrue(mask & adapter.EFF)
                self.assertTrue(mask & adapter.RTR)
                if interface == 'can2':
                    self.assertEqual(mask, 0xDF00FF00)
                    self.assertEqual((can_id >> 24) & 31, 2)
                    self.assertIn((can_id >> 8) & 255, adapter.STEER_IDS)
                else:
                    self.assertEqual(mask, 0xC00007FF)
                    self.assertIn(can_id, adapter.DRIVE_IDS)
        with self.assertRaises(RuntimeError):
            self.feedback.open()
        self.feedback.close()
        self.assertTrue(steer.closed and drive.closed)

    def test_partial_open_error_closes_both_sockets_and_raises(self):
        steer = ReceiveOnlySocket()
        drive = ReceiveOnlySocket(bind_error=OSError(errno.ENODEV, 'no can3'))
        with patch.object(adapter.socket, 'socket', side_effect=[steer, drive]), self.assertRaises(OSError):
            self.feedback.open()
        self.assertTrue(steer.closed and drive.closed)
        self.assertEqual(self.feedback.sockets, {})

    def test_poll_receives_both_buses_and_counts_only_new_valid_samples(self):
        steering_packets = [(self.steer(m), self.stamp(), 0, ('can2',)) for m in adapter.STEER_IDS]
        drive_packets = []
        for node in adapter.DRIVE_IDS:
            for frame in (self.drive(node), self.drive(node, 0x603F, 0, 0)):
                drive_packets.append((frame, self.stamp(), 0, ('can3',)))
        steering_packets.insert(0, InterruptedError(errno.EINTR, 'interrupt'))
        drive_packets.append(drive_packets[0])  # Duplicate must not freshen.
        self.open_fakes(ReceiveOnlySocket(steering_packets), ReceiveOnlySocket(drive_packets))
        self.assertEqual(self.feedback.poll(), 8)
        self.assertTrue(self.feedback.snapshot()['valid'])
        self.assertEqual(self.feedback.poll(), 0)
        self.assertEqual(self.feedback.accepted_frames, 8)

    def test_poll_is_bounded_when_bus_remains_busy(self):
        packet = (self.steer(), self.stamp(), 0, ('can2',))
        steer, drive = self.open_fakes(ReceiveOnlySocket([packet] * 300), ReceiveOnlySocket())
        self.assertEqual(self.feedback.poll(), 1)
        self.assertEqual(steer.receives, 256)
        self.assertEqual(drive.receives, 1)

    def test_network_error_raises_and_invalidates_cached_data(self):
        steer, drive = self.open_fakes(ReceiveOnlySocket(), ReceiveOnlySocket([
            OSError(errno.ENETDOWN, 'CAN removed')]))
        self.fresh()
        with self.assertRaises(OSError):
            self.feedback.poll()
        self.assertTrue(steer.closed and drive.closed)
        self.assertFalse(self.feedback.snapshot()['valid'])
        with self.assertRaises(RuntimeError):
            self.feedback.poll()

    def test_close_and_reopen_do_not_reuse_prior_connection_state(self):
        self.open_fakes(ReceiveOnlySocket(), ReceiveOnlySocket())
        self.fresh()
        self.assertTrue(self.feedback.snapshot()['valid'])
        self.feedback.close()
        self.assertFalse(self.feedback.snapshot()['valid'])
        self.open_fakes(ReceiveOnlySocket(), ReceiveOnlySocket())
        self.assertFalse(self.feedback.snapshot()['valid'])


if __name__ == '__main__':
    unittest.main()
