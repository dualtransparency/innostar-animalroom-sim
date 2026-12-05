"""Offline hand safety tests: only fake sockets and supplied feedback."""
import copy
from dataclasses import FrozenInstanceError
from pathlib import Path
import socket
import struct
import sys
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import hand_flex_trial as trial


class Sink:
    def __init__(self):
        self.sent = []
        self.sent_times = []
        self.replies = []
        self.auto_reply = False
        self.drop = 0

    def send(self, frame):
        self.sent.append(frame)
        self.sent_times.append(time.monotonic())
        if self.auto_reply and frame[4] == 1:
            if self.drop:
                self.drop -= 1
            else:
                code = frame[8]
                values = [254]*6 if code == 1 else ([30]*6 if code == 0x33 else [0]*6)
                response = struct.pack('=IB3x8s', struct.unpack_from('=I', frame)[0], 7, bytes([code]+values))
                self.replies.append(response)
        return len(frame)

    def recvmsg(self, *_):
        if not self.replies:
            raise BlockingIOError
        stamp = time.time_ns()
        anc = [(socket.SOL_SOCKET, 35, struct.pack('ll', stamp//1_000_000_000, stamp%1_000_000_000))]
        return self.replies.pop(0), anc, 0, None


class HandFlexTests(unittest.TestCase):
    def setUp(self):
        self.w = trial.HandWire.__new__(trial.HandWire)
        self.w.sockets = {b: Sink() for b in trial.HANDS}
        self.w.origins = {b: [254, 255, 254, 254, 254, 254] for b in trial.HANDS}
        self.w.previous = copy.deepcopy(self.w.origins)
        self.w.last_write = {}
        self.w.last_tx = {}
        self.w.poll_index = 0
        self.w.samples = {}
        self.refresh()

    def refresh(self):
        now = time.monotonic()
        for b in trial.HANDS:
            for c, values in ((1, self.w.previous[b]), (0x33, [30]*6), (0x35, [0]*6)):
                self.w.samples[(b, c)] = (list(values), now)

    def test_motion_limits_are_immutable_bounded_and_default_is_unchanged(self):
        self.assertEqual(self.w.motion_limits, trial.HandMotionLimits(1, 2))
        fast = trial.HandMotionLimits(max_step=3, max_lead=6)
        with self.assertRaises(FrozenInstanceError):
            fast.max_step = 1
        with self.assertRaises(AttributeError):
            self.w.motion_limits = fast
        for step, lead in ((0, 2), (4, 6), (1, 7), (3, 2), (True, 2), (1, 2.0)):
            with self.subTest(step=step, lead=lead), self.assertRaises(RuntimeError):
                trial.HandMotionLimits(step, lead)
        self.w._motion_limits = fast
        other = trial.HandWire.__new__(trial.HandWire)
        self.assertEqual(other.motion_limits, trial.HandMotionLimits(1, 2))
        self.assertEqual(trial.limited_target([222], [254], [254]), [253])
        self.assertEqual(trial.limited_target([222], [254], [254], fast), [251])
        # Invalid constructor arguments are rejected before any device lookup.
        with patch.object(trial.socket, 'socket', side_effect=AssertionError('No device access')):
            with self.assertRaisesRegex(RuntimeError, 'Invalid hand motion limits'):
                trial.HandWire(motion_limits={'max_step': 3})

    def test_fast_instance_enforces_step_lead_range_and_same_write_period(self):
        self.w._motion_limits = trial.HandMotionLimits(3, 6)
        target = [254, 255, 251, 251, 251, 251]
        self.w.send('can0', bytes([1]+target))
        with self.assertRaisesRegex(RuntimeError, '50 ms'):
            self.w.send('can0', bytes([1, 254, 255, 248, 248, 248, 248]))
        self.w.last_write.clear()
        with self.assertRaisesRegex(RuntimeError, 'step'):
            self.w.send('can0', bytes([1, 254, 255, 247, 251, 251, 251]))
        self.w.previous['can0'][2] = 248
        with self.assertRaisesRegex(RuntimeError, 'ahead'):
            self.w.send('can0', bytes([1, 254, 255, 247, 251, 251, 251]))
        self.w.previous['can0'][2] = 223
        self.w.samples[('can0', 1)] = ([254, 255, 223, 254, 254, 254], time.monotonic())
        with self.assertRaisesRegex(RuntimeError, 'envelope'):
            self.w.send('can0', bytes([1, 254, 255, 221, 251, 251, 251]))

    def test_fast_32_code_per_second_plan_with_ten_hz_measured_feedback(self):
        limits = trial.HandMotionLimits(3, 6)
        previous = actual = 254
        targets = []
        for i in range(45):  # 1 s close, 0.2 s hold, 1 s return.
            t = i*.05
            desired = round(254-min(32, 32*t) if t <= 1.2 else 222+min(32, 32*(t-1.2)))
            if i % 2 == 0:
                actual = previous  # Ideal plant observed only every 100 ms.
            target = trial.limited_target([desired], [previous], [actual], limits)[0]
            self.assertLessEqual(abs(target-previous), 3)
            self.assertLessEqual(abs(target-actual), 6)
            self.assertLessEqual(abs(desired-actual), 8)
            self.assertTrue(222 <= target <= 254)
            targets.append(target)
            previous = target
        self.assertEqual(min(targets), 222)
        self.assertEqual(targets[-1], 254)
        # Absent new feedback, it cannot advance beyond the final six-code lead.
        for _ in range(30):
            previous = trial.limited_target([222], [previous], [254], limits)[0]
        self.assertEqual(previous, 248)

    def test_fast_instance_keeps_fault_staleness_and_frame_whitelist(self):
        self.w._motion_limits = trial.HandMotionLimits(3, 6)
        for code, values, age in ((0x35, [1]*6, 0), (0x33, [45]*6, 0),
                                  (1, [254]*6, .21), (0x35, [0]*6, .51)):
            self.refresh()
            self.w.samples[('can0', code)] = (values, time.monotonic()-age)
            with self.assertRaises(RuntimeError):
                self.w.send('can0', bytes([1, 254, 255, 251, 251, 251, 251]))
        for payload in (bytes([2]+[30]*6), bytes([5]+[30]*6), b'\x36'):
            with self.assertRaises(RuntimeError):
                self.w.send('can0', payload)

    def test_position_frame_classic_and_preserves_thumbs(self):
        self.w.send('can0', bytes([1, 254, 255, 253, 253, 253, 253]))
        f = self.w.sockets['can0'].sent[-1]
        self.assertEqual(len(f), 16)
        self.assertEqual(struct.unpack_from('=IB', f), (0x28, 7))
        self.assertEqual(f[8:15], bytes([1, 254, 255, 253, 253, 253, 253]))

    def test_whitelist_rejects_settings_arm_commands_and_bad_bus(self):
        for payload in (bytes([2]+[30]*6), bytes([5]+[30]*6), b'\xff'*8, b'\x36', bytes([1]*6)):
            with self.assertRaises(RuntimeError):
                self.w.send('can0', payload)
        with self.assertRaises(RuntimeError):
            self.w.send('can2', b'\x01')

    def test_poll_staggers_one_read_per_hand_and_never_writes_positions(self):
        before = copy.deepcopy(self.w.previous)
        for sink in self.w.sockets.values():
            sink.auto_reply = True
        expected = [1, 0x33, 1, 0x35] * 2
        with patch.object(trial.select, 'select', return_value=([], [], [])):
            for turn, code in enumerate(expected, 1):
                self.w.poll()
                for bus, sink in self.w.sockets.items():
                    self.assertEqual(len(sink.sent), turn, 'Only one query per hand per poll')
                    frame = sink.sent[-1]
                    self.assertEqual(struct.unpack_from('=IB', frame), (trial.HANDS[bus], 1))
                    self.assertEqual(frame[8], code)
                    self.assertEqual(frame[9:], b'\x00' * 7)
        for sink in self.w.sockets.values():
            codes = [frame[8] for frame in sink.sent]
            self.assertEqual([i for i, c in enumerate(codes) if c == 1], [0, 2, 4, 6])
            self.assertEqual([i for i, c in enumerate(codes) if c == 0x33], [1, 5])
            self.assertEqual([i for i, c in enumerate(codes) if c == 0x35], [3, 7])
        self.assertEqual(self.w.previous, before)
        self.assertEqual(self.w.last_write, {})

    def test_every_same_bus_frame_obeys_eight_ms_gap(self):
        self.w.query('can0', 0x33)
        self.w.send('can0', bytes([1]+self.w.previous['can0']))
        self.w.query('can0', 0x35)
        stamps = self.w.sockets['can0'].sent_times
        self.assertTrue(all(b-a >= trial.BUS_SEND_GAP for a, b in zip(stamps, stamps[1:])))

    def test_poll_retries_only_missing_hand_and_waits_for_its_reply(self):
        for sink in self.w.sockets.values():
            sink.auto_reply = True
        self.w.sockets['can1'].drop = 1
        def select_fake(_r, _w, _e, timeout):
            time.sleep(timeout)
            return [], [], []
        with patch.object(trial.select, 'select', side_effect=select_fake):
            self.assertEqual(self.w.poll(), set())
        self.assertEqual(len(self.w.sockets['can0'].sent), 1)
        self.assertEqual(len(self.w.sockets['can1'].sent), 2)
        self.assertTrue(all(f[4] == 1 for s in self.w.sockets.values() for f in s.sent))
        stamps = self.w.sockets['can1'].sent_times
        self.assertGreaterEqual(stamps[1]-stamps[0], trial.BUS_SEND_GAP)

    def test_poll_missing_field_times_out_without_overwriting_feedback(self):
        before = copy.deepcopy(self.w.samples)
        def select_fake(_r, _w, _e, timeout):
            time.sleep(timeout)
            return [], [], []
        start = time.monotonic()
        with patch.object(trial.select, 'select', side_effect=select_fake):
            self.assertEqual(self.w.poll(), set(trial.HANDS))
        self.assertLess(time.monotonic()-start, .1)
        self.assertEqual(self.w.samples, before)
        self.assertTrue(all(len(s.sent) == 2 for s in self.w.sockets.values()))
        self.assertEqual(self.w.last_write, {})

    def test_step_range_lead_and_update_rate(self):
        for values in ([254,255,252,254,254,254], [253,255,254,254,254,254], [254,255,221,254,254,254]):
            with self.assertRaises(RuntimeError):
                self.w.send('can0', bytes([1]+values))
        self.w.previous['can0'][2] = 250
        with self.assertRaises(RuntimeError):
            self.w.send('can0', bytes([1,254,255,249,254,254,254]))
        self.w.previous['can0'] = list(self.w.origins['can0'])
        self.w.send('can0', bytes([1]+self.w.previous['can0']))
        with self.assertRaises(RuntimeError):
            self.w.send('can0', bytes([1]+self.w.previous['can0']))

    def test_fault_temperature_stale_or_missing_blocks_position(self):
        for code, values, age in ((0x35,[1,0,0,0,0,0],0), (0x33,[45]*6,0), (1,[254]*6,.21), (0x35,[0]*6,.51)):
            self.refresh()
            self.w.samples[('can0',code)] = (values,time.monotonic()-age)
            with self.assertRaises(RuntimeError):
                self.w.send('can0', bytes([1]+self.w.previous['can0']))
        self.refresh()
        del self.w.samples[('can0',0x33)]
        with self.assertRaises(RuntimeError):
            self.w.health('can0')

    def test_echo_excluded_and_kernel_time_kept(self):
        payload = bytes([1,254,255,253,253,253,253])
        frame = struct.pack('=IB3x8s',0x28,7,payload)
        old = copy.deepcopy(self.w.samples)
        with self.assertRaisesRegex(RuntimeError, 'Competing local'):
            self.w.ingest('can0',frame,[],socket.MSG_DONTROUTE)
        self.w.ingest('can0',struct.pack('=IB3x8s',0x28,1,b'\x01'),[],socket.MSG_DONTROUTE)
        self.assertEqual(self.w.samples,old)
        stamp = time.time_ns()-300_000_000
        anc=[(socket.SOL_SOCKET,35,struct.pack('ll',stamp//1_000_000_000,stamp%1_000_000_000))]
        self.w.ingest('can0',frame,anc,0)
        self.assertEqual(self.w.samples[('can0',1)][0],list(payload[1:]))
        with self.assertRaises(RuntimeError):
            self.w.health('can0')

    def test_actual_and_commanded_ranges_remain_independent(self):
        measured, commanded = {}, {}
        trial.record_range(measured, 'can0', [254]*6)
        trial.record_range(commanded, 'can0', [254]*6)
        trial.record_range(commanded, 'can0', [254,254,222,222,222,222])
        self.assertEqual(measured['can0']['min'], [254]*6)
        self.assertEqual(commanded['can0']['min'][2:], [222]*4)

    def test_profile_two_returns_and_bounded_rate(self):
        origin = self.w.origins['can0']
        previous = trial.planned(0,origin)
        for i in range(1,561):
            current=trial.planned(i*.05,origin)
            self.assertEqual(current[:2],origin[:2])
            self.assertTrue(all(222<=v<=254 for v in current[2:]))
            self.assertTrue(all(abs(a-b)<=1 for a,b in zip(current,previous)))
            previous=current
        for t in (0,14,28,100):
            self.assertEqual(trial.planned(t,origin),origin)

    def test_arm_gate(self):
        record={'online':True,'phase':'hold_after_gesture','host_timestamp_ns':time.time_ns(),
                'states':{f'{b}:{m}':{'status_nibble':1} for b in trial.HANDS for m in range(1,8)}}
        trial.arm_ready(record)
        record['phase']='run'
        with self.assertRaises(RuntimeError): trial.arm_ready(record)
        record['phase']='hold_after_gesture';record['states']['can0:1']['status_nibble']=0
        with self.assertRaises(RuntimeError): trial.arm_ready(record)

    def test_freeze_uses_measured_positions_and_no_config(self):
        for b in trial.HANDS:
            self.w.previous[b]=[254,255,240,240,240,240]
        def poll():
            self.refresh()
        self.w.poll=poll
        result=self.w.freeze()
        self.assertTrue(result['confirmed'])
        self.assertFalse(result['hardware_disabled'])
        for s in self.w.sockets.values():
            self.assertTrue(s.sent)
            self.assertTrue(all(f[8]==1 and f[9:15]==bytes([254,255,240,240,240,240]) for f in s.sent))

    def test_freeze_stale_feedback_sends_no_home(self):
        self.w.poll=lambda:None
        for key,(values,_) in list(self.w.samples.items()):
            self.w.samples[key]=(values,time.monotonic()-1)
        result=self.w.freeze()
        self.assertFalse(result['confirmed'])
        self.assertTrue(all(not s.sent for s in self.w.sockets.values()))

    def test_fast_freeze_returns_to_measured_position_in_bounded_steps(self):
        self.w._motion_limits = trial.HandMotionLimits(3, 6)
        for bus in trial.HANDS:
            self.w.previous[bus] = [254, 255, 240, 240, 240, 240]
        def poll():
            self.refresh()
            for bus in trial.HANDS:
                self.w.samples[(bus, 1)] = ([254, 255, 246, 246, 246, 246], time.monotonic())
        self.w.poll = poll
        result = self.w.freeze()
        self.assertTrue(result['confirmed'], result)
        self.assertFalse(result['hardware_disabled'])
        for sink in self.w.sockets.values():
            positions = [list(frame[9:15]) for frame in sink.sent]
            self.assertEqual(positions[0], [254, 255, 243, 243, 243, 243])
            self.assertEqual(positions[-1], [254, 255, 246, 246, 246, 246])
            self.assertTrue(all(frame[8] == 1 and frame[4] == 7 for frame in sink.sent))
            self.assertTrue(all(abs(a-b) <= 3 for q0, q1 in zip(positions, positions[1:])
                                for a, b in zip(q0, q1)))
            self.assertTrue(all(b-a >= trial.PERIOD-1e-6
                                for a, b in zip(sink.sent_times, sink.sent_times[1:])))


if __name__ == '__main__':
    unittest.main()
