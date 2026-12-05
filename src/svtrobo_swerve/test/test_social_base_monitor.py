"""Pure mocked feedback tests. Never bind or transmit on a real CAN interface."""
from pathlib import Path
import socket
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
import social_base_monitor as base


class Clock:
    now = 100.0

    def mono(self):
        return self.now

    def wall(self):
        return round((1_700_000_000 + self.now) * 1e9)

    def advance(self, value):
        self.now += value


class BaseMonitorTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.monitor = base.BaseMotionMonitor(clock=self.clock.mono, wall_clock_ns=self.clock.wall)

    def frame(self, node=0x581, index=0x606C, sub=3, value=(0, 0), cmd=0x43):
        if isinstance(value, (tuple, list)):
            payload = struct.pack("<hh", *value)
        else:
            payload = int(value).to_bytes(4, "little", signed=value < 0)
        return base.FRAME.pack(node, 8, bytes([cmd, index & 255, index >> 8, sub]) + payload)

    def ancillary(self, age=0.0):
        stamp = self.clock.wall() - round(age * 1e9)
        return [(socket.SOL_SOCKET, base.SO_TIMESTAMPNS,
                 base.STAMP.pack(stamp // 1_000_000_000, stamp % 1_000_000_000))]

    def ingest(self, *args, age=0.0, flags=0, **kwargs):
        return self.monitor.ingest(self.frame(*args, **kwargs), self.ancillary(age), flags)

    def fresh_all(self, speed=(0, 0), current=(0, 0), fault=0):
        for node in base.NODES:
            self.ingest(node, value=speed)
            self.ingest(node, 0x6077, 3, current)
            self.ingest(node, 0x603F, 0, fault)

    def stationary(self):
        for _ in range(7):
            self.fresh_all()
            self.clock.advance(0.1)
        self.fresh_all()

    def test_construction_does_not_open_a_socket(self):
        with patch.object(base.socket, "socket", side_effect=AssertionError("hardware")):
            base.BaseMotionMonitor()

    def test_stationary_requires_continuous_observed_zero_and_fresh_fields(self):
        self.fresh_all()
        with self.assertRaisesRegex(base.BaseMonitorError, "NOT_STATIONARY"):
            self.monitor.health(stationary=True)
        self.stationary()
        self.assertFalse(self.monitor.health(stationary=True)["distance_calibrated"])
        self.ingest(0x581, 0x6064, 1, -2147483648)
        self.assertEqual(self.monitor.snapshot()["hubs"]["front"]["samples"]["6064:01"]["value"], -2147483648)
        self.monitor.reset_distance()
        self.assertEqual(self.monitor.health()["distance_estimate_m"], 0.0)
        self.assertEqual(self.monitor.health()["observed_wheel_travel_m"], 0.0)

    def test_rpm_scale_retains_sub_rpm_feedback_without_vendor_zero_filter(self):
        self.fresh_all(speed=(5, -7))
        result = self.monitor.health()["hubs"]["front"]
        self.assertEqual(result["raw_speed_0p1rpm"], [5, -7])
        self.assertEqual(result["wheel_rpm_vendor_sign"], [-0.5, 0.7])

    def test_direction_change_accumulates_absolute_distance(self):
        self.fresh_all(speed=(100, -100))
        self.clock.advance(0.1)
        self.fresh_all(speed=(-100, 100))
        expected = 10.1 * 0.647 * 0.1 / 60.0
        self.assertAlmostEqual(self.monitor.health()["distance_estimate_m"], expected)
        self.clock.advance(0.1)
        self.fresh_all(speed=(0, 0))
        self.assertAlmostEqual(self.monitor.health()["distance_estimate_m"], 2 * expected)
        self.clock.advance(0.1)
        self.fresh_all(speed=(0, 0))
        # Zero reports accrue only the explicit 0.1 RPM quantisation allowance.
        self.assertAlmostEqual(self.monitor.health()["distance_estimate_m"],
                               2 * expected + 0.1 * 0.647 * 0.1 / 60.0)

    def test_largest_wheel_path_is_used_not_signed_mean(self):
        self.fresh_all()
        self.clock.advance(0.1)
        self.ingest(0x581, value=(100, -10))
        self.ingest(0x582, value=(20, -150))
        state = self.monitor.health()
        self.assertAlmostEqual(state["distance_estimate_m"], 15.1 * 0.647 * 0.1 / 60)

    def test_observed_travel_uses_trapezoidal_rpm_without_margin(self):
        self.fresh_all(speed=(0, 0))
        self.clock.advance(0.1)
        self.fresh_all(speed=(100, -100))
        self.assertAlmostEqual(self.monitor.health()["observed_wheel_travel_m"],
                               5.0 * 0.647 * 0.1 / 60)
        self.clock.advance(0.1)
        self.fresh_all(speed=(-100, 100))
        self.assertAlmostEqual(self.monitor.health()["observed_wheel_travel_m"],
                               15.0 * 0.647 * 0.1 / 60)

    def test_stationary_margin_never_counts_as_observed_travel(self):
        for _ in range(301):
            self.fresh_all(speed=(0, 0))
            self.clock.advance(0.1)
        state = self.monitor.health()
        self.assertGreater(state["distance_estimate_m"], 0.032)
        self.assertEqual(state["observed_wheel_travel_m"], 0.0)
        self.assertEqual(state["observed_wheel_travel_min_m"], 0.0)
        self.assertTrue(all(h["observed_wheel_travel_m"] == [0.0, 0.0] for h in state["hubs"].values()))

    def test_verified_pause_over_two_minutes_does_not_spend_distance_budget(self):
        self.stationary();self.monitor.reset_distance();self.monitor.distance_limit_m=.08
        for _ in range(1301):
            self.monitor.set_stationary_pause(True)
            self.clock.advance(.1);self.fresh_all()
            self.monitor.health(stationary=True)
        self.assertLess(self.monitor.snapshot()['distance_estimate_m'],.001)
        self.assertEqual(self.monitor.snapshot()['observed_wheel_travel_m'],0.)
        before=self.monitor.snapshot()['distance_estimate_m']
        self.monitor.set_stationary_pause(False)
        self.clock.advance(.1);self.fresh_all()
        self.assertGreater(self.monitor.snapshot()['distance_estimate_m'],before)

    def test_pause_retains_nonzero_motion_margin_and_faults(self):
        self.stationary();self.monitor.reset_distance();self.monitor.set_stationary_pause(True)
        self.clock.advance(.1);self.fresh_all(speed=(1,0))
        self.assertAlmostEqual(self.monitor.health()['distance_estimate_m'],.2*.647*.1/60)
        self.assertGreater(self.monitor.health()['observed_wheel_travel_m'],0.)
        self.monitor.set_stationary_pause(True)
        self.assertIsNone(self.monitor.stationary_pause_since)
        self.clock.advance(.3)
        with self.assertRaisesRegex(base.BaseMonitorError,'STALE_FEEDBACK'):
            self.monitor.set_stationary_pause(True)

    def test_pause_exemption_requires_live_renewal(self):
        self.stationary();self.monitor.reset_distance();self.monitor.set_stationary_pause(True)
        for _ in range(10):self.clock.advance(.1);self.fresh_all()
        self.assertGreater(self.monitor.health()['distance_estimate_m'],.0005)

    def test_one_stopped_wheel_cannot_pass_all_wheel_observed_acceptance(self):
        self.fresh_all(speed=(100, 100))
        self.clock.advance(0.1)
        self.ingest(0x581, value=(0, 100))
        self.ingest(0x582, value=(100, 100))
        state = self.monitor.health()
        self.assertAlmostEqual(state["observed_wheel_travel_min_m"], 5.0 * 0.647 * 0.1 / 60)
        self.assertAlmostEqual(state["observed_wheel_travel_m"], 10.0 * 0.647 * 0.1 / 60)
        self.assertLess(state["observed_wheel_travel_min_m"], state["observed_wheel_travel_m"] * .65)

    def test_local_echo_never_becomes_feedback_even_with_sdo_response_id(self):
        self.ingest(flags=socket.MSG_DONTROUTE)
        self.assertEqual(self.monitor.accepted_frames, 0)
        with self.assertRaisesRegex(base.BaseMonitorError, "MISSING_FEEDBACK"):
            self.monitor.health()

    def test_cached_duplicate_is_not_new_sample_and_does_not_extend_freshness(self):
        self.fresh_all()
        frame, ancillary = self.frame(), self.ancillary()
        distance = self.monitor.snapshot()["distance_estimate_m"]
        self.clock.advance(0.2)
        self.assertFalse(self.monitor.ingest(frame, ancillary))
        self.assertEqual(self.monitor.snapshot()["distance_estimate_m"], distance)
        self.clock.advance(0.06)
        with self.assertRaisesRegex(base.BaseMonitorError, "STALE_FEEDBACK"):
            self.monitor.health()

    def test_fresh_rpm_cannot_hide_stale_current_or_fault(self):
        self.fresh_all()
        for _ in range(3):
            self.clock.advance(0.1)
            for node in base.NODES:
                self.ingest(node)
        with self.assertRaisesRegex(base.BaseMonitorError, "STALE_FEEDBACK_581_6077"):
            self.monitor.health()

    def test_kernel_age_is_used_instead_of_dequeue_time(self):
        self.ingest(age=0.3)
        with self.assertRaisesRegex(base.BaseMonitorError, "QUEUED_FEEDBACK_TOO_OLD"):
            self.monitor.health()

    def test_missing_or_future_timestamp_rejected(self):
        self.monitor.ingest(self.frame(), [])
        self.assertEqual(self.monitor.error, "MISSING_KERNEL_TIMESTAMP")
        self.setUp()
        self.ingest(age=-0.1)
        self.assertEqual(self.monitor.error, "FUTURE_KERNEL_TIMESTAMP")

    def test_clock_step_rejects_apparently_fresh_feedback(self):
        self.fresh_all()
        self.clock.advance(0.02)
        previous = self.monitor.wall_clock_ns
        self.monitor.wall_clock_ns = lambda: previous() + 100_000_000
        self.ingest()
        self.assertEqual(self.monitor.error, "RECEIVE_CLOCK_DISCONTINUITY")

    def test_reset_does_not_charge_pre_action_interval(self):
        self.stationary()
        self.clock.advance(0.05)
        self.monitor.reset_distance()
        self.clock.advance(0.05)
        self.fresh_all(speed=(100, 0))
        self.assertAlmostEqual(self.monitor.health()["distance_estimate_m"],
                               10.1 * 0.647 * 0.05 / 60)
        self.assertAlmostEqual(self.monitor.health()["observed_wheel_travel_m"],
                               7.5 * 0.647 * 0.05 / 60)

    def test_reset_clears_actual_observed_motion_and_allowance(self):
        self.fresh_all(speed=(100, 100))
        self.clock.advance(.1)
        self.fresh_all(speed=(0, 0))
        self.assertGreater(self.monitor.health()["observed_wheel_travel_m"], 0.)
        self.stationary()
        self.monitor.reset_distance()
        state = self.monitor.health()
        self.assertEqual(state["observed_wheel_travel_m"], 0.)
        self.assertEqual(state["distance_estimate_m"], 0.)

    def test_bad_frames_do_not_initialize_feedback(self):
        for frame in (b"bad", self.frame(node=0x1581), self.frame(node=0x80000581),
                      self.frame(cmd=0x60), base.FRAME.pack(0x581, 7, b"\0" * 8)):
            self.assertFalse(self.monitor.ingest(frame, self.ancillary()))
        self.assertEqual(self.monitor.accepted_frames, 0)

    def test_truncation_and_abort_latch_error(self):
        self.ingest(flags=socket.MSG_CTRUNC)
        self.assertEqual(self.monitor.error, "TRUNCATED_CAN_MESSAGE")
        self.setUp()
        self.ingest(cmd=0x80)
        self.assertTrue(self.monitor.error.startswith("SDO_ABORT"))

    def test_sample_gap_fault_survives_next_fresh_feedback(self):
        self.fresh_all()
        self.clock.advance(0.26)
        self.fresh_all()
        with self.assertRaisesRegex(base.BaseMonitorError, "RPM_SAMPLE_GAP"):
            self.monitor.health()

    def test_speed_limit_matches_vendor_perimeter_and_0p1_rpm(self):
        self.fresh_all(speed=(185, -185))
        self.monitor.health()
        self.clock.advance(0.02)
        self.fresh_all(speed=(186, 0))
        with self.assertRaisesRegex(base.BaseMonitorError, "WHEEL_SPEED_LIMIT"):
            self.monitor.health()

    def test_distance_limit_latches_and_cannot_be_reset_away(self):
        self.monitor.distance_limit_m = 0.001
        self.fresh_all(speed=(100, 0))
        self.clock.advance(0.1)
        self.fresh_all(speed=(100, 0))
        with self.assertRaisesRegex(base.BaseMonitorError, "WHEEL_TRAVEL_ESTIMATE_LIMIT"):
            self.monitor.reset_distance()

    def test_fault_and_signed_current_decode_and_limits(self):
        self.fresh_all(current=(-12, 17))
        self.assertEqual(self.monitor.health()["hubs"]["front"]["current_A"], [-1.2, 1.7])
        self.clock.advance(0.02)
        self.fresh_all(fault=0x00010000)
        with self.assertRaisesRegex(base.BaseMonitorError, "HUB_FAULT"):
            self.monitor.health()
        self.setUp()
        self.fresh_all(current=(-120, 0))
        with self.assertRaisesRegex(base.BaseMonitorError, "CURRENT_AT_LEAST_12A"):
            self.monitor.health()

    def test_persistent_six_amp_limit_and_recovery(self):
        for _ in range(4):
            self.fresh_all(current=(60, 0))
            self.monitor.health()
            self.clock.advance(0.1)
        self.fresh_all(current=(59, 0))
        self.monitor.health()
        self.clock.advance(0.1)
        for _ in range(7):
            self.fresh_all(current=(60, 0))
            self.clock.advance(0.1)
        with self.assertRaisesRegex(base.BaseMonitorError, "CURRENT_AT_LEAST_6A_FOR_0.5S"):
            self.monitor.health()

    def test_long_current_event_remains_latched_after_recovery_in_same_poll(self):
        for _ in range(7):
            self.fresh_all(current=(60, 0))
            self.clock.advance(0.1)
        self.fresh_all(current=(0, 0))
        with self.assertRaisesRegex(base.BaseMonitorError, "CURRENT_AT_LEAST_6A_FOR_0.5S"):
            self.monitor.health()

    def test_open_poll_close_use_receive_only_mock_socket(self):
        class FakeSocket:
            def __init__(self):
                self.options = []
                self.closed = False
            def setsockopt(self, *args):
                self.options.append(args)
            def bind(self, interface):
                self.interface = interface
            def setblocking(self, value):
                self.blocking = value
            def recvmsg(self, *_):
                raise BlockingIOError
            def close(self):
                self.closed = True
            def send(self, *_):
                raise AssertionError("Must never transmit")
        fake = FakeSocket()
        with patch.object(base.socket, "socket", return_value=fake):
            with self.monitor:
                self.assertEqual(self.monitor.poll(), 0)
        self.assertTrue(fake.closed)
        self.assertIn((socket.SOL_SOCKET, base.SO_TIMESTAMPNS, 1), fake.options)
        filters = next(value for level, option, value in fake.options
                       if level == socket.SOL_CAN_RAW and option == socket.CAN_RAW_FILTER)
        self.assertEqual(list(struct.iter_unpack("=II", filters)),
                         [(0x581, 0xC00007FF), (0x582, 0xC00007FF)])


if __name__ == "__main__":
    unittest.main()
