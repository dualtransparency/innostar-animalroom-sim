"""Recorded preparation-roll boundary and retry policy; no hardware IO."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from steering_preparation import PreparationRecovery, PreparationRollPending
from social_motion_coordinator import validate_preparation_wheels


class SteeringRollRegression(unittest.TestCase):
    def test_recorded_1p7_rpm_is_pending_only_with_valid_bounded_travel(self):
        sample = dict(hubs={
            'front': dict(wheel_rpm_vendor_sign=[0., -.1]),
            'rear': dict(wheel_rpm_vendor_sign=[-.2, 1.7])},
            observed_wheel_travel_m=.0012836934404129958)
        with self.assertRaises(PreparationRollPending) as caught:
            validate_preparation_wheels(sample)
        self.assertEqual(caught.exception.rpm, 1.7)
        self.assertLess(caught.exception.travel_m, .002)
        sample['observed_wheel_travel_m'] = .01501
        with self.assertRaises(RuntimeError) as caught:
            validate_preparation_wheels(sample)
        self.assertNotIsInstance(caught.exception, PreparationRollPending)
        self.assertIn('travel', str(caught.exception))

    def test_pause_cannot_resume_on_low_rpm_without_full_stopped_proof(self):
        recovery = PreparationRecovery(100.)
        def observe(t, rpm=0., stationary=False, ready=False):
            return recovery.observe(t, rpm=rpm, travel_m=.001284,
                rolling=rpm > 1., ready=ready, stationary=stationary)
        state = observe(103.42, 1.7)
        self.assertFalse(state['send_headings'])
        self.assertFalse(state['done'])
        state = observe(103.60, .1, ready=True)
        self.assertFalse(state['send_headings'])
        self.assertEqual(state['retries'], 0)
        state = observe(104.10, stationary=True)
        self.assertTrue(state['send_headings'])
        self.assertEqual(state['retries'], 1)
        observe(104.20, stationary=True, ready=True)
        state = observe(104.41, stationary=True, ready=True)
        self.assertFalse(state['send_headings'])
        self.assertFalse(state['done'])
        self.assertTrue(observe(104.72, stationary=True)['done'])

    def test_two_retries_then_hold_never_report_ready(self):
        recovery = PreparationRecovery(100.)
        for n in range(3):
            state = recovery.observe(100.1+n, rpm=1.7, travel_m=.001*(n+1),
                rolling=True, ready=False, stationary=False)
            self.assertFalse(state['send_headings'])
            self.assertFalse(state['done'])
            if n < 2:
                state = recovery.observe(100.8+n, rpm=0., travel_m=.001*(n+1),
                    rolling=False, ready=False, stationary=True)
                self.assertEqual(state['retries'], n+1)
        self.assertTrue(state['exhausted'])
        self.assertEqual(state['retries'], 2)

    def test_retry_does_not_extend_total_preparation_deadline(self):
        recovery = PreparationRecovery(100.)
        recovery.observe(110., rpm=1.7, travel_m=.0013, rolling=True, ready=False, stationary=False)
        recovery.observe(110.6, rpm=0., travel_m=.0013, rolling=False, ready=False, stationary=True)
        state = recovery.observe(112., rpm=0., travel_m=.0013, rolling=False, ready=False, stationary=True)
        self.assertTrue(state['exhausted'])
        self.assertFalse(state['send_headings'])
        self.assertFalse(state['done'])
        self.assertEqual(state['elapsed_s'], 12.)


if __name__ == '__main__':
    unittest.main()
