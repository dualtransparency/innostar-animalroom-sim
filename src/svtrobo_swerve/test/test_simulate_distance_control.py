"""Independent offline driver/plant checks; no hardware or real-time sleeps."""
from dataclasses import replace
import math
from pathlib import Path
import socket
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from simulate_distance_control import DrivePlant, PlantParameters, simulate


class DistancePlantTests(unittest.TestCase):
    def setUp(self):
        guard = patch.object(socket, 'socket', side_effect=AssertionError('No hardware/network permitted'))
        guard.start()
        self.addCleanup(guard.stop)

    def test_driver_zero_clears_filter_immediately_but_motor_keeps_response_tail(self):
        p = PlantParameters()
        plant = DrivePlant(p)
        for _ in range(100):
            plant.driver(.1089116666667, p.driver_period_s)
            plant.advance(p.driver_period_s)
        self.assertEqual(plant.target_rpm, 10)
        self.assertGreater(plant.velocity, .10)
        plant.driver(0., p.driver_period_s)
        self.assertEqual(plant.filtered, 0.)
        self.assertEqual(plant.slewed_rpm, 0.)
        self.assertEqual(plant.target_rpm, 0.)
        self.assertGreater(plant.velocity, .10)
        initial_position, initial_velocity = plant.position, plant.velocity
        plant.advance(1.)
        expected_tail = initial_velocity*p.motor_tau_s*(1-math.exp(-1/p.motor_tau_s))
        self.assertAlmostEqual(plant.position-initial_position, expected_tail)
        self.assertLess(plant.velocity, 1e-8)

    def test_deadzone_and_integral_rpm_target_match_driver_units(self):
        p = PlantParameters()
        plant = DrivePlant(p)
        for _ in range(20):
            plant.driver(.0199, p.driver_period_s)
        self.assertEqual(plant.target_rpm, 0)
        speed = 2.1*p.wheel_perimeter_m/60
        plant.driver(speed, p.driver_period_s)
        self.assertEqual(plant.target_rpm, 0)  # Filter has not crossed deadzone yet.
        for _ in range(20):
            plant.driver(speed, p.driver_period_s)
        self.assertEqual(plant.target_rpm, 2)
        self.assertNotEqual(plant.target_rpm, 21)  # Target is RPM, unlike .1-RPM feedback.

    def test_delayed_source_history_is_used_instead_of_instantaneous_model_pose(self):
        r = simulate('up', include_trace=True)
        moving = [s for s in r['trace'] if s['pending_speed_m_s'] > 0 and s['true_speed_m_s'] > .03]
        self.assertTrue(moving)
        for s in moving:
            self.assertGreaterEqual(s['source_age_s'], .06-1e-7)
            self.assertLessEqual(s['source_age_s'], .121)
        self.assertTrue(any(s['true_progress_m']-s['state']['progress_m'] > .002 for s in moving))
        self.assertTrue(any(a['source_sample_time_s'] == b['source_sample_time_s']
                            for a, b in zip(moving, moving[1:])))

    def test_all_four_directions_reach_tolerance_before_original_deadline_extension(self):
        for direction in ('up', 'down', 'left', 'right'):
            with self.subTest(direction=direction):
                r = simulate(direction)
                self.assertTrue(r['controller_reached'], r['terminal_reason'])
                self.assertLessEqual(abs(r['final_model_error_m']), .005)
                self.assertLess(r['completion_profile_t_s'], r['deadline_s'])
                self.assertLessEqual(r['peak_command_m_s'], r['peak_profile_limit_m_s'])
                self.assertAlmostEqual(r['minimum_nonzero_command_m_s'], 2.1*.647/60)
                self.assertFalse(r['any_reverse_command'])
                self.assertLess(abs(r['final_model_velocity_m_s']), 1e-6)
                self.assertEqual(r['controller_config']['accel_m_s2'], .06)
                self.assertGreaterEqual(r['controller_config']['settle_hold_s'], .5)

    def test_feedback_delay_and_motor_response_sensitivity_remains_within_tolerance(self):
        for delay in (.02, .04, .06):
            for tau in (.025, .05, .10):
                with self.subTest(delay=delay, tau=tau):
                    p = replace(PlantParameters(), feedback_delay_s=delay, motor_tau_s=tau)
                    r = simulate('up', parameters=p)
                    self.assertTrue(r['controller_reached'], r['terminal_reason'])
                    self.assertLessEqual(abs(r['final_model_error_m']), .005)
                    self.assertLess(r['completion_profile_t_s'], r['deadline_s'])

    def test_slow_published_feedback_faults_when_held_source_exceeds_150ms(self):
        p = replace(PlantParameters(), feedback_delay_s=.12)
        r = simulate('up', parameters=p, include_trace=True)
        self.assertFalse(r['controller_reached'])
        self.assertEqual(r['terminal_reason'], 'stale_or_future_sample_time_s')
        self.assertGreater(r['max_seen_source_age_s'], .15)
        self.assertEqual(r['trace'][-1]['state']['base_velocity'], [0., 0., 0.])

    def test_faults_emit_zero_and_do_not_retry_or_reverse(self):
        expected = dict(stall='distance_progress_timeout', stale='stale_or_future_sample_time_s',
                        session_jump='odometry_identity_or_config_changed')
        for scenario, reason in expected.items():
            with self.subTest(scenario=scenario):
                r = simulate('up', scenario=scenario, include_trace=True)
                self.assertFalse(r['controller_reached'])
                self.assertEqual(r['terminal_reason'], reason)
                self.assertEqual(r['trace'][-1]['state']['base_velocity'], [0., 0., 0.])
                self.assertEqual(r['trace'][-1]['pending_speed_m_s'], 0.)
                self.assertFalse(r['any_reverse_command'])
                self.assertLess(r['completion_profile_t_s'], r['deadline_s'])
                self.assertLess(abs(r['final_model_velocity_m_s']), 1e-6)

    def test_odometry_scale_error_is_not_misrepresented_as_ground_accuracy(self):
        p = replace(PlantParameters(), odometry_scale=1.10)
        r = simulate('up', parameters=p)
        self.assertTrue(r['controller_reached'])
        self.assertLessEqual(abs(r['final_odometry_error_m']), .005)
        self.assertGreater(abs(r['final_model_error_m']), .02)
        self.assertFalse(r['ground_distance_verified'])
        self.assertFalse(r['model_error_within_5mm'])

    def test_invalid_parameters_and_unknown_scenarios_are_rejected(self):
        for parameters in (replace(PlantParameters(), feedback_delay_s=-.1),
                           replace(PlantParameters(), motor_tau_s=0.),
                           replace(PlantParameters(), step_s=.1),
                           replace(PlantParameters(), filter_alpha=math.nan)):
            with self.subTest(parameters=parameters), self.assertRaises(ValueError):
                simulate('up', parameters=parameters)
        with self.assertRaises(ValueError):
            simulate('up', scenario='execute_robot')


if __name__ == '__main__':
    unittest.main()
