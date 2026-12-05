"""Offline odometry fail-stop boundaries and one-shot distance controller."""
import ast
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from social_distance_control import DistanceController, DistanceControlError, DEFAULT_CONFIG
from social_motion_profile import PROFILES


def odom(t, **changes):
    value = dict(boot_id='boot', session_id='session', calibration_id='calibration',
                 config={'wheel_perimeter_m': .647, 'translation_scale': 1., 'calibration_id': 'calibration'},
                 online=True, valid=True, monotonic_s=t, sample_time_s=t,
                 x_m=0., y_m=0., yaw_rad=0., path_m=0.,
                 vx_m_s=0., vy_m_s=0., wz_rad_s=0., gap_count=0)
    value.update(changes)
    return value


class ControllerTests(unittest.TestCase):
    def make_controller(self, direction='up', **pose):
        controller = DistanceController(direction, boot_id='boot')
        controller.anchor(odom(100., **pose), 100.)
        return controller

    def feed(self, controller, t, **pose):
        return controller.update(odom(100+t, **pose), 100+t, t)

    def advance_cue(self, controller):
        for i in range(1, round(controller.start_s/.02)+1):
            self.feed(controller, i*.02)

    def assert_failure(self, controller, value, now, profile_t, reason):
        with self.assertRaises(DistanceControlError) as result:
            controller.update(value, now, profile_t)
        self.assertEqual(result.exception.reason, reason)
        self.assertEqual(result.exception.state['base_velocity'], [0., 0., 0.])
        with self.assertRaises(DistanceControlError):
            controller.update(odom(now+.01), now+.01, profile_t+.01)

    def test_all_four_directions_wait_for_original_cue_interval(self):
        for direction in PROFILES:
            controller = self.make_controller(direction)
            for i in range(1, round(controller.start_s/.02)):
                value = self.feed(controller, i*.02)
                self.assertEqual(value['base_velocity'], [0., 0., 0.])
                self.assertEqual(value['phase'], 'cue')

    def test_reduced_target_and_cap_keep_original_directions_and_timing(self):
        originals = copy.deepcopy(PROFILES)
        for direction, unit in [('up', (1., 0.)), ('down', (-1., 0.)),
                                ('left', (0., 1.)), ('right', (0., -1.))]:
            default = DistanceController(direction, boot_id='boot')
            limited = DistanceController(direction, boot_id='boot',
                                         target_distance_m=.20, max_speed_m_s=.05)
            self.assertEqual(limited.unit, unit)
            self.assertEqual(limited.target_m, .20)
            self.assertEqual(limited.profile['base_target_m'], (unit[0]*.2, unit[1]*.2, 0.))
            self.assertEqual(limited.start_s, default.start_s)
            self.assertEqual(limited.deadline_s, default.deadline_s)
            self.assertEqual(limited.peak_m_s, .05)
            self.assertEqual(limited.max_rpm, 4)
            self.assertIsNot(limited.profile, PROFILES[direction])
            self.assertEqual(default.profile, originals[direction])
            target = math.hypot(*originals[direction]['base_target_m'][:2])
            start, end = originals[direction]['base_interval']
            self.assertEqual(default.target_m, target)
            self.assertEqual(default.peak_m_s, target*1.875/(end-start))
        self.assertEqual(PROFILES, originals)

    def test_speed_cap_cannot_raise_shortened_profile_peak(self):
        controller = DistanceController('up', boot_id='boot',
                                        target_distance_m=.2, max_speed_m_s=.1)
        self.assertAlmostEqual(controller.peak_m_s, .075)
        distance_only = DistanceController('up', boot_id='boot', target_distance_m=.2)
        speed_only = DistanceController('up', boot_id='boot', max_speed_m_s=.05)
        self.assertAlmostEqual(distance_only.peak_m_s, .075)
        self.assertEqual(speed_only.target_m, .3)
        self.assertEqual(speed_only.peak_m_s, .05)

    def test_override_boundaries_and_invalid_numbers_fail_closed(self):
        bad = [True, False, '0.2', float('nan'), float('inf'), -float('inf'), 10**400, 0., -.01]
        for name, extra in [('target_distance_m', [.300001]),
                            ('max_speed_m_s', [.112501])]:
            for value in bad+extra:
                with self.subTest(parameter=name, value=repr(value)):
                    with self.assertRaises(DistanceControlError):
                        DistanceController('up', boot_id='boot', **{name: value})
        # Even smaller requests must still support the qualified minimum RPM.
        for kwargs in ({'target_distance_m': .001}, {'max_speed_m_s': .001}):
            with self.assertRaises(DistanceControlError) as error:
                DistanceController('up', boot_id='boot', **kwargs)
            self.assertEqual(error.exception.reason, 'profile_exceeds_quantized_distance_envelope')
        original = DistanceController('up', boot_id='boot')
        equal = DistanceController('up', boot_id='boot', target_distance_m=original.target_m,
                                   max_speed_m_s=original.peak_m_s)
        self.assertEqual(equal.peak_m_s, original.peak_m_s)
        self.assertEqual(equal.max_rpm, original.max_rpm)
        with self.assertRaises(TypeError):
            DistanceController('up', None, 'boot', .2, .05)

    def test_twenty_cm_closed_loop_with_quantized_ideal_plant_stops_once(self):
        controller = DistanceController('up', boot_id='boot',
            config={'max_yaw_rad': .04, 'max_lateral_m': .02, 'max_path_m': .30},
            target_distance_m=.20, max_speed_m_s=.05)
        self.assertEqual(controller.start_s, 1.5)
        self.assertEqual(controller.deadline_s, 10.)
        controller.anchor(odom(100.), 100.)
        x, actual_speed, stop_seen, reached_time = 0., 0., False, None
        maximum_rpm = 0
        for i in range(1, 501):
            t = i*.02
            x += actual_speed*.02
            value = self.feed(controller, t, x_m=x, path_m=x, vx_m_s=actual_speed)
            if t < 1.5:
                self.assertEqual(value['base_velocity'], [0., 0., 0.])
            self.assertLessEqual(value['speed_m_s'], .05)
            self.assertEqual(value['base_velocity'][1:], [0., 0.])
            maximum_rpm = max(maximum_rpm, value['command_rpm'])
            if stop_seen:
                self.assertEqual(value['command_rpm'], 0)
            stop_seen = stop_seen or value['stop_latched']
            # Model the driver's integer RPM rather than treating its +0.1
            # quantization margin as additional physical wheel speed.
            actual_speed = value['command_rpm']*.647/60.
            if value['reached']:
                reached_time = t
                break
        self.assertTrue(stop_seen)
        self.assertIsNotNone(reached_time)
        self.assertLess(reached_time, 10.)
        self.assertEqual(maximum_rpm, 4)
        self.assertLessEqual(abs(x-.20), .005)
        self.assertEqual(actual_speed, 0.)
        for j in range(1, 11):
            value = self.feed(controller, reached_time+j*.02, x_m=x, path_m=x)
            self.assertTrue(value['reached'])
            self.assertEqual(value['base_velocity'], [0., 0., 0.])

    def test_quantized_margin_peak_and_continuous_ramp(self):
        for direction in PROFILES:
            controller = self.make_controller(direction)
            previous_ramp = 0.
            nonzero = []
            for i in range(1, round((controller.start_s+1.)/.02)+1):
                value = self.feed(controller, i*.02)
                self.assertLessEqual(controller.ramp_m_s-previous_ramp, .06*.02+1e-9)
                previous_ramp = controller.ramp_m_s
                speed = math.hypot(*value['base_velocity'][:2])
                self.assertLessEqual(speed, controller.peak_m_s+1e-12)
                if speed:
                    nonzero.append(speed)
                    self.assertAlmostEqual(speed/(.647/60)-.1, round(speed/(.647/60)-.1))
                    self.assertGreaterEqual(value['command_rpm'], 2)
                    self.assertEqual(value['base_velocity'][2], 0.)
            self.assertTrue(nonzero)
            self.assertAlmostEqual(nonzero[0], 2.1*.647/60)

    def test_anchor_coordinates_rotate_position_without_new_yaw_command(self):
        controller = self.make_controller(yaw_rad=math.pi/2, x_m=2., y_m=3.)
        value = self.feed(controller, .02, yaw_rad=math.pi/2, x_m=2., y_m=3.1, path_m=.1)
        self.assertAlmostEqual(value['progress_m'], .1)
        self.assertAlmostEqual(value['lateral_m'], 0.)
        self.assertAlmostEqual(value['remaining_m'], .2)

    def test_cardinal_progress_signs(self):
        for direction, (x, y) in [('up', (.1, 0.)), ('down', (-.1, 0.)), ('left', (0., .1)), ('right', (0., -.1))]:
            controller = self.make_controller(direction)
            value = self.feed(controller, .02, x_m=x, y_m=y, path_m=.1)
            self.assertAlmostEqual(value['progress_m'], .1)
            self.assertAlmostEqual(value['lateral_m'], 0.)

    def test_stop_once_then_confirm_stable_within_tolerance(self):
        controller = self.make_controller()
        self.advance_cue(controller)
        t = controller.start_s+.02
        value = self.feed(controller, t, x_m=.298, path_m=.298, vx_m_s=.02)
        self.assertEqual(value['base_velocity'], [0., 0., 0.])
        self.assertTrue(value['stop_latched'])
        self.assertFalse(value['reached'])
        for j in range(1, 30):
            value = self.feed(controller, t+j*.02, x_m=.299, path_m=.299)
            self.assertEqual(value['base_velocity'], [0., 0., 0.])
        self.assertTrue(value['reached'])
        self.assertAlmostEqual(value['remaining_m'], .001)

    def test_reached_keeps_checking_drift_and_motion_during_arm_finish(self):
        for change, reason in [(dict(x_m=.294, path_m=.304), 'reached_pose_drift'),
                               (dict(x_m=.299, path_m=.299, vx_m_s=.004), 'reached_motion_detected')]:
            controller = self.make_controller()
            self.advance_cue(controller)
            t = controller.start_s+.02
            self.feed(controller, t, x_m=.298, path_m=.298, vx_m_s=.02)
            for j in range(1, 30):
                value = self.feed(controller, t+j*.02, x_m=.299, path_m=.299)
            self.assertTrue(value['reached'])
            self.assert_failure(controller, odom(100+t+.6, **change), 100+t+.6, t+.6, reason)

    def test_stopped_short_fails_without_automatic_second_start(self):
        controller = self.make_controller()
        self.advance_cue(controller)
        t = controller.start_s+.02
        self.feed(controller, t, x_m=.298, path_m=.298, vx_m_s=.02)
        failed = None
        for j in range(1, 30):
            try:
                value = self.feed(controller, t+j*.02, x_m=.29, path_m=.306)
                self.assertEqual(value['base_velocity'], [0., 0., 0.])
            except DistanceControlError as error:
                failed = error.reason
                break
        self.assertEqual(failed, 'stopped_outside_distance_tolerance')

    def test_lateral_yaw_reverse_overshoot_and_path_limits(self):
        cases = [(dict(y_m=.031, path_m=.031), 'lateral_limit'),
                 (dict(yaw_rad=.081), 'yaw_limit'),
                 (dict(x_m=-.016, path_m=.016), 'reverse_limit'),
                 (dict(x_m=.316, path_m=.316), 'overshoot_limit'),
                 (dict(x_m=.2, path_m=.381), 'path_limit')]
        for changes, reason in cases:
            controller = self.make_controller()
            self.assert_failure(controller, odom(100.02, **changes), 100.02, .02, reason)

    def test_backtracking_from_best_progress_is_reverse_even_if_total_positive(self):
        controller = self.make_controller()
        self.feed(controller, .02, x_m=.1, path_m=.1)
        self.assert_failure(controller, odom(100.04, x_m=.084, path_m=.116), 100.04, .04, 'reverse_limit')

    def test_stale_publication_and_source_are_independently_rejected(self):
        for changes, reason in [(dict(monotonic_s=99.8), 'stale_or_future_monotonic_s'),
                                (dict(sample_time_s=99.8), 'stale_or_future_sample_time_s'),
                                (dict(sample_time_s=100.03), 'stale_or_future_sample_time_s')]:
            self.assert_failure(self.make_controller(), odom(100.02, **changes), 100.02, .02, reason)

    def test_invalid_and_nonfinite_odometry_stop(self):
        for changes, reason in [(dict(valid=False), 'odometry_invalid_or_offline'),
                                (dict(online=False), 'odometry_invalid_or_offline'),
                                (dict(x_m=float('nan')), 'missing_or_nonfinite_odometry_x_m')]:
            self.assert_failure(self.make_controller(), odom(100.02, **changes), 100.02, .02, reason)

    def test_identity_config_and_gap_are_locked(self):
        cases = [(dict(session_id='new'), 'odometry_identity_or_config_changed'),
                 (dict(calibration_id='new', config={'wheel_perimeter_m': .647}), 'odometry_identity_or_config_changed'),
                 (dict(config={'wheel_perimeter_m': .647, 'translation_scale': .98}), 'odometry_identity_or_config_changed'),
                 (dict(gap_count=1), 'odometry_gap_changed'),
                 (dict(config={'wheel_perimeter_m': .65}), 'wheel_perimeter_mismatch'),
                 (dict(config={'wheel_perimeter_m': .647, 'calibration_id': 'other'}), 'inconsistent_odometry_calibration_id')]
        for changes, reason in cases:
            self.assert_failure(self.make_controller(), odom(100.02, **changes), 100.02, .02, reason)

    def test_same_stamp_identical_state_allowed_but_change_rejected(self):
        controller = self.make_controller()
        value = controller.update(odom(100.), 100.02, .02)
        self.assertEqual(value['phase'], 'cue')
        self.assert_failure(controller, odom(100., x_m=.001), 100.04, .04, 'same_stamp_changed_pose_or_twist')

    def test_source_time_reversal_even_if_fresh_stops(self):
        controller = self.make_controller()
        self.feed(controller, .02)
        self.assert_failure(controller, odom(100.03, sample_time_s=100.01), 100.03, .03, 'time_reversed')

    def test_controller_gap_cannot_be_hidden_by_new_fresh_measurement(self):
        controller = self.make_controller()
        self.assert_failure(controller, odom(100.2), 100.2, .2, 'controller_update_gap')

    def test_profile_timer_cannot_freeze_to_escape_total_deadline(self):
        controller = self.make_controller()
        self.feed(controller, .02)
        for j in range(2, 9):
            controller.update(odom(100+j*.02), 100+j*.02, .02)
        self.assert_failure(controller, odom(100.18), 100.18, .02, 'profile_clock_disagreement')

    def test_initial_zero_profile_time_can_wait_for_scheduled_start(self):
        controller = self.make_controller()
        for i in range(1, 16):
            value = controller.update(odom(100+i*.02), 100+i*.02, 0.)
            self.assertEqual(value['base_velocity'], [0., 0., 0.])
        for i in range(16, 30):
            value = controller.update(odom(100+i*.02), 100+i*.02, i*.02-.3)
            self.assertEqual(value['phase'], 'cue')

    def test_no_progress_times_out_and_latches_failure(self):
        controller = self.make_controller()
        reason = None
        for i in range(1, 250):
            try:
                self.feed(controller, i*.02)
            except DistanceControlError as error:
                reason = error.reason
                break
        self.assertEqual(reason, 'distance_progress_timeout')
        self.assertLess(i*.02, controller.deadline_s)

    def test_total_deadline_catches_slow_but_not_stalled_motion(self):
        controller = self.make_controller()
        reason = None
        for i in range(1, 520):
            t = i*.02
            x = max(0., t-controller.start_s)*.004
            try:
                self.feed(controller, t, x_m=x, path_m=x, vx_m_s=.004 if x else 0.)
            except DistanceControlError as error:
                reason = error.reason
                break
        self.assertEqual(reason, 'distance_deadline')
        self.assertGreater(t, controller.deadline_s)

    def test_settle_requires_continuous_low_body_speed_and_times_out(self):
        controller = self.make_controller()
        self.advance_cue(controller)
        t = controller.start_s+.02
        self.feed(controller, t, x_m=.298, path_m=.298, vx_m_s=.02)
        reason = None
        for j in range(1, 100):
            try:
                self.feed(controller, t+j*.02, x_m=.298, path_m=.298, vx_m_s=.004)
            except DistanceControlError as error:
                reason = error.reason
                break
        self.assertEqual(reason, 'distance_settle_timeout')

    def test_anchor_requires_stopped_and_perimeter_matches_yaml_argument(self):
        controller = DistanceController('up', {'wheel_perimeter_m': .65}, 'boot')
        with self.assertRaises(DistanceControlError) as error:
            controller.anchor(odom(100.), 100.)
        self.assertEqual(error.exception.reason, 'wheel_perimeter_mismatch')
        with self.assertRaises(DistanceControlError):
            self.make_controller(vx_m_s=.1)

    def test_configuration_cannot_raise_qualified_envelope(self):
        for config in ({'accel_m_s2': .2}, {'max_extension_s': 3.}, {'max_lateral_m': .05},
                       {'max_path_m': 1.}, {'min_rpm': 1}, {'typo': 1.}):
            with self.assertRaises(DistanceControlError):
                DistanceController('up', config, 'boot')

    def test_module_has_no_hardware_or_runtime_side_effect_imports(self):
        module = sys.modules['social_distance_control']
        tree = ast.parse(Path(module.__file__).read_text())
        imports = [n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
        imports += [v.name for n in ast.walk(tree) if isinstance(n, ast.Import) for v in n.names]
        self.assertEqual(set(imports), {'hashlib', 'json', 'math', 'social_motion_profile'})


if __name__ == '__main__':
    unittest.main()
