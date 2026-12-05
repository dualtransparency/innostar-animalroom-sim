"""Independent geometric references and feedback simulation; no hardware I/O."""
import contextlib
import io
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import planar_motion_validation as validation


def geometry(control_scale=1.):
    actual = ((.175, .175), (.175, -.175), (-.175, .175), (-.175, -.175))
    return dict(odometry_wheel_xy_m=actual,
                control_wheel_xy_m=tuple((x*control_scale, y*control_scale) for x, y in actual),
                wheel_perimeter_m=.647, max_wheel_rpm=100., max_steering_rate_rad_s=6.)


class PlanarValidationTests(unittest.TestCase):
    def setUp(self):
        for target, name in ((socket, 'socket'), (subprocess, 'Popen')):
            guard = patch.object(target, name, side_effect=AssertionError('No hardware/network/service actions'))
            guard.start()
            self.addCleanup(guard.stop)

    def test_plan_suite_covers_four_diagonals_four_turns_and_four_arcs(self):
        plans = validation.make_plans()
        self.assertEqual(len(plans), 12)
        self.assertEqual(len({plan.name for plan in plans}), 12)
        self.assertEqual([sum(p.kind == k for p in plans) for k in ('diagonal', 'rotation', 'arc')], [4, 4, 4])
        diagonal_reference = {'diagonal_forward_left': (1, 1), 'diagonal_forward_right': (1, -1),
                              'diagonal_reverse_left': (-1, 1), 'diagonal_reverse_right': (-1, -1)}
        for plan in plans:
            reference = validation.analytic_reference(plan)
            if plan.kind == 'diagonal':
                sx, sy = diagonal_reference[plan.name]
                self.assertAlmostEqual(reference['dx_m'], sx*.3/math.sqrt(2))
                self.assertAlmostEqual(reference['dy_m'], sy*.3/math.sqrt(2))
                self.assertAlmostEqual(reference['path_m'], .3)
                self.assertAlmostEqual(reference['net_displacement_m'], .3)
                self.assertEqual(reference['yaw_rad'], 0.)
            if plan.kind == 'rotation':
                self.assertEqual(reference['path_m'], 0.)
                self.assertEqual(reference['net_displacement_m'], 0.)
                self.assertIn(round(math.degrees(reference['yaw_rad'])), (-30, -15, 15, 30))

    def test_arc_references_match_independent_thirty_degree_circle_geometry(self):
        for plan in validation.make_plans():
            if plan.kind != 'arc':
                continue
            result = validation.analytic_reference(plan)
            sx = -1 if 'reverse' in plan.name else 1
            sy = -1 if plan.name.endswith('right') else 1
            # A 30-degree arc of radius .4: chord components .2 and .4*(1-sqrt(3)/2).
            self.assertAlmostEqual(result['dx_m'], sx*.2)
            self.assertAlmostEqual(result['dy_m'], sy*.4*(1-math.sqrt(3)/2))
            self.assertAlmostEqual(result['yaw_rad'], sx*sy*math.pi/6)
            self.assertAlmostEqual(result['path_m'], .4*math.pi/6)
            self.assertAlmostEqual(result['net_displacement_m'], .8*math.sin(math.pi/12))
            self.assertGreater(result['path_m'], result['net_displacement_m'])

    def test_quintic_boundary_and_peak_limits_and_minimum_duration(self):
        for plan in validation.make_plans(minimum_duration_s=.1):
            self.assertLessEqual(plan.peak_linear_m_s, .12+1e-12)
            self.assertLessEqual(plan.peak_angular_rad_s, .25+1e-12)
            self.assertEqual(validation.sample_twist(plan, -1), (0., 0., 0.))
            self.assertEqual(validation.sample_twist(plan, 0), (0., 0., 0.))
            self.assertEqual(validation.sample_twist(plan, plan.duration_s), (0., 0., 0.))
            self.assertEqual(validation.sample_twist(plan, plan.duration_s+1), (0., 0., 0.))
            midpoint = validation.sample_twist(plan, plan.duration_s/2)
            self.assertAlmostEqual(math.hypot(*midpoint[:2]), plan.peak_linear_m_s)
            self.assertAlmostEqual(abs(midpoint[2]), plan.peak_angular_rad_s)
            self.assertAlmostEqual(validation.analytic_reference(plan, plan.duration_s/2)['path_m'], plan.path_m/2)

    def test_all_ideal_candidates_match_closed_form_and_hold_steering_continuity(self):
        report = validation.validate_plans(validation.make_plans(), geometry(.5), dt_s=.04)
        self.assertTrue(report['all_ideal_algorithm_checks_passed'])
        self.assertTrue(report['offline_only'])
        self.assertFalse(report['physical_accuracy_verified'])
        self.assertFalse(report['physical_execution_performed'])
        for motion in report['motions']:
            ideal = motion['variants']['ideal_kinematics']
            self.assertLess(ideal['errors']['endpoint_position_m'], 1e-7)
            self.assertLess(abs(ideal['errors']['yaw_rad']), 1e-7)
            self.assertLess(ideal['steering']['maximum_in_motion_step_rad'], 1e-12)
            self.assertLessEqual(ideal['steering']['maximum_prealign_from_forward_rad'], math.pi/2+1e-12)
            self.assertFalse(ideal['collision_clearance_verified'])
            if motion['plan']['kind'] == 'rotation':
                self.assertEqual(ideal['simulated_terminal']['path_m'], 0.)
                self.assertEqual(ideal['errors']['rotation_translation_drift_m'], 0.)
        json.dumps(report, allow_nan=False)

    def test_integer_rpm_quantization_causes_distance_loss_not_false_precision_claim(self):
        plan = validation.make_plans()[0]
        ideal = validation.simulate(plan, geometry(), quantize_rpm=False)
        quantized = validation.simulate(plan, geometry(), quantize_rpm=True)
        self.assertAlmostEqual(ideal['simulated_terminal']['path_m'], .3, places=7)
        self.assertLess(quantized['simulated_terminal']['path_m'], .295)
        self.assertGreater(quantized['simulated_terminal']['path_m'], .25)
        self.assertGreater(quantized['errors']['endpoint_position_m'], .005)
        self.assertLess(quantized['errors']['maximum_lateral_m'], 1e-12)
        for peak in quantized['wheel_metrics']['peak_absolute_rpm']:
            self.assertEqual(peak, math.trunc(peak))
        self.assertLess(quantized['wheel_metrics']['maximum_quantization_speed_error_m_s'], .647/60+1e-12)

    def test_geometry_mismatch_halves_rotation_but_does_not_change_translation(self):
        plan = next(p for p in validation.make_plans() if p.name == 'rotation_left_30deg')
        result = validation.simulate(plan, geometry(.5), command_geometry='control')
        self.assertAlmostEqual(result['simulated_terminal']['yaw_rad'], math.pi/12, places=7)
        self.assertEqual(result['simulated_terminal']['path_m'], 0.)
        straight = validation.simulate(validation.make_plans()[0], geometry(.5), command_geometry='control')
        self.assertAlmostEqual(straight['simulated_terminal']['path_m'], .3, places=7)
        self.assertLess(straight['errors']['endpoint_position_m'], 1e-7)

    def test_geometry_and_integer_rpm_can_suppress_small_slow_rotation_entirely(self):
        plan = next(p for p in validation.make_plans() if p.name == 'rotation_left_15deg')
        result = validation.simulate(plan, geometry(.0875*.707107/.175),
                                     command_geometry='control', quantize_rpm=True)
        self.assertEqual(result['wheel_metrics']['nonzero_rpm_samples'], 0)
        self.assertEqual(result['simulated_terminal']['yaw_rad'], 0.)
        self.assertAlmostEqual(result['errors']['yaw_rad'], -math.pi/12)
        self.assertEqual(result['simulated_terminal']['path_m'], 0.)

    def test_curve_geometry_mismatch_creates_lateral_and_heading_error(self):
        plan = next(p for p in validation.make_plans() if p.name == 'arc_forward_left')
        result = validation.simulate(plan, geometry(.5), command_geometry='control')
        # vx unchanged, wz halved: effective radius doubles and swept angle halves.
        self.assertAlmostEqual(result['simulated_terminal']['dx_m'], .8*math.sin(math.pi/12), places=7)
        self.assertAlmostEqual(result['simulated_terminal']['dy_m'], .8*(1-math.cos(math.pi/12)), places=7)
        self.assertAlmostEqual(result['simulated_terminal']['yaw_rad'], math.pi/12, places=7)
        self.assertGreater(result['errors']['maximum_lateral_m'], .02)

    def test_static_config_report_preserves_both_files_and_records_geometry_conflict(self):
        with tempfile.TemporaryDirectory() as folder:
            params, odom = Path(folder)/'params.yaml', Path(folder)/'odom.json'
            params.write_text('/**:\n  ros__parameters:\n    robot:\n      chassis_radius: 0.0875\n'
                              '      wheel_perimeter: 0.647\n      max_wheel_rpm: 100.0\n'
                              '    control:\n      max_steer_rate: 6.0\n')
            odom.write_text(json.dumps(dict(wheel_xy_m=geometry()['odometry_wheel_xy_m'],
                                           translation_scale=1.17, geometry_ground_verified=False)))
            before = (params.read_bytes(), odom.read_bytes())
            report = validation.load_geometry(params, odom, manual_profile_path=None)
            self.assertFalse(report['geometry_matches'])
            self.assertAlmostEqual(report['predicted_pure_rotation_geometry_ratio'], .3535535)
            self.assertAlmostEqual(report['control_wheel_xy_m'][0][0], .0618718625)
            self.assertEqual(report['configured_translation_scale'], 1.17)
            self.assertFalse(report['configured_scale_applied_in_simulation'])
            self.assertFalse(report['manual_profile_applied'])
            self.assertEqual(before, (params.read_bytes(), odom.read_bytes()))

    def test_manual_overlay_flat_and_nested_keys_change_limits_and_future_geometry(self):
        with tempfile.TemporaryDirectory() as folder:
            params, odom, profile = (Path(folder)/name for name in ('params.yaml', 'odom.json', 'manual.yaml'))
            params.write_text('/**:\n  ros__parameters:\n    robot:\n      chassis_radius: 0.0875\n'
                              '      wheel_perimeter: 0.647\n      max_wheel_rpm: 100.0\n'
                              '    control:\n      max_steer_rate: 6.0\n')
            odom.write_text(json.dumps(dict(wheel_xy_m=geometry()['odometry_wheel_xy_m'], translation_scale=1.)))
            contents = [
                '/**:\n  ros__parameters:\n    control.max_steer_rate: 0.5\n    robot.max_wheel_rpm: 50\n'
                '    robot.chassis_radius: 0.1\n    robot.wheel_perimeter: 0.66\n',
                '/**:\n  ros__parameters:\n    control:\n      max_steer_rate: 0.5\n    robot:\n'
                '      max_wheel_rpm: 50\n      chassis_radius: 0.1\n      wheel_perimeter: 0.66\n']
            for content in contents:
                profile.write_text(content)
                before = {p: p.read_bytes() for p in (params, odom, profile)}
                result = validation.load_geometry(params, odom, profile)
                self.assertEqual(result['max_steering_rate_rad_s'], .5)
                self.assertEqual(result['max_wheel_rpm'], 50)
                self.assertEqual(result['control_chassis_radius_m'], .1)
                self.assertEqual(result['wheel_perimeter_m'], .66)
                self.assertAlmostEqual(result['control_wheel_xy_m'][0][0], .1*.707107)
                self.assertEqual(result['overridden_parameters']['control.max_steer_rate'],
                                 dict(base_value=6., effective_value=.5))
                self.assertEqual(result['effective_parameter_sources']['robot.chassis_radius'], str(profile))
                self.assertTrue(result['manual_profile_applied'])
                self.assertFalse(result['runtime_parameters_queried'])
                trial = validation.simulate(validation.make_plans()[0], result)
                self.assertAlmostEqual(trial['steering']['theoretical_prealign_rate_limit_lower_bound_s'], math.pi/2)
                self.assertEqual(before, {p: p.read_bytes() for p in before})
            output = io.StringIO()
            with patch.object(validation, 'DEFAULT_PARAMS', params), \
                 patch.object(validation, 'DEFAULT_ODOMETRY_CONFIG', odom), \
                 patch.object(validation, 'DEFAULT_MANUAL_PROFILE', profile), contextlib.redirect_stdout(output):
                self.assertEqual(validation.main([]), 0)
            self.assertEqual(json.loads(output.getvalue())['geometry']['max_steering_rate_rad_s'], .5)

    def test_missing_manual_profile_requires_explicit_omission(self):
        with tempfile.TemporaryDirectory() as folder:
            params, odom, missing = (Path(folder)/name for name in ('params.yaml', 'odom.json', 'missing.yaml'))
            params.write_text('/**:\n  ros__parameters:\n    robot.chassis_radius: 0.0875\n'
                              '    robot.wheel_perimeter: 0.647\n    robot.max_wheel_rpm: 100.0\n'
                              '    control.max_steer_rate: 6.0\n')
            odom.write_text(json.dumps(dict(wheel_xy_m=geometry()['odometry_wheel_xy_m'], translation_scale=1.)))
            with self.assertRaises(FileNotFoundError):
                validation.load_geometry(params, odom, missing)
            result = validation.load_geometry(params, odom, None)
            self.assertEqual(result['max_steering_rate_rad_s'], 6.)
            self.assertEqual(result['max_wheel_rpm'], 100.)
            self.assertIsNone(result['manual_profile_path'])
            args = ['--params', str(params), '--odometry-config', str(odom)]
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                validation.main(args+['--manual-profile', str(missing)])
            self.assertEqual(error.exception.code, 2)
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.assertEqual(validation.main(args+['--no-manual-profile']), 0)
            self.assertFalse(json.loads(output.getvalue())['geometry']['manual_profile_applied'])

    def test_invalid_parameters_rejected_and_no_execute_cli_exists(self):
        for kwargs in ({'distance_m': 0}, {'distance_m': float('nan')}, {'arc_degrees': float('inf')},
                       {'arc_radius_m': -1}, {'rotation_degrees': [15, 15]}, {'rotation_degrees': []},
                       {'minimum_duration_s': True}, {'arc_degrees': 180}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                validation.make_plans(**kwargs)
        with self.assertRaises(ValueError):
            validation.MotionPlan('too_fast', 'diagonal', 1., distance_m=.3)
        with self.assertRaises(ValueError):
            validation.simulate(validation.make_plans()[0], geometry(), dt_s=0.)
        with self.assertRaises(ValueError):
            validation.sample_twist(validation.make_plans()[0], float('nan'))
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            validation.main(['--execute'])
        self.assertEqual(error.exception.code, 2)


if __name__ == '__main__':
    unittest.main()
