"""Hardware-isolated analytic motion and malformed-feedback regression tests."""
import math
from pathlib import Path
import random
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import wheel_odometry_core as core


def wheels(vx, vy, wz, xy=core.WHEEL_XY_M):
    velocities = [(vx-wz*y, vy+wz*x) for x, y in xy]
    return [math.hypot(*v) for v in velocities], [math.atan2(v[1], v[0]) for v in velocities]


def feed(odom, t, velocity=(.1, 0., 0.), *, sources=None, now=None):
    speeds, angles = wheels(*velocity)
    return odom.update(t, speeds, angles, [t]*8 if sources is None else sources,
                       t if now is None else now)


class KinematicsTests(unittest.TestCase):
    def test_physical_raw_channel_mapping_and_sub_rpm_values(self):
        # Forward passive wheel signs: CH1 negative, CH2 positive, rear negative.
        converted = core.raw_rpm_to_wheel_m_s([-10, 10, -10, -10])
        for speed in converted:
            self.assertAlmostEqual(speed, .647/60)
        self.assertEqual(core.raw_rpm_to_wheel_m_s([0]*4), (0.,)*4)
        small = core.raw_rpm_to_wheel_m_s([-1, 2, -3, -4])
        for actual, expected in zip(small, (.0021566666667, .0010783333333, .003235, .0043133333333)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(core.raw_rpm_to_wheel_m_s([10, -10, 10, 10]), tuple(-v for v in converted))
        with self.assertRaises(ValueError):
            core.raw_rpm_to_wheel_m_s([0, 0, 0, 32768])

    def test_analytic_forward_inverse_for_every_direction_and_signed_branches(self):
        generator = random.Random(17)
        for unused in range(60):
            intended = (generator.uniform(-.4, .4), generator.uniform(-.4, .4), generator.uniform(-1., 1.))
            speeds, angles = wheels(*intended)
            for i in range(4):
                if generator.random() > .5:
                    speeds[i] *= -1
                    angles[i] += math.pi
            estimated = core.solve_twist(speeds, angles)
            for actual, expected in zip((estimated.vx_m_s, estimated.vy_m_s, estimated.wz_rad_s), intended):
                self.assertAlmostEqual(actual, expected, places=12)
            self.assertLess(estimated.residual_rms_m_s, 1e-12)

    def test_noncentered_geometry_solves_velocity_at_body_origin(self):
        xy = tuple((x+.3, y-.1) for x, y in core.WHEEL_XY_M)
        estimated = core.solve_twist(*wheels(.1, -.2, .7, xy), wheel_xy_m=xy)
        self.assertAlmostEqual(estimated.vx_m_s, .1)
        self.assertAlmostEqual(estimated.vy_m_s, -.2)
        self.assertAlmostEqual(estimated.wz_rad_s, .7)
        with self.assertRaises(ValueError):
            core.solve_twist([0]*4, [0]*4, [(0, 0)]*4)

    def test_wheel_disagreement_is_exposed_and_rejected(self):
        result = core.solve_twist([.8, .1, .1, .1], [0]*4)
        self.assertGreater(result.residual_rms_m_s, .15)
        self.assertGreater(result.residual_max_m_s, result.residual_rms_m_s)
        self.assertEqual(len(result.residual_xy_m_s), 4)
        odom = core.WheelOdometry()
        snapshot = odom.update(1, [.8, .1, .1, .1], [0]*4, [1]*8, 1)
        self.assertFalse(snapshot['valid'])
        self.assertEqual(snapshot['reason'], 'wheel_consistency_residual')
        self.assertEqual(snapshot['path_m'], 0.)


class IntegrationTests(unittest.TestCase):
    def test_signed_axes_and_rotation_without_translation_or_wheel_travel(self):
        for velocity in ((.2, 0., 0.), (-.2, 0., 0.), (0., .2, 0.), (0., -.2, 0.), (0., 0., 1.)):
            with self.subTest(velocity=velocity):
                odom = core.WheelOdometry()
                for i in range(101):
                    result = feed(odom, 1+i*.02, velocity)
                    self.assertTrue(result['valid'], result)
                self.assertAlmostEqual(result['x_m'], velocity[0]*2)
                self.assertAlmostEqual(result['y_m'], velocity[1]*2)
                self.assertAlmostEqual(result['yaw_rad'], velocity[2]*2)
                self.assertAlmostEqual(result['path_m'], math.hypot(*velocity[:2])*2)

    def test_se2_circle_matches_analytic_arc_and_yaw_is_unwrapped(self):
        odom = core.WheelOdometry()
        for i in range(401):
            result = feed(odom, 1+i*.02, (.2, 0., 1.))
        self.assertAlmostEqual(result['x_m'], .2*math.sin(8), places=10)
        self.assertAlmostEqual(result['y_m'], .2*(1-math.cos(8)), places=10)
        self.assertAlmostEqual(result['yaw_rad'], 8., places=10)
        self.assertAlmostEqual(result['path_m'], 1.6, places=10)
        self.assertGreater(result['path_m'], math.hypot(result['x_m'], result['y_m']))

    def test_zero_feedback_adds_no_distance_even_while_steering_changes(self):
        odom = core.WheelOdometry()
        for i in range(301):
            t = 1+i*.02
            result = odom.update(t, [0]*4, [i*.02]*4, [t]*8, t)
            self.assertTrue(result['valid'])
        self.assertEqual((result['x_m'], result['y_m'], result['yaw_rad'], result['path_m']), (0.,)*4)

    def test_reversing_preserves_accumulated_path(self):
        odom = core.WheelOdometry()
        # Same physical steering, reverse signed wheel speed through zero.
        for i, speed in enumerate((.1, .1, 0., -.1, -.1, 0.)):
            t = 1+i*.1
            result = odom.update(t, [speed]*4, [0]*4, [t]*8, t)
            self.assertTrue(result['valid'])
        self.assertAlmostEqual(result['x_m'], -.005)
        self.assertAlmostEqual(result['path_m'], .035)

    def test_gap_never_extrapolates_and_recovery_only_anchors(self):
        odom = core.WheelOdometry()
        feed(odom, 1.)
        before = feed(odom, 1.1)
        gap = feed(odom, 2.)
        self.assertFalse(gap['valid'])
        self.assertEqual(gap['reason'], 'sample_gap')
        self.assertEqual(gap['path_m'], before['path_m'])
        self.assertEqual(gap['vx_m_s'], 0.)
        for t in (2.01, 2.02, 2.03):
            missing = odom.invalidate('missing_feedback', t)
            self.assertEqual(missing['gap_count'], 1)
        recovered = feed(odom, 2.1)
        self.assertEqual(recovered['reason'], 'anchored')
        self.assertEqual(recovered['path_m'], before['path_m'])
        continued = feed(odom, 2.2)
        self.assertAlmostEqual(continued['path_m'], .02)
        self.assertFalse(continued['coverage_complete'])
        self.assertEqual(continued['gap_count'], 1)
        self.assertEqual(odom.invalidate('next_gap', 2.3)['gap_count'], 2)

    def test_duplicate_or_partial_rpm_never_integrates_but_new_complete_sample_does(self):
        odom = core.WheelOdometry()
        feed(odom, 1.)
        for t, sources in ((1.02, [1.]*8), (1.04, [1.04, 1.04, 1., 1., 1.04, 1.04, 1.04, 1.04])):
            waiting = feed(odom, t, sources=sources)
            self.assertFalse(waiting['valid'])
            self.assertEqual(waiting['reason'], 'waiting_for_new_rpm')
            self.assertEqual(waiting['path_m'], 0.)
            self.assertEqual(waiting['gap_count'], 0)
            self.assertEqual(odom.snapshot(), waiting)
        integrated = feed(odom, 1.08)
        self.assertTrue(integrated['valid'])
        self.assertAlmostEqual(integrated['path_m'], .008)
        self.assertTrue(integrated['coverage_complete'])

    def test_incomplete_old_rpm_cannot_hide_staleness(self):
        odom = core.WheelOdometry()
        feed(odom, 1.)
        result = feed(odom, 1.3, sources=[1., 1., 1.3, 1.3]+[1.3]*4)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'stale_feedback')
        self.assertEqual(result['gap_count'], 1)


class RejectionTests(unittest.TestCase):
    def test_bad_data_and_timestamps_reject_without_changing_pose(self):
        cases = [
            (1.2, [float('nan')]*4, [0]*4, [1.2]*8, 1.2),
            (1.2, [.1]*4, [float('inf')]*4, [1.2]*8, 1.2),
            (1.2, [.1]*3, [0]*4, [1.2]*8, 1.2),
            (1.2, [True]*4, [0]*4, [1.2]*8, 1.2),
            (1.2, [.1]*4, [0]*4, [float('nan')]*8, 1.2),
            (1.2, [.1]*4, [0]*4, [1.2]*7, 1.2),
            (1.2, [.1]*4, [0]*4, [1.2]*8, float('nan')),
            (1.2, [.1]*4, [0]*4, [1.2]*8, 1.19),
            (1.2, [.1]*4, [0]*4, [1.201]*8, 1.2),
            (1.2, [.1]*4, [0]*4, [1.2]*8, 1.46),
            (1.2, [.1]*4, [0]*4, [1.2]*4+[1.09]*4, 1.2),
            (1.09, [.1]*4, [0]*4, [1.2]*8, 1.2),
            (1.2, [.1]*4, [0]*4, [1.2]*7+[1.09], 1.2),
            (1.2, [.1]*4, [0]*4, [-1]*8, 1.2),
            (1.1, [.1]*4, [0]*4, [1.2]*8, 1.2),
        ]
        for args in cases:
            with self.subTest(args=args):
                odom = core.WheelOdometry()
                feed(odom, 1.)
                before = feed(odom, 1.1)
                result = odom.update(*args)
                self.assertFalse(result['valid'])
                for key in ('x_m', 'y_m', 'yaw_rad', 'path_m'):
                    self.assertEqual(result[key], before[key])
                self.assertEqual(result['gap_count'], 1)
                self.assertFalse(result['coverage_complete'])
                self.assertEqual(result['vx_m_s'], 0.)

    def test_physical_limits_and_jump_rejection(self):
        odom = core.WheelOdometry()
        self.assertEqual(feed(odom, 1, (1.01, 0, 0))['reason'], 'wheel_speed_limit')
        self.assertEqual(feed(odom, 1.1, (0, 0, 3.01))['reason'], 'angular_speed_limit')
        odom = core.WheelOdometry(max_linear_speed_m_s=.2)
        self.assertEqual(feed(odom, 1, (.21, 0, 0))['reason'], 'linear_speed_limit')
        odom = core.WheelOdometry()
        feed(odom, 1., (0, 0, 0))
        self.assertEqual(feed(odom, 1.01, (.5, 0, 0))['reason'], 'wheel_acceleration_jump')
        odom = core.WheelOdometry()
        feed(odom, 1.)
        self.assertEqual(feed(odom, 1.01, (0, .1, 0))['reason'], 'steering_angle_jump')

    def test_steering_wrap_is_not_a_jump(self):
        odom = core.WheelOdometry()
        first = odom.update(1, [.1]*4, [math.pi-.01]*4, [1]*8, 1)
        second = odom.update(1.02, [.1]*4, [-math.pi+.01]*4, [1.02]*8, 1.02)
        self.assertTrue(first['valid'])
        self.assertTrue(second['valid'])
        self.assertLess(second['x_m'], 0)

    def test_invalid_configuration_and_snapshot_cannot_mutate_internal_state(self):
        for value in (0, -.1, float('nan'), float('inf'), True):
            with self.subTest(value=value), self.assertRaises(ValueError):
                core.WheelOdometry(max_gap_s=value)
        odom = core.WheelOdometry()
        result = feed(odom, 1.)
        result['wheel_speed_m_s'][0] = 999
        result['x_m'] = 999
        self.assertEqual(odom.snapshot()['x_m'], 0.)
        self.assertEqual(odom.snapshot()['wheel_speed_m_s'][0], .1)

    def test_math_requires_no_file_clock_network_or_robot_io(self):
        with mock.patch('builtins.open', side_effect=AssertionError('file I/O')), \
             mock.patch('socket.socket', side_effect=AssertionError('socket I/O')), \
             mock.patch('time.monotonic', side_effect=AssertionError('implicit clock')):
            odom = core.WheelOdometry()
            feed(odom, 1.)
            self.assertTrue(feed(odom, 1.1)['valid'])


if __name__ == '__main__':
    unittest.main()
