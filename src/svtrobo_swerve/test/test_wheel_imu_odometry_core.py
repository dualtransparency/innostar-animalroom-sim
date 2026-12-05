"""Pure complementary odometry tests: no actual IMU, CAN, ROS or host clock."""
import copy
import math
from pathlib import Path
import socket
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from wheel_imu_odometry_core import WheelImuOdometry


def pair(t, *, vx=0., vy=0., wheel_yaw=0., gyro_yaw=0., imu_offset=0.):
    wheel = dict(boot_id='boot', session_id='wheel', calibration_id='wheel-cal',
                 sample_time_s=t, monotonic_s=t, valid=True, reason='OK', gap_count=0,
                 yaw_rad=wheel_yaw, vx_m_s=vx, vy_m_s=vy)
    imu = dict(boot_id='boot', session_id='imu', calibration_id='imu-cal',
               sample_time_s=t+imu_offset, monotonic_s=t+imu_offset, valid=True, reason='OK',
               gap_count=0, bias_ready=True, yaw_rad=gyro_yaw, vertical_wz_rad_s=0.)
    return wheel, imu


class ComplementaryCoreTests(unittest.TestCase):
    def setUp(self):
        self.core = WheelImuOdometry()
        guard = patch.object(socket, 'socket', side_effect=AssertionError('No hardware or network'))
        guard.start()
        self.addCleanup(guard.stop)

    def update(self, t, **kwargs):
        wheel, imu = pair(t, **kwargs)
        return self.core.update(wheel, imu, max(wheel['sample_time_s'], imu['sample_time_s']))

    def test_start_sources_align_independent_origins_without_pose_jump(self):
        result = self.update(10., vx=.1, wheel_yaw=14., gyro_yaw=-9.)
        self.assertTrue(result['valid'])
        self.assertEqual(result['reason'], 'anchored')
        for name in ('fused', 'pure_wheel', 'pure_gyro'):
            self.assertEqual(result[name]['x_m'], 0.)
            self.assertEqual(result[name]['yaw_rad'], 0.)
        self.assertEqual(result['alignment_epoch'], 1)

    def test_startup_bias_or_file_wait_does_not_create_historical_gap(self):
        result = self.core.invalidate('source_file_unavailable', 10.)
        self.assertEqual(result['gap_count'], 0)
        self.assertTrue(result['coverage_complete'])
        wheel, imu = pair(20.)
        imu.update(valid=False, bias_ready=False, calibration_id=None)
        result = self.core.update(wheel, imu, 20.)
        self.assertEqual(result['gap_count'], 0)
        self.assertTrue(result['coverage_complete'])
        result = self.update(30.)
        self.assertTrue(result['valid'])
        self.assertEqual(result['reason'], 'anchored')
        self.assertEqual(result['gap_count'], 0)
        self.assertTrue(result['coverage_complete'])

    def test_forward_translation_uses_only_actual_wheel_velocity(self):
        self.update(10., vx=.1)
        for index in range(1, 31):
            result = self.update(10.+index*.1, vx=.1)
        for name in ('fused', 'pure_wheel', 'pure_gyro'):
            self.assertAlmostEqual(result[name]['x_m'], .3)
            self.assertAlmostEqual(result[name]['y_m'], 0.)
            self.assertAlmostEqual(result[name]['path_m'], .3)
        self.assertEqual(result['translation_source'], 'wheel_feedback_vx_vy')

    def test_one_step_matches_exponential_complementary_formula(self):
        self.update(10., vx=.1)
        result = self.update(10.1, vx=.1, wheel_yaw=.01, gyro_yaw=.03)
        alpha = math.exp(-.1/5.)
        expected = alpha*.03+(1.-alpha)*.01
        self.assertAlmostEqual(result['alpha'], alpha)
        self.assertAlmostEqual(result['yaw_rad'], expected)
        self.assertAlmostEqual(result['pure_wheel']['yaw_rad'], .01)
        self.assertAlmostEqual(result['pure_gyro']['yaw_rad'], .03)
        self.assertAlmostEqual(result['x_m'], .01*math.sin(expected)/expected)
        self.assertAlmostEqual(result['y_m'], .01*(1.-math.cos(expected))/expected)

    def test_long_term_correction_returns_toward_wheel_reference(self):
        self.update(0.)
        first = self.update(.1, gyro_yaw=.1)
        for index in range(2, 251):
            result = self.update(index*.1, gyro_yaw=.1)
        self.assertAlmostEqual(result['pure_gyro']['yaw_rad'], .1)
        self.assertEqual(result['pure_wheel']['yaw_rad'], 0.)
        self.assertAlmostEqual(result['yaw_rad'], .1*math.exp(-25./5.), places=10)
        self.assertLess(result['yaw_rad'], first['yaw_rad'])

    def test_unwrapped_heading_survives_pi_and_multiple_revolutions(self):
        self.update(0., wheel_yaw=3.1, gyro_yaw=-3.1)
        for index in range(1, 101):
            result = self.update(index*.1, wheel_yaw=3.1+index*.1, gyro_yaw=-3.1+index*.1)
        for name in ('fused', 'pure_wheel', 'pure_gyro'):
            self.assertAlmostEqual(result[name]['yaw_rad'], 10.)

    def test_curved_translation_preserves_body_frame_velocity(self):
        self.update(0., vx=.1)
        for index in range(1, 11):
            result = self.update(index*.1, vx=.1, wheel_yaw=index*.1, gyro_yaw=index*.1)
        self.assertAlmostEqual(result['x_m'], .1*math.sin(1.))
        self.assertAlmostEqual(result['y_m'], .1*(1.-math.cos(1.)))
        self.assertAlmostEqual(result['path_m'], .1)

    def test_no_translation_from_gyro_alone_or_unrelated_fields(self):
        self.update(0.)
        wheel, imu = pair(.1, gyro_yaw=.1)
        wheel.update(x_m=30., y_m=40., planned_target_m=.3, command_velocity=100.)
        imu.update(acceleration=[100., 100., 100.])
        result = self.core.update(wheel, imu, .1)
        self.assertEqual(result['x_m'], 0.)
        self.assertEqual(result['y_m'], 0.)
        self.assertEqual(result['path_m'], 0.)
        self.assertNotEqual(result['yaw_rad'], 0.)

    def test_exact_and_partially_refreshed_pairs_never_repeat_integration(self):
        self.update(10., vx=.1)
        result = self.update(10.1, vx=.1)
        wheel, imu = pair(10.1, vx=.1)
        duplicate = self.core.update(wheel, imu, 10.15)
        self.assertTrue(duplicate['valid'])
        self.assertFalse(duplicate['updated'])
        self.assertEqual(duplicate['x_m'], result['x_m'])
        self.assertEqual(duplicate['sample_time_s'], result['sample_time_s'])
        wheel['sample_time_s'] = wheel['monotonic_s'] = 10.15
        partial = self.core.update(wheel, imu, 10.15)
        self.assertFalse(partial['updated'])
        self.assertEqual(partial['x_m'], result['x_m'])
        resumed = self.update(10.2, vx=.1)
        self.assertAlmostEqual(resumed['x_m'], .02)

    def test_nearest_matching_enforces_eighty_milliseconds(self):
        self.assertTrue(self.update(10., imu_offset=.08)['valid'])
        result = self.update(10.1, imu_offset=.081)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'source_time_mismatch')

    def test_gap_does_not_bridge_motion_and_recovery_first_pair_only_anchors(self):
        self.update(10., vx=.1)
        before = self.update(10.1, vx=.1)
        wheel, imu = pair(10.2, vx=.1, gyro_yaw=1., wheel_yaw=1.)
        wheel['valid'] = False
        failed = self.core.update(wheel, imu, 10.2)
        self.assertFalse(failed['valid'])
        self.assertEqual(failed['x_m'], before['x_m'])
        anchored = self.update(10.3, vx=.1, gyro_yaw=2., wheel_yaw=2.)
        self.assertEqual(anchored['reason'], 'anchored')
        self.assertEqual(anchored['x_m'], before['x_m'])
        self.assertEqual(anchored['yaw_rad'], before['yaw_rad'])
        resumed = self.update(10.4, vx=.1, gyro_yaw=2., wheel_yaw=2.)
        self.assertAlmostEqual(resumed['x_m'], .02)
        self.assertFalse(resumed['coverage_complete'])
        self.assertEqual(resumed['gap_count'], 1)
        self.assertEqual(resumed['alignment_epoch'], 2)

    def test_each_identity_or_gap_change_invalidates_then_anchors(self):
        for source_index in (0, 1):
            for field, value in (('session_id', 'new-session'), ('calibration_id', 'new-cal'), ('gap_count', 2)):
                with self.subTest(source=source_index, field=field):
                    core = WheelImuOdometry()
                    core.update(*pair(10., vx=.1), 10.)
                    rows = list(pair(10.1, vx=.1))
                    rows[source_index][field] = value
                    failed = core.update(*rows, 10.1)
                    self.assertFalse(failed['valid'])
                    self.assertEqual(failed['x_m'], 0.)
                    for row in rows:
                        row['sample_time_s'] = row['monotonic_s'] = 10.2
                    resumed = core.update(*rows, 10.2)
                    self.assertEqual(resumed['reason'], 'anchored')
                    self.assertEqual(resumed['x_m'], 0.)

    def test_old_buffered_pair_after_failure_cannot_anchor_or_bridge_gap(self):
        self.update(10., vx=.1)
        before = self.update(10.1, vx=.1)
        self.core.invalidate('source_file_unavailable', 10.15)
        cached = self.core.update(*pair(10.1, vx=.1), 10.2)
        self.assertFalse(cached['valid'])
        self.assertEqual(cached['reason'], 'waiting_for_post_gap_pair')
        self.assertEqual(cached['sample_time_s'], before['sample_time_s'])
        recovered = self.update(10.25, vx=.1)
        self.assertEqual(recovered['reason'], 'anchored')
        self.assertEqual(recovered['x_m'], before['x_m'])
        resumed = self.update(10.35, vx=.1)
        self.assertAlmostEqual(resumed['x_m'], .02)
        self.assertEqual(resumed['gap_count'], 1)

    def test_stale_future_reverse_and_large_gap_never_integrate(self):
        cases = [('stale', 10.1, 10.4), ('future', 10.2, 10.1),
                 ('reverse', 9.99, 10.1), ('sample_gap', 10.3, 10.3)]
        for name, stamp, now in cases:
            with self.subTest(case=name):
                core = WheelImuOdometry()
                core.update(*pair(10., vx=.1), 10.)
                result = core.update(*pair(stamp, vx=.1), now)
                self.assertFalse(result['valid'])
                self.assertEqual(result['x_m'], 0.)
                self.assertEqual(result['gap_count'], 1)

    def test_bias_not_ready_missing_sources_and_boot_mismatch_are_explicit(self):
        wheel, imu = pair(10.)
        imu.update(valid=False, raw_valid=True, bias_ready=False, calibration_id=None)
        self.assertEqual(self.core.update(wheel, imu, 10.)['reason'], 'imu_bias_not_ready')
        self.assertEqual(self.core.update(None, None, 10.)['reason'], 'missing_source')
        wheel, imu = pair(10.)
        imu['boot_id'] = 'different-boot'
        result = self.core.update(wheel, imu, 10.)
        self.assertEqual(result['reason'], 'source_boot_mismatch')
        self.assertEqual(result['gap_count'], 0, 'No trajectory exists during startup waiting')

    def test_bad_numeric_data_is_rejected_and_snapshot_is_detached(self):
        for value in (float('nan'), float('inf'), True, None):
            wheel, imu = pair(10.)
            wheel['vx_m_s'] = value
            self.assertFalse(self.core.update(wheel, imu, 10.)['valid'])
        result = self.update(10.1)
        original = copy.deepcopy(self.core.snapshot())
        result['fused']['x_m'] = 999.
        result['source_ids']['wheel']['session_id'] = 'wrong'
        self.assertEqual(self.core.snapshot(), original)

    def test_provisional_horizontal_floor_assumptions_are_visible(self):
        result = self.update(10.)
        self.assertTrue(result['provisional'])
        self.assertTrue(result['horizontal_floor_only'])
        self.assertTrue(result['gyro_branch_uses_wheel_translation'])
        self.assertFalse(result['yaw_sign_verified'])
        self.assertFalse(result['dynamic_tilt_compensated'])
        self.assertFalse(result['estimate_is_ground_truth'])
        self.assertFalse(result['world_localized'])


if __name__ == '__main__':
    unittest.main()
