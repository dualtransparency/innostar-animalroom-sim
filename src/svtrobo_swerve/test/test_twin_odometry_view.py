import copy
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from twin_odometry_view import MapAnchor, OdometryTrail


def snapshot(t=10., x=0., y=0., yaw=0., path=5., *, boot='boot', session='session',
             calibration='cal', frame='odom', gap=0, coverage=True, source='wheel_odometry'):
    identity = dict(boot_id=boot, session_id=session, calibration_id=calibration)
    raw = dict(identity, online=True, valid=True, sample_time_s=t, x_m=x, y_m=y,
               yaw_rad=yaw, path_m=path, vx_m_s=.1, vy_m_s=.02, wz_rad_s=.03,
               gap_count=gap, coverage_complete=coverage,
               config=dict(frame_id=frame, child_frame_id='base_link'))
    if source == 'wheel_imu_odometry':
        raw.update(source_ids=dict(wheel=dict(identity, session_id='w'),
                                   imu=dict(identity, session_id='i')), alignment_epoch=1)
    mod = dict(valid=True, fresh=True, identity=identity, source_stamp_ns=t*1e9,
               sample_time_s=t, gap_count=gap, coverage_complete=coverage, data=raw)
    return dict(boot_id=boot, captured_monotonic_ns=(t+.05)*1e9,
        modalities={source: mod}, base_pose=dict(valid=True, source=source, identity=identity,
            frame=frame, child_frame='base_link', source_stamp_ns=t*1e9,
            xyz=[x, y, 0.], yaw_rad=yaw, gap_count=gap, coverage_complete=coverage))


class OdometryTrailTests(unittest.TestCase):
    def test_pose_chords_are_not_source_distance_or_velocity_integration(self):
        trail = OdometryTrail()
        trail.update(snapshot())
        status = trail.update(snapshot(10.1, .3, .4, path=5.8))
        self.assertEqual(status['path_m'], 5.8)
        self.assertEqual(status['source_path_m'], 5.8)
        self.assertAlmostEqual(status['trace_path_m'], .5)
        self.assertEqual(status['current']['vx_m_s'], .1)
        self.assertFalse(status['gui_time_integrated'])
        self.assertFalse(status['world_localized'])

    def test_duplicate_does_not_grow_or_integrate(self):
        trail = OdometryTrail()
        trail.update(snapshot())
        for _ in range(30):
            s = snapshot()
            s['captured_monotonic_ns'] += 100_000_000
            result = trail.push(s)
        self.assertTrue(result['valid'])
        self.assertTrue(result['duplicate_source_sample'])
        self.assertEqual(result['point_count'], 1)
        self.assertEqual(result['trace_path_m'], 0)

    def test_stale_raw_timestamp_overrides_true_flags(self):
        trail = OdometryTrail()
        trail.update(snapshot())
        s = snapshot()
        s['captured_monotonic_ns'] += 800_000_000
        result = trail.update(s)
        self.assertFalse(result['valid'])
        self.assertTrue(result['trace_paused'])
        self.assertIsNone(result['x_m'])
        self.assertEqual(result['gap_count'], 1)
        for _ in range(10):
            self.assertEqual(trail.update(s)['gap_count'], 1)
        result = trail.update(snapshot(10.1, x=1., path=6.))
        self.assertEqual(len(result['segments']), 2)
        self.assertEqual(result['trace_path_m'], 0)

    def test_stale_recovery_same_source_sample_waits_for_new_stamp(self):
        trail = OdometryTrail()
        trail.update(snapshot())
        invalid = snapshot()
        invalid['modalities']['wheel_odometry']['valid'] = False
        trail.update(invalid)
        same = trail.update(snapshot())
        self.assertTrue(same['valid'])
        self.assertTrue(same['trace_paused'])
        self.assertEqual(same['point_count'], 1)
        fresh = trail.update(snapshot(10.1))
        self.assertEqual(len(fresh['segments']), 2)

    def test_all_identity_components_and_frames_break_lines(self):
        for change in [dict(boot='b2'), dict(session='s2'), dict(calibration='c2'), dict(frame='odom2')]:
            with self.subTest(change=change):
                trail = OdometryTrail()
                trail.update(snapshot())
                result = trail.update(snapshot(10.1, x=30., path=0., **change))
                self.assertTrue(result['valid'])
                self.assertEqual(result['gap_count'], 1)
                self.assertEqual(result['trace_path_m'], 0)
                self.assertEqual(len(result['segments']), 2)

    def test_coverage_gap_breaks_once_then_retains_incomplete_local_segment(self):
        trail = OdometryTrail()
        trail.update(snapshot())
        result = trail.update(snapshot(10.1, x=1., path=6., gap=1, coverage=False))
        self.assertEqual(result['trace_path_m'], 0)
        self.assertEqual(result['gap_count'], 1)
        result = trail.update(snapshot(10.2, x=1.1, path=6.1, gap=1, coverage=False))
        self.assertTrue(result['valid'])
        self.assertFalse(result['coverage_complete'])
        self.assertEqual(result['gap_count'], 1)
        self.assertAlmostEqual(result['trace_path_m'], .1)
        self.assertEqual(result['segments'][-1]['break_reason'], 'source_coverage_gap')

    def test_preexisting_gap_is_reported_without_fabricated_history(self):
        result = OdometryTrail().update(snapshot(gap=12, coverage=False))
        self.assertTrue(result['valid'])
        self.assertFalse(result['coverage_complete'])
        self.assertEqual(result['source_gap_count'], 12)
        self.assertEqual(result['gap_count'], 0)
        self.assertEqual(result['point_count'], 1)

    def test_time_reversal_rejects_until_high_water_passed(self):
        trail = OdometryTrail()
        trail.update(snapshot())
        for t in (9.9, 9.95):
            result = trail.update(snapshot(t))
            self.assertFalse(result['valid'])
            self.assertEqual(result['reason'], 'source_time_reversed')
            self.assertEqual(result['point_count'], 1)
        result = trail.update(snapshot(10.1, x=.1, path=5.1))
        self.assertEqual(len(result['segments']), 2)
        self.assertEqual(result['trace_path_m'], 0)

    def test_same_timestamp_changed_pose_path_or_velocity_is_rejected(self):
        for field in ('x_m', 'y_m', 'yaw_rad', 'path_m', 'vx_m_s'):
            with self.subTest(field=field):
                trail = OdometryTrail()
                trail.update(snapshot())
                s = snapshot()
                s['modalities']['wheel_odometry']['data'][field] += .1
                if field in ('x_m', 'y_m'):
                    s['base_pose']['xyz'][0 if field == 'x_m' else 1] += .1
                elif field == 'yaw_rad':
                    s['base_pose']['yaw_rad'] += .1
                self.assertFalse(trail.update(s)['valid'])
                self.assertEqual(trail.summary()['point_count'], 1)

    def test_path_reversal_is_not_joined(self):
        trail = OdometryTrail()
        trail.update(snapshot())
        result = trail.update(snapshot(10.1, x=.1, path=4.))
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'source_path_reversed')

    def test_ui_observation_pause_breaks_even_when_source_is_fresh(self):
        trail = OdometryTrail(max_sample_gap_s=.5)
        trail.update(snapshot())
        result = trail.update(snapshot(11., x=.2, path=5.2))
        self.assertTrue(result['valid'])
        self.assertEqual(result['segments'][-1]['break_reason'], 'observation_time_gap')
        self.assertEqual(result['trace_path_m'], 0)

    def test_old_points_and_metadata_are_bounded_and_path_is_window_only(self):
        trail = OdometryTrail(max_points=3)
        for i in range(20):
            result = trail.update(snapshot(10+i*.1, x=i*.01, path=5+i*.01))
        self.assertEqual(result['point_count'], 3)
        self.assertAlmostEqual(result['trace_path_m'], .02)
        self.assertAlmostEqual(result['source_path_m'], 5.19)
        for i in range(20):
            result = trail.update(snapshot(12+i*.1, session=str(i)))
        self.assertEqual(len(result['segments']), 3)
        self.assertLessEqual(len(trail._metadata), 3)

    def test_outputs_are_detached_from_internal_state(self):
        trail = OdometryTrail()
        s = snapshot()
        result = trail.update(s)
        s['base_pose']['xyz'][0] = 500
        result['current']['identity']['session_id'] = 'changed'
        result['segments'][0]['points'][0]['x_m'] = 500
        result['segments'][0]['identity']['session_id'] = 'changed'
        self.assertEqual(trail.summary()['x_m'], 0)
        self.assertEqual(trail.segments()[0]['points'][0]['x_m'], 0)
        self.assertEqual(trail.segments()[0]['identity']['session_id'], 'session')

    def test_invalid_base_identity_frame_or_timestamp_is_rejected(self):
        for field, value in [('identity', {}), ('source', 'wheel_imu_odometry'),
                             ('frame', 'other'), ('source_stamp_ns', 1.)]:
            with self.subTest(field=field):
                s = snapshot()
                s['base_pose'][field] = value
                self.assertFalse(OdometryTrail().update(s)['valid'])

    def test_nonfinite_pose_and_future_source_are_rejected(self):
        for value in (float('nan'), float('inf'), True, None):
            s = snapshot()
            s['modalities']['wheel_odometry']['data']['x_m'] = value
            self.assertFalse(OdometryTrail().update(s)['valid'])
        s = snapshot()
        s['captured_monotonic_ns'] = 9e9
        self.assertFalse(OdometryTrail().update(s)['valid'])

    def test_missing_coverage_and_velocity_not_fabricated(self):
        s = snapshot()
        del s['modalities']['wheel_odometry']['data']['coverage_complete']
        self.assertFalse(OdometryTrail().update(s)['valid'])
        s = snapshot()
        del s['modalities']['wheel_odometry']['data']['vx_m_s']
        result = OdometryTrail().update(s)
        self.assertTrue(result['valid'])
        self.assertIsNone(result['current']['vx_m_s'])

    def test_fusion_is_separate_and_alignment_or_upstream_change_breaks(self):
        trail = OdometryTrail(source='wheel_imu_odometry')
        trail.update(snapshot(source='wheel_imu_odometry', frame='odom_wheel_imu'))
        for i, field in enumerate(('epoch', 'upstream')):
            s = snapshot(10.1+i*.1, x=i+1, path=6+i, source='wheel_imu_odometry', frame='odom_wheel_imu')
            data = s['modalities']['wheel_imu_odometry']['data']
            data['alignment_epoch'] = 2
            if field == 'upstream':
                data['source_ids']['imu']['session_id'] = 'new_imu'
            result = trail.update(s)
            self.assertTrue(result['valid'])
            self.assertEqual(result['trace_path_m'], 0)
        self.assertEqual(len(result['segments']), 3)
        self.assertFalse(OdometryTrail().update(s)['valid'])

    def test_no_samples_and_errors_are_json_serializable(self):
        trail = OdometryTrail()
        for s in (None, {}, {'boot_id': 'b'}, snapshot()):
            json.dumps(trail.update(s), allow_nan=False)
        self.assertFalse(OdometryTrail().summary()['valid'])

    def test_parameter_bounds(self):
        for n in (0, 1, 2001, True, 2.5):
            with self.assertRaises(ValueError):
                OdometryTrail(max_points=n)
        for source in ('odom', None):
            with self.assertRaises(ValueError):
                OdometryTrail(source=source)


class MapAnchorTests(unittest.TestCase):
    def test_se2_rotation_translation(self):
        result = MapAnchor(10., -2., math.pi/2).transform(1., 2., math.pi/2)
        self.assertAlmostEqual(result['x_m'], 8.)
        self.assertAlmostEqual(result['y_m'], -1.)
        self.assertAlmostEqual(abs(result['yaw_rad']), math.pi)
        self.assertTrue(result['display_transform_only'])
        self.assertFalse(result['world_localized'])
        self.assertFalse(result['drift_corrected'])

    def test_nonzero_odom_reference_is_not_mistaken_for_origin(self):
        odom = dict(x_m=4., y_m=2., yaw_rad=.4)
        known = dict(x_m=10., y_m=-3., yaw_rad=1.2)
        original = copy.deepcopy(odom)
        anchor = MapAnchor.from_reference(odom, known)
        result = anchor.transform(**odom)
        for key in known:
            self.assertAlmostEqual(result[key], known[key])
        self.assertEqual(odom, original)
        moved = anchor.transform(odom['x_m']+1., odom['y_m'], odom['yaw_rad'])
        self.assertAlmostEqual(math.hypot(moved['x_m']-result['x_m'], moved['y_m']-result['y_m']), 1.)

    def test_bad_inputs_rejected(self):
        for val in (float('nan'), float('inf'), True, None):
            with self.assertRaises(ValueError):
                MapAnchor(val, 0., 0.)
            with self.assertRaises(ValueError):
                MapAnchor().transform(val, 0.)
        with self.assertRaises(ValueError):
            MapAnchor.from_reference({}, {})


if __name__ == '__main__':
    unittest.main()
