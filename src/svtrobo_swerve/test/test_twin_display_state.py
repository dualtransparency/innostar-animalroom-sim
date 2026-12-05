"""Presentation must not turn old feedback into current robot status."""
import copy
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from twin_display_state import build_display_state, thermal_summary, depth_summary


def snapshot():
    source = dict(valid=True, fresh=True, source_stamp_ns=10_000_000_000, data={})
    modalities = {name: copy.deepcopy(source) for name in ('zed', 'zed_imu', 'distance', 'wheel_odometry', 'upper_body')}
    modalities['zed']['data'] = {'observed_fps': 15.}
    modalities['zed_imu'].update(yaw_valid=True, data={'yaw_rad': .2, 'bias_ready': True,
        'vertical_wz_rad_s': .01, 'gravity_unit_sensor': [-1., 0., 0.]})
    modalities['wheel_odometry'].update(hardware_feedback_valid=True,
        data={'feedback': {'wheel_rpm': [0., 0., 0., 0.], 'steering_rad': [0., .1, .2, .3]}})
    modalities['distance']['channels'] = {name: {'valid': True, 'distance_m': .8, 'direction_verified': False}
        for name in ('front', 'right', 'rear', 'left')}
    modalities['upper_body']['data'] = {'arms': {'left': {'1': {'valid': True, 'status_nibble': 0}}}}
    return dict(boot_id='boot', captured_monotonic_ns=10_100_000_000, modalities=modalities,
        image_refs={'left': {'valid': True}, 'right': {'valid': True}}, joint_positions_rad_m={'a': .1})


def odometry():
    return dict(source='wheel_odometry', valid=True, current={'x_m': .3, 'y_m': .1, 'yaw_rad': .2,
        'vx_m_s': .12, 'vy_m_s': .05, 'wz_rad_s': .01}, path_m=3.5, coverage_complete=False,
        segments=[{'points': [{'x_m': 0., 'y_m': 0.}, {'x_m': .3, 'y_m': .1}]}])


class DisplayStateTests(unittest.TestCase):
    def test_depth_needs_fresh_matched_metric_source_and_preserves_other_modalities(self):
        snap = self.thermal_snapshot()
        source = dict(valid=True, fresh=True, source_stamp_ns=10_000_000_000,
            data=dict(kind='zed_depth', available=True, unit='m', method='opencv_sgbm_cpu',
                observed_fps=5., visualization_range_m=[.3, 8.], valid_fraction=.7, depth_accuracy_verified=False))
        snap['modalities']['zed_depth'] = source
        snap['image_refs'].update(depth={'valid': True}, depth_left={'valid': True})
        state = build_display_state(snap, odometry())
        self.assertTrue(state['depth']['valid']); self.assertEqual(state['depth']['fps'], 5.)
        self.assertFalse(state['depth']['depth_accuracy_verified'])
        self.assertEqual(state['depth']['visualization_range_m'], [.3, 8.])
        for field, changes in [('data', {'unit': 'mm'}), ('data', {'method': 'unknown'}),
                               ('data', {'available': False}), ('source', {'source_stamp_ns': 8_000_000_000}),
                               ('source', {'source_stamp_ns': 11_000_000_000}), ('source', {'valid': False})]:
            original = copy.deepcopy(source)
            (source['data'] if field == 'data' else source).update(changes)
            state = build_display_state(snap, odometry())
            self.assertFalse(state['depth']['valid']); self.assertIsNone(state['depth']['fps'])
            self.assertTrue(state['thermal']['image_valid']); self.assertTrue(state['camera']['eyes']['left'])
            source.clear(); source.update(original)
        snap['image_refs']['depth_left']['valid'] = False
        self.assertFalse(depth_summary(snap)['valid'])

    def thermal_snapshot(self):
        snap = snapshot()
        snap['modalities']['thermal'] = dict(valid=True, fresh=True,
            source_stamp_ns=10_000_000_000, data=dict(observed_fps=25.,
                temperature=dict(available=True, unit='degC', min_c=0., max_c=35., center_c=23.,
                                 method='device_temperature', calibration_verified=False, reason='ok'),
                recording=dict(active=True, frames=120, path='/tmp/thermal_session')))
        snap['image_refs']['thermal'] = {'valid': True}
        return snap

    def test_thermal_device_values_do_not_claim_calibrated_accuracy(self):
        snap = self.thermal_snapshot()
        state = build_display_state(snap, odometry())['thermal']
        self.assertTrue(state['valid']); self.assertTrue(state['image_valid'])
        self.assertTrue(state['available']); self.assertEqual(state['min_c'], 0.)
        self.assertEqual(state['max_c'], 35.); self.assertEqual(state['center_c'], 23.)
        self.assertFalse(state['calibration_verified']); self.assertIn('accuracy unverified', state['note'])
        self.assertTrue(state['recording']['active']); self.assertEqual(state['recording']['frames'], 120)

    def test_thermal_image_does_not_imply_temperature(self):
        snap = self.thermal_snapshot()
        snap['modalities']['thermal']['data']['temperature']['available'] = False
        state = thermal_summary(snap)
        self.assertTrue(state['image_valid']); self.assertFalse(state['available'])
        self.assertIsNone(state['min_c']); self.assertIsNone(state['max_c']); self.assertIsNone(state['center_c'])
        self.assertIn('temperature unavailable', state['note'])

    def test_thermal_invalid_center_does_not_hide_valid_minimum_and_maximum(self):
        snap = self.thermal_snapshot()
        snap['modalities']['thermal']['data']['temperature']['center_c'] = None
        state = thermal_summary(snap)
        self.assertTrue(state['available']); self.assertTrue(state['image_valid'])
        self.assertEqual(state['min_c'], 0.); self.assertEqual(state['max_c'], 35.)
        self.assertIsNone(state['center_c'])
        self.assertIn('center pixel unavailable', state['note'])

    def test_thermal_stale_future_and_offline_clear_values_and_recording(self):
        for changes in ({'source_stamp_ns': 8_000_000_000}, {'source_stamp_ns': 11_000_000_000},
                        {'valid': False}, {'fresh': False}):
            snap = self.thermal_snapshot(); snap['modalities']['thermal'].update(changes)
            state = thermal_summary(snap)
            self.assertFalse(state['valid']); self.assertFalse(state['image_valid'])
            self.assertFalse(state['available']); self.assertIsNone(state['center_c'])
            self.assertFalse(state['recording']['active']); self.assertIsNone(state['recording']['frames'])

    def test_thermal_rejects_malformed_temperature_but_preserves_live_image(self):
        for changes in ({'unit': 'raw'}, {'center_c': float('nan')}, {'min_c': True},
                        {'min_c': 40.}, {'max_c': 20.}):
            snap = self.thermal_snapshot(); snap['modalities']['thermal']['data']['temperature'].update(changes)
            state = thermal_summary(snap)
            self.assertTrue(state['image_valid']); self.assertFalse(state['available'])
            self.assertIsNone(state['center_c']); self.assertFalse(state['calibration_verified'])

    def test_missing_thermal_source_is_unavailable_without_affecting_rgb(self):
        state = build_display_state(snapshot(), odometry())
        self.assertTrue(state['camera']['valid']); self.assertFalse(state['thermal']['valid'])
        self.assertIsNone(state['thermal']['center_c'])

    def test_stale_modalities_cannot_become_zero_or_live(self):
        snap = snapshot()
        for source in snap['modalities'].values(): source['source_stamp_ns'] = 8_000_000_000
        state = build_display_state(snap, odometry())
        self.assertFalse(state['camera']['valid']); self.assertFalse(state['camera']['eyes']['left'])
        self.assertIsNone(state['imu']['yaw_rad']); self.assertIsNone(state['imu']['wz_rad_s'])
        self.assertIsNone(state['odometry']['current']); self.assertIsNone(state['odometry']['path_m'])
        self.assertIsNone(state['chassis']['wheels'][0]['rpm'])
        self.assertTrue(all(c['distance_m'] is None for c in state['distance']['channels']))
        self.assertIn('last pose', state['robot']['note'])

    def test_future_source_timestamp_is_not_live(self):
        snap = snapshot(); snap['modalities']['zed']['source_stamp_ns'] = 11_000_000_000
        self.assertFalse(build_display_state(snap, odometry())['camera']['valid'])

    def test_partial_range_and_unverified_directions_are_visible(self):
        snap = snapshot(); snap['modalities']['distance']['channels']['right'].update(valid=False, distance_m=.1)
        state = build_display_state(snap, odometry())['distance']
        self.assertEqual(state['valid_count'], 3)
        self.assertIsNone(state['channels'][1]['distance_m'])
        self.assertFalse(state['direction_verified']); self.assertIn('unverified', state['note'])

    def test_imu_does_not_invent_body_attitude(self):
        imu = build_display_state(snapshot(), odometry())['imu']
        self.assertAlmostEqual(imu['yaw_rad'], .2)
        self.assertFalse(imu['orientation_available']); self.assertNotIn('roll_rad', imu)
        self.assertIn('Relative gyro heading', imu['note']); self.assertIn('pending', imu['note'])

    def test_odometry_preserves_segment_gaps_and_session_distance(self):
        odom = odometry(); odom['segments'].append({'points': [{'x_m': 3., 'y_m': 1.}]})
        state = build_display_state(snapshot(), odom)['odometry']
        self.assertEqual(len(state['segments']), 2)
        self.assertEqual(state['path_m'], 3.5); self.assertAlmostEqual(state['speed_m_s'], .13)
        self.assertIn('Local', state['note']); self.assertIn('gaps', state['note'])

    def test_selection_is_not_execution(self):
        state = build_display_state(snapshot(), odometry(), proposal={'source': {'title': '右手招呼'}})['task']
        self.assertEqual(state['title'], 'Say hello'); self.assertEqual(state['status'], 'Selected · preview required')
        self.assertFalse(state['active']); self.assertIsNone(state['progress'])

    def test_absent_proposal_and_disconnected_backend_do_not_imply_readiness(self):
        view = dict(connected=False, preview_checked=True,
                    state=dict(boot_id='boot', monotonic_s=10., phase='idle'),
                    prepared={'upper_body_skipped': True},
                    program={'source': {'title': '旧计划'}})
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertEqual(state['source'], 'observation'); self.assertEqual(state['phase'], 'idle')
        self.assertEqual(state['title'], 'No task selected')
        self.assertEqual(state['status'], 'Choose a plan in Studio')
        self.assertFalse(state['active']); self.assertIsNone(state['progress'])

    def test_preview_validation_is_distinct_from_execution_readiness(self):
        view = dict(connected=True, preview_checked=True,
                    state=dict(boot_id='boot', monotonic_s=10., phase='idle'))
        state = build_display_state(snapshot(), odometry(), task_view=view,
                                    proposal={'source': {'title': '右手招呼'}})['task']
        self.assertEqual(state['phase'], 'selected')
        self.assertEqual(state['status'], 'Preview validated · review execution in Studio')
        self.assertFalse(state['active']); self.assertIsNone(state['progress'])

    def test_gui_task_has_priority_and_uses_executing_program_title(self):
        gui = dict(boot_id='boot', monotonic_s=10., request_id='gui', phase='running', stage='running',
            active_segment_index=1, active_segment_count=4, tracking={'progress_m': .1, 'remaining_m': .1})
        inputs = dict(boot_id='boot', monotonic_s=10., active=True, request_id='pad', direction='left')
        social = dict(inputs, phase='running', stage='running')
        state = build_display_state(snapshot(), odometry(),
            task_view={'connected': True, 'state': gui, 'program': {'source': {'title': '执行中计划'}}},
            proposal={'source': {'title': '所选另一计划'}}, social_state=social, social_input=inputs)['task']
        self.assertTrue(state['active']); self.assertEqual(state['title'], '执行中计划')
        self.assertEqual(state['source'], 'gui'); self.assertAlmostEqual(state['progress'], .375)

    def test_disconnected_cached_running_task_is_not_current(self):
        gui = dict(boot_id='boot', monotonic_s=10., request_id='gui', phase='running', stage='running')
        for connected, changes in [(False, {}), (True, {'boot_id': 'old'}), (True, {'monotonic_s': 8.}), (True, {'monotonic_s': 11.})]:
            state = build_display_state(snapshot(), odometry(), task_view={'connected': connected, 'state': dict(gui, **changes)})['task']
            self.assertFalse(state['active']); self.assertEqual(state['phase'], 'unknown')

    def test_upper_body_degradation_is_distinct_from_cancel_or_full_body_execution(self):
        gui = dict(boot_id='boot', monotonic_s=10., request_id='gui', phase='running',
                   stage='limbs_degrading', upper_body_skipped=True)
        view = {'connected':True, 'state':gui}
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertTrue(state['active']);self.assertIn('task retained',state['status'])
        self.assertIn('stop verification',state['note'])
        gui['stage'] = 'base_only_continuing'
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertIn('Base-only',state['status']);self.assertIn('no retry',state['note'])
        gui['stage'] = 'obstacle_paused'
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertIn('Obstacle pause',state['status'])
        gui['monotonic_s'] = 8.
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertEqual(state['phase'],'unknown');self.assertNotIn('Base-only',state['status'])

    def test_base_only_preparation_and_partial_completion_history_are_explicit(self):
        result = {'completed':True,'base_completed':True,'upper_body_skipped':True}
        gui = dict(boot_id='boot', monotonic_s=10., phase='finished', stage='idle',
                   last_execution={'phase':'finished','stop_confirmed':True,'result':result})
        view = {'connected':True,'state':gui,'preview_checked':True,
                'prepared':{'upper_body_skipped':True,'warnings':[{'message':'略过臂手'}]},
                'program':{'source':{'title':'闭合巡游 · 仅底盘'}}}
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertFalse(state['active']);self.assertIn('仅底盘',state['title']);self.assertIn('arm and hand expression skipped',state['note'])
        self.assertEqual(state['history'],'Previous base route complete · upper-body expression skipped')
        view['prepared'] = {'warnings':[]};view['program'] = {}
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertNotIn('skipped',state['note']);self.assertIn('Previous base',state['history'])
        result['error'] = '停止异常'
        state = build_display_state(snapshot(), odometry(), task_view=view)['task']
        self.assertIn('issue needs review',state['history'])

    def test_gamepad_execution_requires_matching_fresh_input_and_state(self):
        inputs = dict(boot_id='boot', monotonic_s=10., active=True, request_id='pad', direction='left')
        social = dict(inputs, phase='running', stage='running')
        state = build_display_state(snapshot(), odometry(), social_state=social, social_input=inputs)['task']
        self.assertTrue(state['active']); self.assertEqual(state['title'], 'Guide left')
        for changes in ({'request_id': 'other'}, {'monotonic_s': 8.}, {'boot_id': 'old'}):
            state = build_display_state(snapshot(), odometry(), social_state=dict(social, **changes), social_input=inputs)['task']
            self.assertFalse(state['active']); self.assertEqual(state['phase'], 'unknown')

    def test_history_and_manual_armed_do_not_claim_active_movement(self):
        inputs = dict(boot_id='boot', monotonic_s=10., active=False, armed=True, request_id='pad')
        social = dict(inputs, phase='finished', stop_confirmed=True)
        state = build_display_state(snapshot(), odometry(), social_state=social, social_input=inputs)['task']
        self.assertEqual(state['source'], 'gamepad'); self.assertFalse(state['active'])
        self.assertEqual(state['status'], 'Gamepad enabled'); self.assertEqual(state['history'], 'Previous task complete')

    def test_invalid_numeric_feedback_and_missing_input_are_serializable(self):
        snap = snapshot(); snap['modalities']['wheel_odometry']['data']['feedback']['wheel_rpm'][0] = math.nan
        state = build_display_state(snap, {})
        self.assertIsNone(state['chassis']['wheels'][0]['rpm']); self.assertFalse(state['chassis']['valid'])
        self.assertIsNone(state['chassis']['moving'])
        json.dumps(state, allow_nan=False)
        json.dumps(build_display_state(None, None), allow_nan=False)

    def test_source_objects_are_unchanged(self):
        snap, odom = snapshot(), odometry(); before = copy.deepcopy((snap, odom))
        build_display_state(snap, odom)
        self.assertEqual((snap, odom), before)


if __name__ == '__main__': unittest.main()
