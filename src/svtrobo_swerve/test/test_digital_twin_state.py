"""Source freshness and uncertainty semantics without hardware access."""
import copy
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import digital_twin_state as twin

BOOT, NOW = 'test-boot', 100_000_000_000
STAMP = NOW-100_000_000


def mapping():
    original = json.loads(twin.DEFAULT_MAPPING.read_text())
    names = {'openarm_left_joint1', 'lh_thumb_cmc_pitch', 'front_left_steer_joint',
             'front_left_wheel_joint', 'lift_joint'}
    original['joints'] = [e for e in original['joints'] if e['model_joint'] in names]
    return original


def document(name):
    return dict(kind=name, boot_id=BOOT, online=True, valid=True,
                monotonic_ns=STAMP, monotonic_s=STAMP/1e9,
                sample_time_s=STAMP/1e9, session_id=name+'-session',
                calibration_id=name+'-calibration', sequence=12,
                gap_count=0, coverage_complete=True)


def fixtures():
    docs = {name: document(name) for name in twin.SOURCES}
    arm = dict(position_rad=.2, status_nibble=0, valid=True, bus='can0', monotonic_ns=STAMP)
    joint = dict(position_rad=.2, valid=True, monotonic_ns=STAMP)
    docs['upper_body'].update(physical_mapping={'can0': 'left', 'can1': 'right'},
        arms={'left': {'1': arm}}, joints={'openarm_left_joint1': joint},
        hands={'left': dict(valid=True, bus='can0', can_id=40, fields={
            'position_raw': dict(values=[155, 255, 255, 255, 255, 255], monotonic_ns=STAMP),
            'fault_raw': dict(values=[0]*6, monotonic_ns=STAMP)})})
    docs['wheel_odometry'].update(x_m=1., y_m=2., yaw_rad=.3,
        config=dict(physical_wheel_order=['FL', 'FR', 'RL', 'RR'], frame_id='odom'),
        feedback=dict(valid=True, steering_rad=[.1, .2, .3, .4], wheel_rpm=[1., 2., 3., 4.],
                      source_times_s=[STAMP/1e9]*8))
    docs['zed_imu'].update(raw_valid=True, bias_ready=True, yaw_rad=.31,
                           gyro_rad_s=[0., 0., .01], accel_m_s2=[0., 0., 9.81])
    docs['wheel_imu_odometry']['source_ids'] = {
        'wheel': twin.identity(docs['wheel_odometry']), 'imu': twin.identity(docs['zed_imu'])}
    docs['distance']['sensors'] = {direction: dict(valid=True, status_code=0,
        status='valid', address=81+i, distance_m=.3+i*.1, monotonic_ns=STAMP)
        for i, direction in enumerate(('front', 'right', 'rear', 'left'))}
    docs['distance']['direction_mapping_verified'] = False
    docs['zed']['images'] = {side: dict(path='/run/svtrobo-telemetry/zed_'+side+'_0.jpg', sha256='a'*64)
                             for side in ('left', 'right')}
    return docs


class DigitalTwinStateTests(unittest.TestCase):
    def setUp(self):
        self.docs, self.mapping = fixtures(), mapping()
        for owner, name in ((socket, 'socket'), (subprocess, 'Popen')):
            guard = patch.object(owner, name, side_effect=AssertionError('No hardware/process I/O'))
            guard.start(); self.addCleanup(guard.stop)

    def build(self):
        return twin.build_snapshot(self.docs, BOOT, NOW, self.mapping)

    def test_thermal_single_image_reference_and_independent_temperature_availability(self):
        self.docs['thermal'].update(image=dict(path='/run/svtrobo-telemetry/thermal_0.jpg', sha256='b'*64),
            temperature=dict(available=False, min_c=None, max_c=None, center_c=None))
        result = self.build()
        self.assertTrue(result['modalities']['thermal']['valid'])
        self.assertTrue(result['image_refs']['thermal']['valid'])
        self.assertFalse(result['image_refs']['thermal']['content_verified'])
        self.assertEqual(result['image_refs']['thermal']['sha256'], 'b'*64)
        self.assertFalse(result['modalities']['thermal']['data']['temperature']['available'])

    def test_thermal_stale_or_offline_pointer_cannot_be_live(self):
        self.docs['thermal']['image'] = dict(path='/run/svtrobo-telemetry/thermal_0.jpg', sha256='b'*64)
        self.docs['thermal']['online'] = False
        self.assertFalse(self.build()['image_refs']['thermal']['valid'])
        self.docs['thermal'].update(online=True, monotonic_ns=NOW-2_000_000_000, monotonic_s=(NOW-2_000_000_000)/1e9)
        self.assertFalse(self.build()['image_refs']['thermal']['valid'])

    def test_depth_pair_keeps_source_timestamp_and_rejects_bad_units_or_old_frames(self):
        source = self.docs['zed_depth']
        source.update(available=True, unit='m', method='opencv_sgbm_cpu',
            image=dict(path='/run/svtrobo-telemetry/depth_0.jpg', sha256='c'*64),
            left_image=dict(path='/run/svtrobo-telemetry/depth_left_0.jpg', sha256='d'*64))
        result = self.build()
        for key in ('depth', 'depth_left'):
            self.assertTrue(result['image_refs'][key]['valid'])
            self.assertFalse(result['image_refs'][key]['content_verified'])
            self.assertEqual(result['image_refs'][key]['source_stamp_ns'], STAMP)
        for changes in ({'unit': 'mm'}, {'method': 'unknown'}, {'available': False},
                        {'online': False}, {'monotonic_ns': NOW-2_000_000_000, 'monotonic_s': (NOW-2_000_000_000)/1e9}):
            original = source.copy(); source.update(changes)
            result = self.build()
            self.assertFalse(result['image_refs']['depth']['valid'])
            self.assertFalse(result['image_refs']['depth_left']['valid'])
            self.assertTrue(result['image_refs']['left']['valid'])
            source.clear(); source.update(original)

    def test_missing_thermal_does_not_remove_existing_modalities(self):
        del self.docs['thermal']
        result = self.build()
        self.assertFalse(result['modalities']['thermal']['valid'])
        self.assertTrue(result['image_refs']['left']['valid'])
        self.assertTrue(result['modalities']['wheel_odometry']['valid'])

    def test_live_candidates_are_marked_and_unknown_positions_omitted(self):
        result = self.build()
        self.assertEqual(result['kind'], 'digital_twin_snapshot')
        self.assertEqual(len(result['joint_positions_rad_m']), 3)
        self.assertAlmostEqual(result['joint_positions_rad_m']['openarm_left_joint1'], .2)
        self.assertAlmostEqual(result['joint_positions_rad_m']['front_left_steer_joint'], .1)
        self.assertAlmostEqual(result['joint_positions_rad_m']['lh_thumb_cmc_pitch'], 100*.58/255)
        self.assertIn('lift_joint', result['withheld_joints'])
        self.assertIn('front_left_wheel_joint', result['withheld_joints'])
        self.assertFalse(result['hardware_control_available'])
        self.assertFalse(result['physical_calibration_complete'])
        self.assertTrue(all(q['candidate'] and not q['calibrated'] for q in result['joint_quality'].values()))
        self.assertAlmostEqual(result['joint_velocities_rad_s']['front_left_wheel_joint'], 2*3.141592653589793/60)

    def test_snapshot_does_not_mutate_sources_or_mapping(self):
        before = copy.deepcopy((self.docs, self.mapping))
        self.build()
        self.assertEqual(before, (self.docs, self.mapping))

    def test_raw_hand_bytes_remain_available_and_are_not_called_radians(self):
        r = self.build()
        self.assertEqual(r['modalities']['upper_body']['data']['hands']['left']['fields']['position_raw']['values'][0], 155)
        self.assertEqual(r['joint_quality']['lh_thumb_cmc_pitch']['source_value'], 155)
        self.mapping['joints'] = [e for e in self.mapping['joints'] if e['model_joint']=='lh_thumb_cmc_pitch']
        self.mapping['joints'][0]['scale_to_model_unit'] = None
        self.assertFalse(self.build()['joint_positions_rad_m'])

    def test_wrong_boot_withholds_only_affected_source(self):
        self.docs['upper_body']['boot_id'] = 'old-boot'
        r = self.build()
        self.assertEqual(r['modalities']['upper_body']['reason'], 'wrong_boot')
        self.assertNotIn('openarm_left_joint1', r['joint_positions_rad_m'])
        self.assertNotIn('lh_thumb_cmc_pitch', r['joint_positions_rad_m'])
        self.assertTrue(r['base_pose']['valid'])

    def test_fresh_publication_does_not_refresh_old_arm_sample(self):
        self.docs['upper_body']['arms']['left']['1']['monotonic_ns'] = NOW-2_000_000_000
        r = self.build()
        self.assertTrue(r['modalities']['upper_body']['valid'])
        self.assertNotIn('openarm_left_joint1', r['joint_positions_rad_m'])

    def test_original_joint_sample_timestamp_is_preserved(self):
        stamp = STAMP-20_000_000
        self.docs['upper_body']['joints']['openarm_left_joint1']['monotonic_ns'] = stamp
        q = self.build()['joint_quality']['openarm_left_joint1']
        self.assertEqual(q['source_stamp_ns'], stamp)
        self.assertAlmostEqual(q['age_s'], .12)

    def test_resident_arm_only_snapshot_does_not_reuse_old_hand(self):
        first = self.build()
        self.assertIn('lh_thumb_cmc_pitch', first['joint_positions_rad_m'])
        self.docs['upper_body']['hands']['left']['valid'] = False
        self.docs['upper_body']['source'] = 'resident_snapshot'
        self.assertNotIn('lh_thumb_cmc_pitch', self.build()['joint_positions_rad_m'])

    def test_faulted_arm_and_hand_are_withheld(self):
        self.docs['upper_body']['arms']['left']['1']['status_nibble'] = 8
        self.docs['upper_body']['hands']['left']['fields']['fault_raw']['values'][0] = 1
        r = self.build()
        self.assertNotIn('openarm_left_joint1', r['joint_positions_rad_m'])
        self.assertNotIn('lh_thumb_cmc_pitch', r['joint_positions_rad_m'])

    def test_old_header_or_future_timestamp_is_not_live(self):
        for stamp in (NOW-1_000_000_000, NOW+1_000_000):
            with self.subTest(stamp=stamp):
                self.docs['upper_body'].update(monotonic_ns=stamp, monotonic_s=stamp/1e9)
                self.assertFalse(self.build()['modalities']['upper_body']['valid'])

    def test_timestamp_unit_disagreement_rejected(self):
        self.docs['upper_body']['monotonic_s'] += .1
        self.assertFalse(self.build()['modalities']['upper_body']['valid'])

    def test_wheel_sample_freshness_is_independent_of_heartbeat(self):
        self.docs['wheel_odometry']['sample_time_s'] -= 1.
        r = self.build()
        self.assertFalse(r['base_pose']['valid'])
        self.assertNotIn('front_left_steer_joint', r['joint_positions_rad_m'])

    def test_actual_can_source_times_are_required(self):
        self.docs['wheel_odometry']['feedback']['source_times_s'][4] -= .3
        r = self.build()
        self.assertFalse(r['base_pose']['valid'])
        self.assertFalse(r['joint_velocities_rad_s'])

    def test_physical_order_is_not_silently_guessed(self):
        self.docs['wheel_odometry']['config']['physical_wheel_order'] = ['FR','FL','RL','RR']
        self.assertFalse(self.build()['base_pose']['valid'])

    def test_local_pose_retains_gap_and_world_uncertainty(self):
        self.docs['wheel_odometry'].update(coverage_complete=False, gap_count=2)
        pose = self.build()['base_pose']
        self.assertTrue(pose['valid'])
        self.assertFalse(pose['coverage_complete'])
        self.assertEqual(pose['gap_count'], 2)
        self.assertFalse(pose['world_localized'])
        self.assertFalse(pose['height_and_tilt_measured'])
        self.assertEqual(pose['xyz'], [1., 2., 0.])

    def test_new_session_is_visible_and_never_accumulated_with_previous(self):
        old = self.build()
        self.docs['wheel_odometry'].update(session_id='new-session', x_m=0., y_m=0., yaw_rad=0.)
        new = self.build()
        self.assertNotEqual(old['base_pose']['identity'], new['base_pose']['identity'])
        self.assertEqual(new['base_pose']['xyz'], [0., 0., 0.])
        self.assertFalse(new['modalities']['wheel_imu_odometry']['valid'])

    def test_no_automatic_fused_pose_fallback(self):
        self.docs['wheel_odometry']['valid'] = False
        self.assertFalse(self.build()['base_pose']['valid'])
        self.assertEqual(self.build()['base_pose']['source'], 'wheel_odometry')

    def test_imu_raw_remains_visible_before_bias_is_ready(self):
        self.docs['zed_imu'].update(valid=False, bias_ready=False)
        r = self.build()
        self.assertTrue(r['modalities']['zed_imu']['valid'])
        self.assertFalse(r['modalities']['zed_imu']['yaw_valid'])
        self.assertFalse(r['modalities']['wheel_imu_odometry']['valid'])

    def test_distance_signal_failure_is_not_a_zero_range(self):
        self.docs['distance']['sensors']['right'].update(valid=False, status_code=2, status='signal_fail', distance_m=None)
        r = self.build()['modalities']['distance']['channels']
        self.assertFalse(r['right']['valid'])
        self.assertIsNone(r['right']['distance_m'])
        self.assertTrue(r['front']['valid'])
        self.assertFalse(r['front']['direction_verified'])

    def test_stale_range_individual_timestamp_blocks_channel(self):
        self.docs['distance']['sensors']['front']['monotonic_ns'] -= 1_000_000_000
        self.assertFalse(self.build()['modalities']['distance']['channels']['front']['valid'])

    def test_camera_pointer_is_not_claimed_to_have_verified_content(self):
        r = self.build()['image_refs']['left']
        self.assertTrue(r['valid'])
        self.assertFalse(r['content_verified'])
        self.assertEqual(r['source_stamp_ns'], STAMP)
        self.docs['zed']['online'] = False
        self.assertFalse(self.build()['image_refs']['left']['valid'])

    def test_nonfinite_values_are_invalidated_and_json_safe(self):
        for value in (float('nan'), float('inf'), -float('inf')):
            with self.subTest(value=value):
                self.docs['upper_body']['arms']['left']['1']['position_rad'] = value
                r = self.build()
                self.assertEqual(r['modalities']['upper_body']['reason'], 'nonfinite_source_data')
                self.assertNotIn('openarm_left_joint1', r['joint_positions_rad_m'])
                json.dumps(r, allow_nan=False)

    def test_oversized_integer_source_does_not_crash_numeric_conversion(self):
        self.docs['upper_body']['joints']['openarm_left_joint1']['position_rad'] = 10**400
        r = self.build()
        self.assertEqual(r['modalities']['upper_body']['reason'], 'nonfinite_source_data')
        self.assertNotIn('openarm_left_joint1', r['joint_positions_rad_m'])

    def test_missing_malformed_documents_produce_explicit_unavailable(self):
        for name in twin.SOURCES:
            self.docs[name] = None
        r = self.build()
        self.assertFalse(r['joint_positions_rad_m'])
        self.assertFalse(r['base_pose']['valid'])
        self.assertEqual(len(r['quality']['invalid_modalities']), len(twin.SOURCES))

    def test_malformed_nested_sources_do_not_crash(self):
        self.docs['wheel_odometry']['feedback'] = []
        self.docs['distance']['sensors'] = []
        self.docs['zed']['images'] = []
        self.docs['upper_body']['hands'] = []
        r = self.build()
        self.assertFalse(r['base_pose']['valid'])
        self.assertFalse(r['image_refs']['left']['valid'])

    def test_duplicate_mapping_is_rejected(self):
        self.mapping['joints'].append(self.mapping['joints'][0])
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            self.build()

    def test_thin_file_reader_retains_errors_and_replay_time(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name, doc in self.docs.items():
                (root/(name+'.json')).write_text(json.dumps(doc))
            (root/'distance.json').write_text('{invalid')
            (root/'mapping.json').write_text(json.dumps(self.mapping))
            result = twin.read_snapshot(root, root/'mapping.json', boot_id=BOOT, now_ns=NOW)
            self.assertEqual(result['captured_monotonic_ns'], NOW)
            self.assertEqual(result['file_read_errors']['distance'], 'JSONDecodeError')
            self.assertTrue(result['base_pose']['valid'])


if __name__ == '__main__':
    unittest.main()
