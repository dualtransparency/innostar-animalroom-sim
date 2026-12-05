"""Read-only pose ownership, missing feedback, and local-preview isolation."""
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import digital_twin_viewer as viewer


def sample(*, values=None, boot='boot-a', base_valid=True, identity='session-a'):
    values = {'joint-a': .2} if values is None else values
    return {'schema_version': 1, 'kind': 'digital_twin_snapshot', 'boot_id': boot,
            'joint_positions_rad_m': values,
            'joint_quality': {k: {'calibrated': False, 'candidate': True} for k in values},
            'base_pose': {'valid': base_valid, 'xyz': [1., 2., 0.],
                          'quaternion_wxyz': [2., 0., 0., 0.], 'identity': identity}}


class PoseBufferTests(unittest.TestCase):
    def test_missing_feedback_holds_pose_but_is_explicitly_unavailable(self):
        buffer = viewer.PoseBuffer(['joint-a', 'joint-b'])
        first = buffer.update(sample())
        self.assertEqual(first['never_observed_joints'], ['joint-b'])
        buffer.update(sample(values={}, base_valid=False))
        self.assertEqual(buffer.frame()['joints'], {'joint-a': .2})
        self.assertEqual(buffer.frame()['base_pose']['xyz'], [1., 2., 0.])
        last = buffer.update(sample(values={}, base_valid=False))
        self.assertEqual(last['held_joints'], ['joint-a', 'joint-b'])
        self.assertEqual(last['base_display'], 'held_previous_local_estimate')

    def test_new_boot_cannot_keep_old_joint_or_base_observations(self):
        buffer = viewer.PoseBuffer(['joint-a'])
        buffer.update(sample())
        report = buffer.update(sample(values={}, boot='boot-b', base_valid=False))
        self.assertEqual(buffer.frame(), {'joints': {}, 'base_pose': None})
        self.assertEqual(report['never_observed_joints'], ['joint-a'])
        self.assertEqual(report['base_display'], 'unobserved_CAD_origin')

    def test_candidates_can_be_hidden_without_faking_measured_zero(self):
        buffer = viewer.PoseBuffer(['joint-a'], candidates=False)
        report = buffer.update(sample())
        self.assertEqual(buffer.positions, {})
        self.assertEqual(report['rejected_joints']['joint-a'], 'uncalibrated_candidate_hidden')
        valid = sample();valid['joint_quality']['joint-a']['calibrated'] = True
        buffer.update(valid)
        self.assertEqual(buffer.positions, {'joint-a': .2})

    def test_unknown_and_nonfinite_joints_do_not_enter_model(self):
        buffer = viewer.PoseBuffer(['joint-a', 'joint-b'])
        report = buffer.update(sample(values={'joint-a': math.nan, 'joint-b': True, 'unknown': .5}))
        self.assertEqual(buffer.positions, {})
        self.assertEqual(set(report['rejected_joints']), {'joint-a', 'joint-b', 'unknown'})

    def test_invalid_base_does_not_partially_update_live_pose(self):
        buffer = viewer.PoseBuffer(['joint-a'])
        buffer.update(sample())
        before = buffer.frame()
        invalid = sample(values={'joint-a': .8});invalid['base_pose']['quaternion_wxyz'] = [0, 0, 0, 0]
        with self.assertRaises(ValueError):buffer.update(invalid)
        self.assertEqual(buffer.frame(), before)

    def test_local_source_switch_is_explicit_and_no_interpolation_is_invented(self):
        buffer = viewer.PoseBuffer(['joint-a'])
        buffer.update(sample())
        report = buffer.update(sample(identity='new-session'))
        self.assertEqual(report['base_source_changes'], 1)
        self.assertEqual(buffer.base['quaternion_wxyz'], [1., 0., 0., 0.])

    def test_changed_mapping_does_not_mix_old_held_coordinates(self):
        buffer = viewer.PoseBuffer(['joint-a', 'joint-b'])
        first = sample();first['mapping_sha256'] = 'mapping-a'
        buffer.update(first)
        changed = sample(values={'joint-b': .4}, base_valid=False);changed['mapping_sha256'] = 'mapping-b'
        report = buffer.update(changed)
        self.assertEqual(buffer.positions, {'joint-b': .4})
        self.assertIsNone(buffer.base)
        self.assertEqual(report['mapping_changes'], 1)


class PreviewTests(unittest.TestCase):
    def test_preview_cannot_mutate_live_or_reference_pose(self):
        reference = {'joints': {'openarm_left_joint4': .2, 'openarm_right_joint4': -.3},
                     'base_pose': {'xyz': [1.,2.,0.], 'quaternion_wxyz': [1.,0.,0.,0.]}}
        before = copy.deepcopy(reference)
        for name in viewer.PREVIEWS:
            midpoint = viewer.preview_frame(reference, name, 3.)
            self.assertNotEqual(midpoint, reference)
            self.assertEqual(viewer.preview_frame(reference, name, 0.), reference)
            self.assertEqual(viewer.preview_frame(reference, name, 6.), reference)
            self.assertEqual(reference, before)

    def test_translation_is_relative_to_current_heading_and_bounded(self):
        reference = {'joints': {}, 'base_pose': {'xyz': [1.,2.,0.],
                      'quaternion_wxyz': [math.sqrt(.5),0.,0.,math.sqrt(.5)]}}
        forward = viewer.preview_frame(reference, viewer.PREVIEWS[1], 3.)['base_pose']['xyz']
        left = viewer.preview_frame(reference, viewer.PREVIEWS[2], 3.)['base_pose']['xyz']
        self.assertAlmostEqual(forward[0], 1.);self.assertAlmostEqual(forward[1], 2.2)
        self.assertAlmostEqual(left[0], .8);self.assertAlmostEqual(left[1], 2.)
        for t in range(7):
            xyz = viewer.preview_frame(reference, viewer.PREVIEWS[1], t)['base_pose']['xyz']
            self.assertLessEqual(math.dist(xyz, reference['base_pose']['xyz']), .2000000001)

    def test_preview_bootstrap_is_only_a_model_origin_not_a_measured_pose(self):
        reference = {'joints': {}, 'base_pose': None}
        preview = viewer.preview_frame(reference, viewer.PREVIEWS[3], 3.)
        self.assertIsNone(reference['base_pose'])
        self.assertAlmostEqual(preview['base_pose']['quaternion_wxyz'][3], math.sin(math.radians(7.5)))
        with self.assertRaises(ValueError):viewer.preview_frame(reference, 'hardware_execute', 0.)


class ImageTests(unittest.TestCase):
    def test_rotating_image_must_match_the_metadata_hash(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory);path = root/'zed_left_0.jpg';path.write_bytes(b'fake-jpeg')
            metadata = {'path': str(path), 'sha256': hashlib.sha256(b'fake-jpeg').hexdigest()}
            self.assertEqual(viewer.read_image_bytes(metadata, root), b'fake-jpeg')
            path.write_bytes(b'new-frame')
            with self.assertRaises(ValueError):viewer.read_image_bytes(metadata, root)

    def test_image_path_cannot_escape_the_telemetry_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaises(ValueError):viewer.read_image_bytes({'path': '/etc/passwd'}, root)


class ModalityDisplayTests(unittest.TestCase):
    def test_valid_lift_stream_does_not_claim_calibrated_height(self):
        row = viewer.modality_rows('lift', {'valid': True, 'reason': 'ok', 'age_s': .1,
                    'raw_motor_turns': 53.03, 'height_calibrated': False, 'height_m': None})[0]
        self.assertEqual(row[1], '原始转数')
        self.assertIn('53.03 圈', row[3])
        self.assertIn('高度未标定', row[3])
        self.assertIn('ROS 接收', row[3])

    def test_distance_stream_displays_partial_failure_and_unconfirmed_directions(self):
        source = {'valid': True, 'reason': 'ok', 'age_s': .01,
                  'data': {'direction_mapping_verified': False}, 'channels': {}}
        for i, name in enumerate(('front', 'right', 'rear', 'left')):
            ok = i % 2 == 0
            source['channels'][name] = dict(valid=ok, address=0x51+i, source_stamp_ns=1_000_000_000,
                                            distance_m=1.2 if ok else None,
                                            reason='ok' if ok else 'signal_fail', direction_verified=False)
        before = copy.deepcopy(source)
        rows = viewer.modality_rows('distance', source, 1_100_000_000)
        self.assertEqual(len(rows), 5)
        self.assertEqual(rows[0][1], '2/4 有效')
        self.assertIn('方向未确认', rows[0][3])
        self.assertEqual([row[1] for row in rows[1:]], ['有效', '无效', '有效', '无效'])
        self.assertEqual(rows[2][3], 'signal_fail')
        self.assertEqual(rows[1][2], '.100'.rjust(5, '0'))
        self.assertEqual(source, before)

    def test_stale_parent_stream_cannot_keep_child_valid_indicators(self):
        source = {'valid': False, 'reason': 'source_stale', 'channels': {
            key: dict(valid=True, distance_m=.8) for key in ('front', 'right', 'rear', 'left')}}
        rows = viewer.modality_rows('distance', source)
        self.assertEqual(rows[0][1], '0/4 有效')
        self.assertTrue(all(row[1] == '无效' for row in rows[1:]))
        self.assertTrue(all('source_stale' in row[3] for row in rows))


class PlanPlaybackTests(unittest.TestCase):
    def test_external_plan_freezes_snapshot_and_never_grants_execution(self):
        plan = {'schema_version': 1, 'intent_zh': '双臂示意', 'steps': [
            dict(duration_s=6, dx_m=.2, dy_m=0, yaw_deg=0, arm_cue='both',
                 elbow_delta_deg=15, hand_cue='none', finger_raw_delta=0)]}
        mapping = {'joints': []}
        origin = sample(values={'openarm_left_joint4': .1, 'openarm_right_joint4': -.1})
        origin['mapping_sha256'] = hashlib.sha256(json.dumps(mapping, sort_keys=True, allow_nan=False).encode()).hexdigest()
        with tempfile.TemporaryDirectory() as directory:
            path, config = Path(directory)/'plan.json', Path(directory)/'mapping.json'
            path.write_text(json.dumps({'kind': 'twin_motion_plan_report', 'plan': plan, 'validated': True}))
            config.write_text(json.dumps(mapping))
            playback = viewer.PlanPlayback(path, origin, config)
            origin['joint_positions_rad_m']['openarm_left_joint4'] = 1.2
            frame = playback.frame(3.)
            self.assertAlmostEqual(frame['joints']['openarm_left_joint4'], .1+math.radians(15))
            self.assertAlmostEqual(frame['base_pose']['xyz'][0], 1.1)
            self.assertFalse(playback.metadata['hardware_execution_eligible'])
            self.assertTrue(playback.metadata['reinterpreted_against_local_snapshot'])
            self.assertAlmostEqual(playback.frame(6.)['joints']['openarm_left_joint4'], .1)
            # A previous validation flag cannot bypass current coupled limits.
            plan['steps'][0]['dx_m'] = 2.
            path.write_text(json.dumps({'kind': 'twin_motion_plan_report', 'plan': plan, 'validated': True}))
            with self.assertRaises(ValueError):viewer.PlanPlayback(path, origin, config)

    def test_plan_refuses_mapping_that_changed_after_snapshot(self):
        plan = {'schema_version': 1, 'intent_zh': '静止', 'steps': [
            dict(duration_s=3, dx_m=0, dy_m=0, yaw_deg=0, arm_cue='none',
                 elbow_delta_deg=0, hand_cue='none', finger_raw_delta=0)]}
        with tempfile.TemporaryDirectory() as directory:
            path, config = Path(directory)/'plan.json', Path(directory)/'mapping.json'
            path.write_text(json.dumps(plan));config.write_text(json.dumps({'joints': []}))
            origin = sample();origin['mapping_sha256'] = 'old-mapping'
            with self.assertRaisesRegex(ValueError, 'Mapping changed'):
                viewer.PlanPlayback(path, origin, config)


if __name__ == '__main__':
    unittest.main()
