"""Calibration application tests use temporary files and deny robot/network I/O."""
import copy
import hashlib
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
import apply_odometry_calibration as apply_tool
import odometry_trials as trials
import wheel_odometry


class ApplyCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.folder = Path(self.directory.name)
        self.config = self.folder/'wheel_odometry.json'
        self.params = self.folder/'params.yaml'
        self.candidate = self.folder/'candidate.json'
        self.input, self.output = self.folder/'input.json', self.folder/'output.json'
        config = dict(schema_version=1, wheel_xy_m=[[.175, .175], [.175, -.175], [-.175, .175], [-.175, -.175]],
                      translation_scale=1.1, distance_calibrated=False, calibration_evidence=None,
                      frame_id='odom', child_frame_id='base_link', publish_tf=False,
                      yaw_scale=1., geometry_ground_verified=False, freshness_s=.25, arbitrary_note='preserve')
        self.config.write_text(json.dumps(config, indent=2)+'\n')
        self.params.write_text('''/**:
  ros__parameters:
    robot:
      chassis_radius: 0.0875
      wheel_perimeter: 0.647
      fl_motor_start_angle: 6.0768
      fr_motor_start_angle: 8.1967
      rl_motor_start_angle: 3.7062
      rr_motor_start_angle: 12.0477
    wheel:
      fl_direction: 1
      fr_direction: -1
      rl_direction: -1
      rr_direction: -1
''')
        for target, value in ((apply_tool.ipc, {'INPUT': self.input, 'OUTPUT': self.output}),):
            for name, replacement in value.items():
                guard = patch.object(target, name, replacement)
                guard.start()
                self.addCleanup(guard.stop)
        for target, name in ((socket, 'socket'), (subprocess, 'Popen')):
            guard = patch.object(target, name, side_effect=AssertionError('No hardware/network/service actions'))
            guard.start()
            self.addCleanup(guard.stop)
        self.write_candidate(self.make_candidate())

    def make_candidate(self, scale=1.2, directions=('up', 'down', 'left', 'right', 'up'), holdout_error=0.):
        current = wheel_odometry.load_config(self.config, self.params)
        rows, measurements = [], []
        coordinates = {'up': (.2, 0.), 'down': (-.2, 0.), 'left': (0., .2), 'right': (0., -.2)}
        for i, direction in enumerate(directions):
            x, y = coordinates[direction]
            row = dict(request_id=str(i), direction=direction, boot_id='fixture', session_id='session',
                       calibration_id=current['calibration_id'], frame=trials.FRAME, quality={'valid': True},
                       estimated={'dx_m': x, 'dy_m': y})
            rows.append(row)
            measurements.append(trials.ground_measurement(row, scale*x+(holdout_error if i == 3 else 0.), scale*y,
                                                          measurement_source='external floor marks'))
        return trials.fit_ground_calibration(rows, measurements, ['3', '4'])

    def write_candidate(self, candidate):
        self.candidate.write_text(json.dumps(candidate, indent=2)+'\n')

    def call(self, **kwargs):
        return apply_tool.apply_candidate(self.candidate, self.config, self.params, **kwargs)

    def macro(self, *, active=False, phase='finished', stop=True, boot=None):
        boot = apply_tool.ipc.BOOT if boot is None else boot
        self.input.write_text(json.dumps(dict(boot_id=boot, active=active, monotonic_s=1.)))
        self.output.write_text(json.dumps(dict(boot_id=boot, phase=phase, stop_confirmed=stop, monotonic_s=1.)))

    def test_default_cli_previews_without_writing_even_when_macro_active(self):
        self.macro(active=True, phase='running', stop=False)
        before = {p: p.read_bytes() for p in self.folder.iterdir()}
        with patch('builtins.print') as output:
            result = apply_tool.main([str(self.candidate), '--config', str(self.config), '--params', str(self.params)])
        self.assertEqual(result, 0)
        report = json.loads(output.call_args.args[0])
        self.assertEqual(report['status'], 'preview')
        self.assertFalse(report['configuration_written'])
        self.assertAlmostEqual(report['effective_translation_scale'], 1.32)
        self.assertEqual({p: p.read_bytes() for p in self.folder.iterdir()}, before)

    def test_apply_changes_only_scale_claim_evidence_and_keeps_exact_backup(self):
        original, params, candidate_bytes = self.config.read_bytes(), self.params.read_bytes(), self.candidate.read_bytes()
        before = json.loads(original)
        self.macro()
        result = self.call(apply=True)
        after = json.loads(self.config.read_text())
        self.assertEqual({key for key in after if after[key] != before.get(key)},
                         {'translation_scale', 'distance_calibrated', 'calibration_evidence'})
        self.assertAlmostEqual(after['translation_scale'], 1.32)
        self.assertTrue(after['distance_calibrated'])
        self.assertEqual(Path(result['backup_path']).read_bytes(), original)
        self.assertEqual(self.params.read_bytes(), params)
        self.assertEqual(self.candidate.read_bytes(), candidate_bytes)
        evidence = after['calibration_evidence']
        self.assertEqual(evidence['candidate_path'], str(self.candidate.resolve()))
        self.assertEqual(evidence['candidate_sha256'], hashlib.sha256(candidate_bytes).hexdigest())
        self.assertEqual(evidence['metrics']['holdout']['count'], 2)
        self.assertEqual(evidence['metrics_reference']['training'], str(self.candidate)+'#/training')
        self.assertFalse(result['yaw_calibrated'])
        self.assertFalse(result['restart_performed'])
        self.assertTrue(result['new_session_required'])
        self.assertEqual(wheel_odometry.load_config(self.config, self.params)['calibration_id'], result['calibration_id'])
        with self.assertRaisesRegex(ValueError, 'source_calibration_id'):
            self.call(apply=True)

    def test_explicit_multiplier_alias_supported_but_conflicting_alias_rejected(self):
        candidate = self.make_candidate()
        candidate['scale_multiplier'] = candidate.pop('translation_scale')
        self.write_candidate(candidate)
        self.assertAlmostEqual(self.call()['effective_translation_scale'], 1.32)
        candidate['translation_scale'] = 1.3
        self.write_candidate(candidate)
        with self.assertRaisesRegex(ValueError, 'aliases'):
            self.call()

    def test_invalid_provenance_nonfinite_and_metrics_tampering_are_rejected(self):
        baseline = self.make_candidate()
        mutations = [
            lambda c: c.update(model='per_wheel_scale'), lambda c: c.update(status='approved'),
            lambda c: c.update(plan_used_for_fit=True), lambda c: c.pop('plan_used_for_fit'),
            lambda c: c.update(configuration_written=True), lambda c: c.update(yaw_calibration='fitted'),
            lambda c: c.update(source_calibration_id='stale'), lambda c: c.update(holdout_improved=False),
            lambda c: c.update(translation_scale=True), lambda c: c.update(translation_scale=-1),
            lambda c: c.update(translation_scale=2), lambda c: c.update(raw=[float('nan')]),
            lambda c: c['training'].update(count=True), lambda c: c['training'].update(count=2),
            lambda c: c['holdout'].update(corrected_rmse_m=.001),
            lambda c: c['holdout'].update(raw_rmse_m=float('inf')),
            lambda c: c['holdout'].update(max_corrected_error_m=.001),
            lambda c: c['training']['residuals'][0].update(raw_error_m=-1e-12),
            lambda c: c['training']['residuals'][0].update(raw_residual_m=[0]),
            lambda c: c['training']['residuals'][0].pop('raw_estimate_m'),
            lambda c: c['training']['residuals'][0].update(raw_estimate_m=[.1, .2]),
            lambda c: c['training']['residuals'][0].update(ground_m=[float('nan'), 0]),
            lambda c: c['training']['residuals'][0].update(corrected_error_m=.001),
            lambda c: c['training']['residuals'][0].update(raw=[1., 0.], ground=[1., 0.]),
            lambda c: c['training']['residuals'][1].update(request_id='0'),
            lambda c: c['holdout']['residuals'][0].update(request_id='0'),
        ]
        original = self.config.read_bytes()
        for change in mutations:
            candidate = copy.deepcopy(baseline)
            change(candidate)
            self.write_candidate(candidate)
            with self.subTest(candidate=candidate), self.assertRaises(ValueError):
                self.call(apply=True)
            self.assertEqual(self.config.read_bytes(), original)

    def test_training_both_axes_and_combined_four_directions_required(self):
        for directions in (('up', 'up', 'up', 'down', 'left'),
                           ('up', 'down', 'up', 'left', 'right'),
                           ('up', 'left', 'up', 'left', 'right')):
            self.write_candidate(self.make_candidate(directions=directions))
            with self.subTest(directions=directions), self.assertRaises(ValueError):
                self.call()

    def test_every_holdout_error_checked_and_override_is_bounded(self):
        self.write_candidate(self.make_candidate(holdout_error=.021))
        with self.assertRaisesRegex(ValueError, 'individual holdout'):
            self.call()
        self.assertEqual(self.call(max_holdout_error_m=.025)['max_holdout_error_m'], .025)
        for threshold in (0, .0009, .051, float('nan'), True):
            with self.subTest(threshold=threshold), self.assertRaises(ValueError):
                self.call(max_holdout_error_m=threshold)

    def test_active_or_unconfirmed_macro_refuses_apply_including_stale_records(self):
        original = self.config.read_bytes()
        for state in (dict(active=True), dict(phase='running'), dict(phase='preparing'),
                      dict(phase='finished', stop=False), dict(active=None)):
            self.macro(**state)
            with self.subTest(state=state), self.assertRaises(ValueError):
                self.call(apply=True)
            self.assertEqual(self.config.read_bytes(), original)
        self.macro(active=True, phase='running', stop=False, boot='previous-boot')
        self.assertTrue(self.call(apply=True)['configuration_written'])

    def test_macro_starting_during_review_prevents_atomic_commit(self):
        self.macro()
        original = self.config.read_bytes()
        real_guard = apply_tool.require_no_active_macro
        calls = []
        def guard(*args, **kwargs):
            calls.append(1)
            if len(calls) == 2:
                self.macro(active=True, phase='running', stop=False)
            return real_guard(*args, **kwargs)
        with patch.object(apply_tool, 'require_no_active_macro', side_effect=guard), self.assertRaises(ValueError):
            self.call(apply=True)
        self.assertEqual(len(calls), 2)
        self.assertEqual(self.config.read_bytes(), original)
        self.assertEqual(list(self.folder.glob('.wheel_odometry.json.apply.*.json')), [])

    def test_concurrent_evidence_or_configuration_change_is_not_overwritten(self):
        for changed_path in (self.config, self.params, self.candidate):
            original = {p: p.read_bytes() for p in (self.config, self.params, self.candidate)}
            real_guard = apply_tool.require_no_active_macro
            def guard(*args, **kwargs):
                real_guard(*args, **kwargs)
                changed_path.write_bytes(original[changed_path]+b'\n')
            with self.subTest(path=changed_path), patch.object(apply_tool, 'require_no_active_macro', side_effect=guard), \
                 self.assertRaisesRegex(ValueError, 'changed during review'):
                self.call(apply=True)
            self.assertEqual(changed_path.read_bytes(), original[changed_path]+b'\n')
            for path, data in original.items():
                path.write_bytes(data)

    def test_atomic_rename_failure_leaves_original_and_removes_temporary_file(self):
        original = self.config.read_bytes()
        with patch.object(apply_tool.os, 'replace', side_effect=OSError('rename failed')), self.assertRaises(OSError):
            self.call(apply=True)
        self.assertEqual(self.config.read_bytes(), original)
        self.assertEqual(list(self.folder.glob('.wheel_odometry.json.apply.*.json')), [])
        backups = list(self.folder.glob('wheel_odometry.json.backup.*'))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), original)

    def test_post_commit_directory_sync_error_reports_actual_written_state(self):
        fsync = apply_tool.os.fsync
        calls = []
        def sync(fd):
            calls.append(fd)
            if len(calls) == 3:
                raise OSError('directory durability sync unavailable')
            return fsync(fd)
        with patch.object(apply_tool.os, 'fsync', side_effect=sync):
            result = self.call(apply=True)
        self.assertTrue(result['configuration_written'])
        self.assertIn('durability_warning', result)
        self.assertTrue(json.loads(self.config.read_text())['distance_calibrated'])

    def test_duplicate_json_keys_and_non_json_write_targets_rejected(self):
        self.candidate.write_text('{"status":"candidate_only", "status":"candidate_only"}')
        with self.assertRaisesRegex(ValueError, 'Duplicate JSON key'):
            self.call()
        with self.assertRaisesRegex(ValueError, 'distinct'):
            apply_tool.apply_candidate(self.candidate, self.params, self.params, apply=True)


if __name__ == '__main__':
    unittest.main()
