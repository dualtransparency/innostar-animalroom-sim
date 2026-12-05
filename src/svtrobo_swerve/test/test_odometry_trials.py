"""Offline odometry comparisons cannot promote command plans into ground truth."""
import copy
import json
import math
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import odometry_trials as trials


def sample(t, *, x=0., y=0., yaw=0., path=0., **fields):
    return dict(boot_id='boot', session_id='session', calibration_id='config-hash',
                monotonic_s=t+.01, sample_time_s=t, x_m=x, y_m=y, yaw_rad=yaw,
                path_m=path, vx_m_s=0., vy_m_s=0., wz_rad_s=0., valid=True,
                reason=None, gap_count=0, coverage_complete=True, residual_rms_m_s=.001,
                **fields)


class OdometryTrialTests(unittest.TestCase):
    def setUp(self):
        deny = patch.object(socket, 'socket', side_effect=AssertionError('No hardware or network'))
        deny.start()
        self.addCleanup(deny.stop)

    def summarize(self, samples, target=(.2, 0., 0.)):
        return trials.summarize_trial('request', 'up', target, samples)

    def test_delta_uses_initial_body_frame_and_unwrapped_yaw(self):
        result = self.summarize([sample(10., x=1., y=2., yaw=math.pi/2, path=7.),
                                 sample(10.2, x=1., y=2.2, yaw=math.pi/2+.1, path=7.23)])
        self.assertTrue(result['quality']['valid'])
        self.assertAlmostEqual(result['estimated']['dx_m'], .2)
        self.assertAlmostEqual(result['estimated']['dy_m'], 0.)
        self.assertAlmostEqual(result['estimated']['dyaw_rad'], .1)
        self.assertAlmostEqual(result['estimated']['path_m'], .23)
        self.assertAlmostEqual(result['command_error']['translation_norm_m'], 0.)
        self.assertFalse(result['estimate_is_ground_truth'])

    def test_unwrapped_yaw_is_not_folded_at_pi_boundary(self):
        result = self.summarize([sample(0., yaw=3.1), sample(.1, yaw=3.3)])
        self.assertAlmostEqual(result['estimated']['dyaw_rad'], .2)

    def test_previous_global_gap_does_not_invalidate_complete_new_trial(self):
        samples = [sample(0.), sample(.1, x=.1, path=.1)]
        for row in samples:
            row.update(gap_count=7, coverage_complete=False)
        self.assertTrue(self.summarize(samples)['quality']['valid'])

    def test_restart_or_config_change_never_subtracts_unrelated_poses(self):
        for key in trials.IDENTITY_FIELDS:
            with self.subTest(key=key):
                rows = [sample(0.), sample(.1, x=100., path=100.)]
                rows[-1][key] = 'changed'
                result = self.summarize(rows)
                self.assertFalse(result['quality']['valid'])
                self.assertIn('changed_'+key, result['quality']['reasons'])
                self.assertIsNone(result['estimated'])

    def test_gap_invalid_feedback_and_staleness_are_rejected(self):
        cases = [({'gap_count': 1}, 'gap_count_changed'),
                 ({'valid': False, 'reason': 'missing_wheel'}, 'invalid_feedback'),
                 ({'sample_time_s': .251}, 'sample_gap_exceeded'),
                 ({'monotonic_s': 1.}, 'stale_or_future_sample'),
                 ({'sample_time_s': -.01}, 'sample_time_reversed'),
                 ({'path_m': -.1}, 'negative_path_or_residual'),
                 ({'yaw_rad': float('nan')}, 'nonfinite_or_missing_sample_field')]
        for change, reason in cases:
            with self.subTest(reason=reason):
                rows = [sample(0.), sample(.1)]
                rows[-1].update(change)
                result = self.summarize(rows)
                self.assertFalse(result['quality']['valid'])
                self.assertIn(reason, result['quality']['reasons'])
                json.dumps(result, allow_nan=False)

    def test_repeated_sample_requires_unchanged_pose_and_distinct_time_coverage(self):
        original = sample(0.)
        self.assertTrue(self.summarize([original, dict(original), sample(.1)])['quality']['valid'])
        self.assertFalse(self.summarize([original, dict(original)])['quality']['valid'])
        changed = dict(original, x_m=.1)
        result = self.summarize([original, changed, sample(.1)])
        self.assertIn('changed_pose_at_same_sample_time', result['quality']['reasons'])

    def test_empty_malformed_and_missing_identity_return_invalid_without_invented_estimate(self):
        for values in ([], [None], [sample(0.)], [{}, sample(.1)]):
            result = self.summarize(values)
            self.assertFalse(result['quality']['valid'])
            self.assertIsNone(result['estimated'])
            json.dumps(result, allow_nan=False)

    def test_markers_recover_translation_and_rigid_rotation(self):
        baseline, angle, dx, dy = .8, .3, .2, -.1
        fx = dx+.5*baseline*(math.cos(angle)-1.)
        fy = dy+.5*baseline*math.sin(angle)
        rx = dx-.5*baseline*(math.cos(angle)-1.)
        ry = dy-.5*baseline*math.sin(angle)
        result = trials.ground_from_markers(fx, fy, rx, ry, baseline)
        self.assertAlmostEqual(result['dx_m'], dx)
        self.assertAlmostEqual(result['dy_m'], dy)
        self.assertAlmostEqual(result['dyaw_rad'], angle)
        self.assertAlmostEqual(result['rigid_length_error_m'], 0.)

    def test_markers_report_nonrigid_error_and_reject_degenerate_geometry(self):
        self.assertAlmostEqual(trials.ground_from_markers(.1, 0., 0., 0., 1.)['rigid_length_error_m'], .1)
        for args in ((0., 0., 0., 0., 0.), (-1., 0., 0., 0., 1.),
                     (float('nan'), 0., 0., 0., 1.)):
            with self.assertRaises(ValueError):
                trials.ground_from_markers(*args)

    def dataset(self):
        rows, ground = [], []
        for i, (x, y, direction) in enumerate(((.2, 0., 'up'), (-.2, 0., 'down'),
                                              (0., .2, 'left'), (0., -.2, 'right'), (.3, 0., 'up'))):
            row = trials.summarize_trial(str(i), direction, [x, y, 0.],
                                         [sample(0.), sample(.1, x=x, y=y, path=math.hypot(x, y))])
            rows.append(row)
            ground.append(trials.ground_measurement(row, 1.2*x, 1.2*y,
                                                    measurement_source='tape and floor marks'))
        return rows, ground

    def test_scale_fits_only_training_external_ground_and_reports_disjoint_validation(self):
        rows, ground = self.dataset()
        result = trials.fit_ground_calibration(rows, ground, ['3', '4'])
        self.assertAlmostEqual(result['translation_scale'], 1.2)
        self.assertEqual(result['scale_multiplier'], result['translation_scale'])
        self.assertEqual(result['training']['residuals'][0]['raw_estimate_m'], [.2, 0.])
        self.assertEqual(result['training']['residuals'][0]['ground_m'], [.24, 0.])
        self.assertEqual(result['holdout']['residuals'][0]['raw_estimate_m'], [0., -.2])
        self.assertEqual(result['holdout']['residuals'][0]['ground_m'], [0., -.24])
        self.assertAlmostEqual(result['holdout']['corrected_rmse_m'], 0.)
        self.assertGreater(result['holdout']['raw_rmse_m'], .04)
        self.assertTrue(result['holdout_improved'])
        self.assertEqual(result['training']['count'], 3)
        self.assertEqual(result['holdout']['count'], 2)
        self.assertFalse(result['configuration_written'])
        self.assertFalse(result['plan_used_for_fit'])
        for row in rows:
            row['plan_target'] = [999., -999., 12.]
            row['command_error'] = {'dx_m': 12345.}
        self.assertAlmostEqual(trials.fit_ground_calibration(rows, ground, ['3', '4'])['translation_scale'], 1.2)

    def test_holdout_cannot_leak_into_fit_and_worse_validation_is_visible(self):
        rows, ground = self.dataset()
        for row in ground[3:]:
            row['dx_m'] /= 1.2
            row['dy_m'] /= 1.2
        result = trials.fit_ground_calibration(rows, ground, ['3', '4'])
        self.assertAlmostEqual(result['translation_scale'], 1.2)
        self.assertFalse(result['holdout_improved'])
        self.assertEqual(result['holdout']['raw_rmse_m'], 0.)
        self.assertGreater(result['holdout']['corrected_rmse_m'], .04)

    def test_fit_rejects_insufficient_duplicate_invalid_or_mismatched_data(self):
        base_rows, base_ground = self.dataset()
        changes = [lambda r, g: r[0]['quality'].update(valid=False),
                   lambda r, g: g[0].update(session_id='other'),
                   lambda r, g: g[0].update(kind='command_plan'),
                   lambda r, g: g[0].update(frame='world'),
                   lambda r, g: g.append(copy.deepcopy(g[0])),
                   lambda r, g: r.append(copy.deepcopy(r[0])),
                   lambda r, g: (r[0].update(calibration_id='new'), g[0].update(calibration_id='new'))]
        for change in changes:
            rows, ground = copy.deepcopy(base_rows), copy.deepcopy(base_ground)
            change(rows, ground)
            with self.assertRaises(ValueError):
                trials.fit_ground_calibration(rows, ground, ['3', '4'])
        for holdout in ([], ['4'], ['2', '3', '4'], ['3', 'unknown'], ['3', '3']):
            with self.assertRaises(ValueError):
                trials.fit_ground_calibration(base_rows, base_ground, holdout)

    def test_measurements_file_append_requires_explicit_replacement(self):
        _, ground = self.dataset()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'measurements.json'
            trials.append_measurement(path, ground[0])
            trials.append_measurement(path, ground[1])
            with self.assertRaises(ValueError):
                trials.append_measurement(path, ground[0])
            corrected = dict(ground[0], dx_m=.25)
            document = trials.append_measurement(path, corrected, replace=True)
            self.assertEqual(len(document['measurements']), 2)
            self.assertEqual(json.loads(path.read_text())['measurements'][-1]['dx_m'], .25)

    def test_measure_cli_only_writes_separate_ground_document(self):
        rows, _ = self.dataset()
        with tempfile.TemporaryDirectory() as directory:
            trial = Path(directory)/'trial.json'
            target = Path(directory)/'measurements.json'
            original = json.dumps(rows[0])
            trial.write_text(original)
            with patch('builtins.print'):
                self.assertEqual(trials.main(['measure', str(trial), '--dx-m', '.24', '--dy-m', '0',
                                             '--source', 'floor tape', '--measurements', str(target)]), 0)
            self.assertEqual(trial.read_text(), original)
            record = json.loads(target.read_text())['measurements'][0]
            self.assertEqual(record['request_id'], rows[0]['request_id'])
            self.assertEqual(record['dx_m'], .24)


if __name__ == '__main__':
    unittest.main()
