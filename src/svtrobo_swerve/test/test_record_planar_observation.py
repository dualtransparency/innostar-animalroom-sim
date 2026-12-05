"""Tests of passive summaries, with no robot/device/ROS interfaces."""
import copy
from contextlib import ExitStack, redirect_stdout
import io
import json
import math
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import record_planar_observation as observation
from record_planar_observation import summarize


def sample(t, x=0., y=0., yaw=0., path=0.):
    d = dict(boot_id='boot', session_id='session', calibration_id='cal',
             sample_time_s=t, monotonic_s=t+.001, valid=True,
             gap_count=0, coverage_complete=True, bias_ready=True,
             x_m=x, y_m=y, yaw_rad=yaw, path_m=path, vx_m_s=0., vy_m_s=0., wz_rad_s=0.)
    return dict(host_monotonic_s=t+.01, sources={s:copy.deepcopy(d) for s in ('wheel', 'imu', 'fused')})


class PassiveSummaryTests(unittest.TestCase):
    def test_displacement_is_in_initial_body_frame(self):
        rows = [sample(1+i*.1, x=2., y=3.+i*.1, yaw=math.pi/2, path=10+i*.1) for i in range(4)]
        r = summarize(rows, boot_id='boot', expected=dict(dx_m=.3, dy_m=0., yaw_rad=0., path_m=.3))
        w = r['sources']['wheel']
        self.assertTrue(w['valid'])
        self.assertAlmostEqual(w['estimate']['dx_m'], .3)
        self.assertAlmostEqual(w['estimate']['dy_m'], 0.)
        self.assertLess(w['error_against_plan_not_ground_truth']['endpoint_error_m'], 1e-12)

    def test_rotation_separates_yaw_and_center_travel(self):
        rows = [sample(1+i*.1, yaw=math.radians(i*10)) for i in range(4)]
        r = summarize(rows, boot_id='boot')
        self.assertAlmostEqual(r['sources']['wheel']['estimate']['yaw_deg'], 30.)
        self.assertEqual(r['sources']['wheel']['estimate']['path_m'], 0.)
        self.assertNotIn('dx_m', r['sources']['imu']['estimate'])

    def test_no_endpoint_estimate_across_invalid_gap(self):
        rows = [sample(1+i*.1, path=i*.1) for i in range(4)]
        rows[1]['sources']['wheel']['valid'] = False
        r = summarize(rows, boot_id='boot')['sources']['wheel']
        self.assertFalse(r['valid'])
        self.assertIsNone(r['estimate'])

    def test_identity_and_boot_changes_reject(self):
        for field in ('boot_id', 'session_id', 'calibration_id'):
            rows = [sample(1+i*.1) for i in range(4)]
            rows[2]['sources']['wheel'][field] = 'changed'
            self.assertFalse(summarize(rows, boot_id='boot')['sources']['wheel']['valid'])

    def test_historical_gap_does_not_invalidate_complete_new_interval(self):
        rows = [sample(1+i*.1) for i in range(4)]
        for r in rows:
            r['sources']['wheel'].update(gap_count=3, coverage_complete=False)
        self.assertTrue(summarize(rows, boot_id='boot')['sources']['wheel']['valid'])
        rows[-1]['sources']['wheel']['gap_count'] = 4
        self.assertFalse(summarize(rows, boot_id='boot')['sources']['wheel']['valid'])

    def test_stale_samples_and_recorder_gaps_reject(self):
        rows = [sample(1.), sample(2.)]
        self.assertFalse(summarize(rows, boot_id='boot')['sources']['wheel']['valid'])
        rows = [sample(1.), sample(1.1)]
        rows[1]['sources']['wheel']['sample_time_s'] = .5
        self.assertFalse(summarize(rows, boot_id='boot')['sources']['wheel']['valid'])

    def test_counter_reset_and_same_timestamp_mutation_reject(self):
        rows = [sample(1., path=3.), sample(1.1, path=1.)]
        self.assertFalse(summarize(rows, boot_id='boot')['sources']['wheel']['valid'])
        rows = [sample(1.), sample(1., x=1.)]
        rows[1]['host_monotonic_s'] = 1.1
        self.assertFalse(summarize(rows, boot_id='boot')['sources']['wheel']['valid'])

    def test_yaw_preserves_turn_count_not_wrapped(self):
        rows = [sample(1+i*.1, yaw=i*math.pi) for i in range(4)]
        self.assertAlmostEqual(summarize(rows, boot_id='boot')['sources']['imu']['estimate']['yaw_deg'], 540.)

    def test_fresh_republication_does_not_add_a_sample_or_extend_its_end_time(self):
        rows = [sample(1.), sample(1.1, x=.1, path=.1)]
        repeated = copy.deepcopy(rows[-1])
        repeated['host_monotonic_s'] = 1.21
        repeated['sources']['wheel']['monotonic_s'] = 1.2
        rows.append(repeated)
        result = summarize(rows, boot_id='boot')['sources']['wheel']
        self.assertTrue(result['valid'])
        self.assertEqual(result['distinct_samples'], 2)
        self.assertEqual(result['sample_start_s'], 1.)
        self.assertEqual(result['sample_end_s'], 1.1)
        self.assertAlmostEqual(result['estimate']['path_m'], .1)

    def test_stationary_new_samples_retain_the_full_observed_interval(self):
        rows = [sample(1+i*.1) for i in range(8)]
        result = summarize(rows, boot_id='boot')['sources']['wheel']
        self.assertTrue(result['valid'])
        self.assertEqual(result['distinct_samples'], 8)
        self.assertAlmostEqual(result['sample_duration_s'], .7)
        self.assertEqual(result['estimate']['path_m'], 0.)

    def test_switching_back_to_initial_source_does_not_hide_an_identity_change(self):
        rows = [sample(1+i*.1) for i in range(5)]
        rows[2]['sources']['fused']['session_id'] = 'other-session'
        result = summarize(rows, boot_id='boot')['sources']['fused']
        self.assertFalse(result['valid'])
        self.assertIsNone(result['estimate'])
        self.assertIn('source_identity_changed', result['reasons'])

    def test_negative_counters_are_invalid(self):
        for field, expected_reason in [('gap_count', 'invalid_gap_count'),
                                       ('path_m', 'negative_path_counter')]:
            with self.subTest(field=field):
                rows = [sample(1.), sample(1.1)]
                rows[1]['sources']['wheel'][field] = -1
                result = summarize(rows, boot_id='boot')['sources']['wheel']
                self.assertFalse(result['valid'])
                self.assertIn(expected_reason, result['reasons'])

    def test_return_to_start_keeps_travel_separate_from_endpoint_displacement(self):
        rows = [sample(1., x=0., path=2.), sample(1.1, x=.1, path=2.1),
                sample(1.2, x=0., path=2.2)]
        result = summarize(rows, boot_id='boot')['sources']['wheel']
        self.assertTrue(result['valid'])
        self.assertAlmostEqual(result['estimate']['path_m'], .2)
        self.assertEqual(result['estimate']['net_displacement_m'], 0.)

    def test_partial_capture_keeps_interval_estimate_but_does_not_compare_to_whole_plan(self):
        report = summarize([sample(1.), sample(1.1, x=.1, path=.1)], boot_id='boot',
                           expected=dict(dx_m=.3, dy_m=0., yaw_rad=0., path_m=.3),
                           complete_window=False)
        self.assertFalse(report['complete_window'])
        self.assertFalse(report['action_completion_verified'])
        result = report['sources']['wheel']
        self.assertTrue(result['valid'])
        self.assertAlmostEqual(result['estimate']['dx_m'], .1)
        self.assertNotIn('error_against_plan_not_ground_truth', result)
        self.assertEqual(result['expected_comparison_unavailable_reason'], 'recording_window_incomplete')

    def test_imu_bias_baselines_use_the_same_valid_interval_and_are_optional(self):
        rows = [sample(1., yaw=.2), sample(1.1, yaw=.25)]
        for row, startup, raw in zip(rows, (.3, .4), (.5, .7)):
            row['sources']['imu'].update(yaw_startup_bias_rad=startup, yaw_raw_rad=raw)
        report = summarize(rows, boot_id='boot')['sources']['imu']
        self.assertTrue(report['valid'])
        self.assertAlmostEqual(report['estimate']['effective_delta_deg'], math.degrees(.05))
        self.assertAlmostEqual(report['estimate']['startup_bias_only_delta_deg'], math.degrees(.1))
        self.assertAlmostEqual(report['estimate']['raw_delta_deg'], math.degrees(.2))
        rows[0]['sources']['imu']['yaw_raw_rad'] = None
        rows[0]['sources']['imu'].pop('yaw_startup_bias_rad')
        report = summarize(rows, boot_id='boot')['sources']['imu']
        self.assertTrue(report['valid'])
        self.assertIsNone(report['estimate']['startup_bias_only_delta_deg'])
        self.assertIsNone(report['estimate']['raw_delta_deg'])


class CaptureQualityTests(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.folder = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))
        self.stack.enter_context(patch.object(socket, 'socket', side_effect=AssertionError('No sockets')))

    def test_malformed_and_nonfinite_json_become_invalid_sources(self):
        path = self.folder/'source.json'
        for text in ('{bad', '{"valid":true,"yaw_rad":NaN}',
                     '{"valid":true,"yaw_rad":Infinity}',
                     '{"valid":true,"yaw_rad":1e999}', '[]'):
            with self.subTest(document=text):
                path.write_text(text)
                self.assertEqual(observation.read_document(path), {})
        path.write_text('{"valid":false,"reason":"warmup"}')
        self.assertEqual(observation.read_document(path), {'valid': False, 'reason': 'warmup'})

    def run_capture(self, failure=None):
        now, rounds = [1.], [0]
        actual_read_text = Path.read_text
        self.log_root = self.folder/('capture_'+str(failure))

        def read_text(path, *args, **kwargs):
            if path == Path('/proc/sys/kernel/random/boot_id'):
                return 'boot\n'
            return actual_read_text(path, *args, **kwargs)

        def read_source(path):
            name = Path(path).name
            if name == observation.SOURCES['wheel']:
                rounds[0] += 1
                if rounds[0] == 3 and failure == 'error':
                    raise OSError('injected capture read failure')
                if rounds[0] == 3 and failure == 'interrupt':
                    raise KeyboardInterrupt()
                if rounds[0] == 1 and failure == 'late_first_sample':
                    now[0] += .3
            for source, filename in observation.SOURCES.items():
                if filename == name:
                    value = sample(now[0]-.01)['sources'][source]
                    value.update(bias_revision=2, bias_event_id='audit-event',
                                 startup_gyro_bias_rad_s=[.1, .2, .3],
                                 vertical_wz_raw_rad_s=.013, vertical_wz_startup_bias_rad_s=.0127,
                                 yaw_startup_bias_rad=.15, yaw_raw_rad=.2, raw_valid=True)
                    return value
            return {}

        def sleep(seconds):
            now[0] += seconds

        with patch.object(Path, 'read_text', read_text), \
                patch.object(observation, 'read_document', side_effect=read_source), \
                patch.object(observation.time, 'monotonic', side_effect=lambda: now[0]), \
                patch.object(observation.time, 'sleep', side_effect=sleep), \
                redirect_stdout(io.StringIO()):
            observation.main(['--duration-s', '.5', '--log-root', str(self.log_root),
                              '--telemetry-dir', str(self.folder/'telemetry'),
                              '--expected-dx-m', '.3', '--expected-dy-m', '0',
                              '--expected-yaw-deg', '0', '--expected-path-m', '.3'])

    def report(self):
        return json.loads(next(self.log_root.glob('*/report.json')).read_text())

    def test_normal_capture_reports_timer_completion_without_claiming_action_completion(self):
        self.run_capture()
        report = self.report()
        self.assertTrue(report['complete_window'])
        self.assertFalse(report['action_completion_verified'])
        self.assertIsNone(report['error'])
        self.assertFalse(report['interrupted'])
        self.assertGreaterEqual(report['duration_observed_s'], .5)
        self.assertTrue(report['sources']['wheel']['valid'])
        row = json.loads(next(self.log_root.glob('*/samples.jsonl')).read_text().splitlines()[0])
        self.assertEqual(row['sources']['imu']['bias_event_id'], 'audit-event')
        self.assertEqual(row['sources']['imu']['startup_gyro_bias_rad_s'], [.1, .2, .3])
        self.assertEqual(row['sources']['imu']['yaw_startup_bias_rad'], .15)
        self.assertEqual(row['sources']['imu']['yaw_raw_rad'], .2)

    def test_capture_exception_persists_partial_report_and_fails_explicitly(self):
        with self.assertRaisesRegex(RuntimeError, 'partial report saved'):
            self.run_capture('error')
        report = self.report()
        self.assertFalse(report['complete_window'])
        self.assertFalse(report['interrupted'])
        self.assertIn('OSError: injected capture read failure', report['error'])
        self.assertEqual(report['row_count'], 2)
        self.assertTrue(report['sources']['wheel']['valid'])
        self.assertNotIn('error_against_plan_not_ground_truth', report['sources']['wheel'])

    def test_interrupt_reports_partial_window_and_no_full_plan_comparison(self):
        self.run_capture('interrupt')
        report = self.report()
        self.assertFalse(report['complete_window'])
        self.assertTrue(report['interrupted'])
        self.assertIsNone(report['error'])
        self.assertNotIn('error_against_plan_not_ground_truth', report['sources']['wheel'])

    def test_late_first_read_does_not_claim_the_requested_window_was_observed(self):
        self.run_capture('late_first_sample')
        report = self.report()
        self.assertFalse(report['complete_window'])
        self.assertTrue(report['sources']['wheel']['valid'])
        self.assertNotIn('error_against_plan_not_ground_truth', report['sources']['wheel'])


if __name__ == '__main__':
    unittest.main()
