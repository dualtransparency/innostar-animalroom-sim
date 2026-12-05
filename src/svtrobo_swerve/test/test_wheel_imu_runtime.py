"""File/clock-only fusion runtime tests; hardware and ROS are forbidden."""
import copy
import json
import math
from pathlib import Path
import socket
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import wheel_imu_odometry as runtime


REQUEST = '00000000-0000-4000-8000-000000000011'


def wheel(t, **changes):
    value = dict(boot_id=runtime.ipc.BOOT, session_id='wheel-session', calibration_id='wheel-cal',
                 monotonic_s=t, sample_time_s=t, valid=True, online=True, gap_count=0,
                 x_m=0., y_m=0., yaw_rad=0., path_m=0., vx_m_s=0., vy_m_s=0., wz_rad_s=0.,
                 residual_rms_m_s=0., wheel_speed_m_s=[0.] * 4, steering_rad=[0.] * 4,
                 distance_calibrated=False)
    value.update(changes)
    return value


def imu(t, **changes):
    value = dict(boot_id=runtime.ipc.BOOT, session_id='imu-session', calibration_id='imu-cal',
                 monotonic_s=t, sample_time_s=t, valid=True, online=True, bias_ready=True,
                 gap_count=0, yaw_rad=0., vertical_wz_rad_s=0., gyro_bias_rad_s=[0.] * 3,
                 gravity_unit_sensor=[0., 0., 1.])
    value.update(changes)
    return value


class FakeCore:
    """Spy for runtime routing; does not pretend to validate fusion mathematics."""
    def __init__(self, **options):
        self.options, self.calls, self.invalidations = options, [], []
        self.state = dict(valid=False, reason='waiting', sample_time_s=None, updated=False,
                          gap_count=0, coverage_complete=True, x_m=0., y_m=0., yaw_rad=0.,
                          path_m=0., vx_m_s=0., vy_m_s=0., wz_rad_s=0.,
                          pure_wheel={'x_m': 0.}, pure_gyro={'x_m': 0.})

    def update(self, w, i, now_s):
        self.calls.append((copy.deepcopy(w), copy.deepcopy(i), now_s))
        if w.get('valid') is not True or i.get('valid') is not True or i.get('bias_ready') is not True:
            return self.invalidate('fake_source_invalid', now_s)
        if any(not math.isfinite(r.get('yaw_rad', math.nan)) for r in (w, i)):
            return self.invalidate('fake_nonfinite_source', now_s)
        if any(not 0 <= now_s-r['sample_time_s'] <= .25 for r in (w, i)):
            return self.invalidate('fake_stale_source', now_s)
        self.state.update(valid=True, reason='fake_integrated', updated=True,
                          sample_time_s=w['sample_time_s'], x_m=w['x_m'], y_m=w['y_m'],
                          yaw_rad=w['yaw_rad'], path_m=w['path_m'])
        return self.snapshot()

    def invalidate(self, reason, now_s):
        self.invalidations.append((reason, now_s))
        self.state.update(valid=False, reason=reason, updated=False,
                          gap_count=self.state['gap_count'] + 1, coverage_complete=False)
        return self.snapshot()

    def snapshot(self):
        return copy.deepcopy(self.state)


class SpyRecorder:
    def __init__(self, log_root, config):
        self.config, self.last_trial = config, None
        self.samples, self.finishes = [], []

    def observe(self, request, state, sample):
        self.samples.append(copy.deepcopy(sample))

    def finish(self, state=None, reason=None):
        self.finishes.append(reason)


class FusionRuntimeTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.args = SimpleNamespace(wheel=self.folder/'wheel.json', imu=self.folder/'imu.json',
                                    output=self.folder/'output.json', log_root=self.folder/'trials',
                                    tau_s=5., duration_s=.019, ros=False)
        self.now, self.index = 100., 0
        self.cores, self.recorders, self.writes = [], [], []
        self.frames = []
        self.real_write = runtime.write_json
        for target, value in [(runtime.socket if hasattr(runtime, 'socket') else socket, 'socket')]:
            p = patch.object(target, value, side_effect=AssertionError('hardware forbidden'))
            p.start()
            self.addCleanup(p.stop)

    def put_frame(self):
        for path, record in zip((self.args.wheel, self.args.imu), self.frames[self.index]):
            if record is None:
                path.unlink(missing_ok=True)
            else:
                # Inputs may deliberately be malformed/nonfinite external JSON.
                path.write_text(json.dumps(record))

    def sleep(self, seconds):
        self.now = round(self.now + max(.02, seconds), 9)
        self.index += 1
        if self.index < len(self.frames):
            self.put_frame()

    def core(self, **options):
        result = FakeCore(**options)
        self.cores.append(result)
        return result

    def recorder(self, log_root, config):
        result = SpyRecorder(log_root, config)
        self.recorders.append(result)
        return result

    def write(self, path, record):
        self.writes.append(copy.deepcopy(record))
        self.real_write(path, record)

    def run_frames(self, frames, real_recorder=False, ipc_records=None):
        self.frames = frames
        self.args.duration_s = .02 * len(frames) - .001
        self.put_frame()
        def read_ipc(path):
            if ipc_records is None:
                return None
            pair = ipc_records[min(self.index, len(ipc_records)-1)]
            return pair[0] if path == runtime.ipc.INPUT else pair[1]
        recorder_factory = runtime.TrialRecorder if real_recorder else self.recorder
        with patch.object(runtime, 'WheelImuOdometry', side_effect=self.core), \
                patch.object(runtime, 'TrialRecorder', side_effect=recorder_factory), \
                patch.object(runtime, 'RosFusionOutput', side_effect=AssertionError('ROS forbidden')), \
                patch.object(runtime, 'read_ipc', side_effect=read_ipc), \
                patch.object(runtime, 'write_json', side_effect=self.write), \
                patch.object(runtime.signal, 'signal'), \
                patch.object(runtime.time, 'monotonic', side_effect=lambda: self.now), \
                patch.object(runtime.time, 'monotonic_ns', side_effect=lambda: round(self.now*1e9)), \
                patch.object(runtime.time, 'time_ns', side_effect=lambda: 1_700_000_000_000_000_000+round(self.now*1e9)), \
                patch.object(runtime.time, 'sleep', side_effect=self.sleep):
            runtime.run(self.args)
        return self.cores[-1]

    def test_latest_files_are_paired_by_source_time_not_republication_time(self):
        frames = [(wheel(99.99), imu(99.99)),
                  (wheel(99.991, monotonic_s=100.02), imu(100.02))]
        core = self.run_frames(frames)
        selected = core.calls[-1][1]
        self.assertEqual(selected['sample_time_s'], 99.99)
        self.assertEqual(selected['monotonic_s'], 99.99)
        self.assertEqual(core.calls[-1][2], 100.02)

    def test_repeated_files_never_receive_invented_source_timestamps(self):
        core = self.run_frames([(wheel(100.), imu(100.))] * 15)
        self.assertEqual({c[0]['sample_time_s'] for c in core.calls}, {100.})
        self.assertEqual({c[1]['sample_time_s'] for c in core.calls}, {100.})
        before_stop = self.recorders[0].samples[-1]
        self.assertFalse(before_stop['valid'])
        self.assertEqual(before_stop['reason'], 'latest_imu_stale_or_future')
        self.assertEqual(before_stop['sample_time_s'], 100.)

    def test_invalid_latest_imu_cannot_be_hidden_by_good_nearest_history(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.01), imu(100.02, valid=False, reason='sensor_fault'))])
        self.assertFalse(core.calls[-1][1]['valid'])
        self.assertFalse(self.recorders[0].samples[-1]['valid'])

    def test_new_imu_gap_prevents_selection_from_previous_gap(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.001), imu(100.02, gap_count=1))])
        self.assertEqual(core.calls[-1][1]['gap_count'], 1)
        self.assertEqual(core.calls[-1][1]['sample_time_s'], 100.02)

    def test_new_imu_session_and_calibration_clear_old_nearby_samples(self):
        for field in ('session_id', 'calibration_id'):
            with self.subTest(field=field):
                self.now, self.index = 100., 0
                core = self.run_frames([(wheel(100.), imu(100.)),
                                       (wheel(100.001), imu(100.02, **{field: 'replacement'}))])
                self.assertEqual(core.calls[-1][1][field], 'replacement')

    def test_missing_imu_file_clears_history_before_recovery(self):
        core = self.run_frames([(wheel(100.), imu(100.)), (wheel(100.02), None),
                               (wheel(100.001), imu(100.04))])
        self.assertIn('source_file_unavailable', [r for r, _ in core.invalidations])
        self.assertEqual(core.calls[-1][1]['sample_time_s'], 100.04)

    def test_wrong_boot_never_reaches_core_as_valid_data(self):
        for w, i in [(wheel(100., boot_id='old'), imu(100.)),
                     (wheel(100.), imu(100., boot_id='old'))]:
            with self.subTest(wheel_boot=w['boot_id'], imu_boot=i['boot_id']):
                self.now, self.index = 100., 0
                core = self.run_frames([(w, i)])
                self.assertEqual(core.calls, [])
                self.assertEqual(core.invalidations[0][0], 'source_not_current_boot')

    def test_malformed_file_is_explicitly_invalid_instead_of_reusing_previous(self):
        core = self.run_frames([(wheel(100.), imu(100.)), ([], imu(100.02))])
        self.assertEqual(len(core.calls), 1)
        self.assertEqual(self.recorders[0].samples[-1]['reason'], 'source_file_unavailable')

    def test_same_sample_time_changed_contents_cannot_reuse_old_good_pair(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.02), imu(100., monotonic_s=100.02, yaw_rad=.4))])
        self.assertEqual(len(core.calls), 1)
        self.assertIn('latest_imu_changed_at_same_time', [r for r, _ in core.invalidations])
        self.assertFalse(self.recorders[0].samples[-1]['valid'])
        self.assertEqual(self.recorders[0].samples[-1]['feedback']['imu']['yaw_rad'], .4)

    def test_same_sample_time_bias_retraction_is_not_hidden_by_cache(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.02), imu(100., monotonic_s=100.02, bias_ready=False))])
        self.assertEqual(len(core.calls), 1)
        self.assertIn('latest_imu_bias_not_ready', [r for r, _ in core.invalidations])
        self.assertFalse(self.recorders[0].samples[-1]['valid'])

    def test_advancing_latest_bias_retraction_cannot_select_old_ready_imu(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.001), imu(100.02, bias_ready=False))])
        self.assertEqual(len(core.calls), 1)
        self.assertIn('latest_imu_bias_not_ready', [r for r, _ in core.invalidations])
        self.assertFalse(self.recorders[0].samples[-1]['valid'])
        self.assertFalse(self.recorders[0].samples[-1]['feedback']['imu']['bias_ready'])

    def test_latest_timestamp_reversal_cannot_be_hidden_by_nearest_old_sample(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.001), imu(99.99, monotonic_s=100.02))])
        self.assertEqual(len(core.calls), 1)
        self.assertIn('latest_imu_time_reversed', [r for r, _ in core.invalidations])
        self.assertFalse(self.recorders[0].samples[-1]['valid'])

    def test_future_latest_imu_cannot_be_hidden_by_old_nearby_valid_sample(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.001), imu(100.5))])
        self.assertEqual(len(core.calls), 1)
        self.assertIn('latest_imu_stale_or_future', [r for r, _ in core.invalidations])
        self.assertFalse(self.recorders[0].samples[-1]['valid'])

    def test_stale_latest_imu_cannot_be_hidden_by_buffered_fresher_sample(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.001), imu(99., monotonic_s=100.02))])
        self.assertEqual(len(core.calls), 1)
        self.assertIn('latest_imu_stale_or_future', [r for r, _ in core.invalidations])
        self.assertFalse(self.recorders[0].samples[-1]['valid'])

    def test_equal_source_time_replaces_publication_metadata_without_changing_sample_time(self):
        core = self.run_frames([(wheel(100.), imu(100.)),
                               (wheel(100.02), imu(100., monotonic_s=100.02))])
        self.assertEqual(core.calls[-1][1]['sample_time_s'], 100.)
        self.assertEqual(core.calls[-1][1]['monotonic_s'], 100.02)

    def test_nonfinite_nested_diagnostics_are_sanitized_and_block_validity(self):
        bad = wheel(100., wheel_speed_m_s=[0., math.inf, 0., 0.])
        core = self.run_frames([(bad, imu(100.))])
        self.assertEqual(core.calls, [])
        self.assertIn('nonfinite_source_data', [r for r, _ in core.invalidations])
        self.assertEqual(self.writes[0]['wheel_speed_m_s'], [0., None, 0., 0.])
        self.assertFalse(self.writes[0]['valid'])

    def test_invalid_latest_record_empties_nearest_history(self):
        matcher = runtime.ImuMatcher()
        matcher.select(wheel(100.), imu(100.))
        selected, error = matcher.select(wheel(100.01), imu(100.02, valid=False))
        self.assertFalse(selected['valid'])
        self.assertEqual(list(matcher.buffer), [])
        selected, error = matcher.select(wheel(100.001), imu(100.04, gap_count=1))
        self.assertIsNone(error)
        self.assertEqual(selected['sample_time_s'], 100.04)

    def test_nonfinite_source_diagnostics_cannot_prevent_invalid_json_publication(self):
        self.run_frames([(wheel(100., yaw_rad=math.nan), imu(100.))])
        result = json.loads(self.args.output.read_text())
        self.assertFalse(result['valid'])
        self.assertFalse(result['online'])
        self.assertIsNone(result['feedback']['wheel']['yaw_rad'])
        self.assertNotIn('NaN', self.args.output.read_text())

    def test_output_session_is_fixed_but_each_restart_has_new_origin_identity(self):
        self.run_frames([(wheel(100.), imu(100.)), (wheel(100.02), imu(100.02))])
        first = self.recorders[0].samples
        self.assertEqual(len({r['session_id'] for r in first}), 1)
        self.assertTrue(all(r['read_only'] for r in first))
        self.assertTrue(all(r['config']['provisional'] for r in first))
        self.assertTrue(all(r['yaw_sign_verified'] is False for r in first))
        self.assertTrue(all(r['config']['independent_translation_measurement'] is False for r in first))
        session = first[0]['session_id']
        self.now, self.index = 100., 0
        self.run_frames([(wheel(100.), imu(100.))])
        self.assertNotEqual(session, self.recorders[-1].samples[0]['session_id'])
        final = json.loads(self.args.output.read_text())
        self.assertFalse(final['valid'])
        self.assertEqual(final['reason'], 'fusion_observer_stopped')
        self.assertEqual(self.recorders[-1].finishes, ['fusion_observer_stopped'])

    def test_real_trial_recorder_keeps_invalid_gap_even_after_recovery(self):
        frames = [(wheel(100.), imu(100.)), (wheel(100.02), imu(100.02)),
                  (wheel(100.04), imu(100.04, valid=False)),
                  (wheel(100.06, x_m=.01, path_m=.01), imu(100.06, gap_count=1))]
        idle = dict(request_id=None, active=False, monotonic_s=100., sent_twist=[0., 0., 0.])
        requests = [idle] + [dict(request_id=REQUEST, direction='up', active=True,
                                 monotonic_s=100.+i*.02, sent_twist=[.1, 0., 0.]) for i in range(1, 4)]
        terminal = dict(request_id=REQUEST, phase='finished', stop_confirmed=True,
                        result={'completed': True, 'error': None})
        self.run_frames(frames, real_recorder=True,
                        ipc_records=[(r, terminal if i == 3 else None) for i, r in enumerate(requests)])
        records = list(self.args.log_root.glob('*/trial.json'))
        self.assertEqual(len(records), 1)
        result = json.loads(records[0].read_text())
        self.assertFalse(result['quality']['valid'])
        self.assertIn('invalid_feedback', result['quality']['reasons'])
        self.assertIn('gap_count_changed', result['quality']['reasons'])
        samples = [json.loads(r) for r in (records[0].parent/'samples.jsonl').read_text().splitlines()]
        self.assertTrue(any(not r['odom']['valid'] for r in samples))
        self.assertTrue(all('pure_gyro' in r['feedback'] and 'pure_wheel' in r['feedback'] for r in samples))

    def test_real_trial_recorder_does_not_invent_start_when_service_starts_mid_action(self):
        request = dict(request_id=REQUEST, direction='up', active=True,
                       monotonic_s=100., sent_twist=[.1, 0., 0.])
        terminal = dict(request_id=REQUEST, phase='finished', stop_confirmed=True, result={'completed': True})
        self.run_frames([(wheel(100.), imu(100.)), (wheel(100.02), imu(100.02))],
                        real_recorder=True, ipc_records=[(request, None), (request, terminal)])
        self.assertEqual(list(self.args.log_root.glob('*/trial.json')), [])


if __name__ == '__main__':
    unittest.main()
