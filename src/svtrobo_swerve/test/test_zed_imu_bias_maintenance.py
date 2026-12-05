"""Offline tests of bounded, explicitly assumed stationary IMU bias updates."""
import json
import math
from pathlib import Path
import tempfile
import unittest

from test_zed_imu_telemetry import imu, sample, states


REFERENCE = dict(gyro_bias_rad_s=[0., 0., 0.], up_unit_sensor=[0., 0., 1.],
                 calibration_id='startup-calibration')


def feed(maintenance, count=100, gyro=(0., 0., math.radians(.21)),
         start=100., mutate=None):
    """200 Hz synthetic stream; all control evidence is explicit test input."""
    for index in range(count):
        t = start+index*.005
        value = sample(index*128, gyro=gyro)
        wheel, social = states(t)
        if mutate:
            mutate(index, value, wheel, social)
        gate = imu.stationary_gate(wheel, social, t, 'boot')
        maintenance.update(value, t, wheel, social, gate, REFERENCE)
    return maintenance


class MaintenanceTests(unittest.TestCase):
    def make(self):
        return imu.StationaryBiasMaintenance(window_s=.2, update_period_s=.1,
                                            session_id='test-session')

    def test_explicit_disarmed_neutral_required(self):
        for field, value in [('armed', True), ('armed', None), ('neutral', False), ('neutral', None)]:
            maintenance = self.make()
            feed(maintenance, mutate=lambda i, s, w, c: c.update({field: value}))
            self.assertEqual(maintenance.revision, 0)
            self.assertEqual(maintenance.reason, 'operator_not_disarmed_and_neutral')

    def test_small_steps_are_bounded_and_startup_bias_unchanged(self):
        maintenance = self.make()
        feed(maintenance, count=42)
        self.assertEqual(maintenance.revision, 1)
        self.assertAlmostEqual(math.degrees(maintenance.effective_bias[2]), .02)
        self.assertEqual(maintenance.startup_bias, [0.]*3)
        event = maintenance.last_event
        self.assertEqual(event['event_id'], 'test-session:stationary-bias-1')
        self.assertFalse(event['yaw_reset'])
        self.assertFalse(event['history_rewritten'])
        self.assertTrue(event['stationary_is_assumed'])
        self.assertEqual(event['temperature_c'], 25.34)

    def test_freezes_existing_bias_during_armed_slow_motion(self):
        maintenance = feed(self.make(), count=42)
        previous, revision = list(maintenance.effective_bias), maintenance.revision
        feed(maintenance, gyro=(0., 0., math.radians(.05)), start=100.21,
             mutate=lambda i, s, w, c: c.update(armed=True))
        self.assertEqual(maintenance.effective_bias, previous)
        self.assertEqual(maintenance.revision, revision)
        self.assertEqual(len(maintenance.samples), 0)

    def test_raw_bias_noise_within_deadband_does_not_create_events(self):
        maintenance = feed(self.make(), gyro=(0., 0., math.radians(.002)))
        self.assertEqual(maintenance.revision, 0)
        self.assertEqual(maintenance.effective_bias, [0.]*3)

    def test_micro_wheel_motion_below_generic_stop_gate_still_blocks_updates(self):
        maintenance = feed(self.make(), mutate=lambda i, s, w, c: w.update(wheel_speed_m_s=[.001]*4))
        self.assertEqual(maintenance.revision, 0)
        self.assertEqual(maintenance.reason, 'wheel_micro_motion')

    def test_accumulating_wheel_position_blocks_silent_slow_motion(self):
        maintenance = feed(self.make(), mutate=lambda i, s, w, c: w.update(x_m=i*.0001, path_m=i*.0001))
        self.assertEqual(maintenance.revision, 0)

    def test_source_session_calibration_and_gap_changes_reset_window(self):
        for key, changed in [('session_id', 'other'), ('calibration_id', 'other'), ('gap_count', 1)]:
            maintenance = feed(self.make(), count=30)
            t = 100.15
            wheel, social = states(t)
            wheel[key] = changed
            maintenance.update(sample(30*128), t, wheel, social,
                               (True, 'stationary_verified'), REFERENCE)
            self.assertEqual(len(maintenance.samples), 0)
            self.assertEqual(maintenance.reason, 'maintenance_source_changed_or_reversed')
            self.assertEqual(maintenance.revision, 0)

    def test_source_time_reversal_and_missing_metadata_reset_window(self):
        for change in ({'sample_time_s': 100.}, {'session_id': None}):
            maintenance = feed(self.make(), count=30)
            wheel, social = states(100.15)
            wheel.update(change)
            maintenance.update(sample(30*128), 100.15, wheel, social, (True, 'ok'), REFERENCE)
            self.assertEqual(len(maintenance.samples), 0)

    def test_same_timestamp_changed_pose_resets_maintenance_window(self):
        maintenance = feed(self.make(), count=30)
        wheel, social = states(100.15)
        wheel.update(sample_time_s=100.145, x_m=.00001)
        maintenance.update(sample(30*128), 100.15, wheel, social, (True, 'ok'), REFERENCE)
        self.assertEqual(len(maintenance.samples), 0)
        self.assertEqual(maintenance.reason, 'maintenance_wheel_sample_mutated')

    def test_imu_gap_cannot_join_short_windows(self):
        maintenance = feed(self.make(), count=30)
        feed(maintenance, count=30, start=101.)
        self.assertEqual(maintenance.revision, 0)
        self.assertLess(maintenance.snapshot()['collected_s'], .2)

    def test_acceleration_pose_change_blocks_update(self):
        def tilted(index, value, wheel, social):
            value['accel_m_s2'] = [9.8*math.sin(math.radians(1.)), 0.,
                                  9.8*math.cos(math.radians(1.))]
        maintenance = feed(self.make(), mutate=tilted)
        self.assertEqual(maintenance.revision, 0)
        self.assertEqual(maintenance.reason, 'acceleration_direction_changed')

    def test_rotation_and_large_residual_cannot_become_bias(self):
        for rate in (.5, 2.1):
            maintenance = feed(self.make(), gyro=(0., 0., math.radians(rate)))
            self.assertEqual(maintenance.revision, 0)
            self.assertEqual(maintenance.effective_bias, [0.]*3)

    def test_variance_and_thermal_drift_prevent_updates(self):
        cases = [
            lambda i, s, w, c: s.update(gyro_rad_s=[.005 if i % 2 else -.005, 0., 0.]),
            lambda i, s, w, c: s.update(accel_m_s2=[0., 0., 9.8+(.05 if i % 2 else -.05)]),
            lambda i, s, w, c: s.update(imu_temperature_c=25.+i*.005*.03),
            lambda i, s, w, c: s.update(imu_temperature_c=None),
        ]
        for change in cases:
            maintenance = feed(self.make(), mutate=change)
            self.assertEqual(maintenance.revision, 0)
            self.assertEqual(maintenance.effective_bias, [0.]*3)

    def test_total_adjustment_limit_is_not_bypassed_by_small_steps(self):
        maintenance = self.make()
        maintenance.initialize(REFERENCE)
        maintenance.effective_bias = [0., 0., math.radians(.74)]
        feed(maintenance, gyro=(0., 0., math.radians(.95)))
        self.assertEqual(maintenance.revision, 0)
        self.assertAlmostEqual(math.degrees(maintenance.effective_bias[2]), .74)

    def test_explicitly_reports_unobservable_slow_external_yaw_limit(self):
        maintenance = feed(self.make())
        status = maintenance.snapshot()
        self.assertTrue(status['stationary_is_assumed'])
        self.assertIn('cannot be fully distinguished', status['identifiability_limit'])


class EstimatorMaintenanceTests(unittest.TestCase):
    def test_raw_sampling_continues_during_warmup(self):
        estimator = imu.ImuEstimator(.2, 'boot', warmup_s=1.)
        for i in range(100):
            t = 100+i*.005
            state = estimator.update(sample(i*128), t, *states(t))
        self.assertTrue(state['raw_valid'])
        self.assertFalse(state['valid'])
        self.assertEqual(state['reason'], 'warming_up')
        self.assertEqual(state['calibration_progress']['samples'], 0)
        self.assertAlmostEqual(state['warmup']['remaining_s'], .505)
        self.assertEqual(state['gyro_rad_s'], [.001, .002, .003])

    def test_startup_calibration_rejects_thermal_slope_but_raw_stays_available(self):
        estimator = imu.ImuEstimator(.2, 'boot', warmup_s=0.)
        for i in range(42):
            t = 100+i*.005
            value = sample(i*128)
            value['imu_temperature_c'] = 25+i*.005*.03
            state = estimator.update(value, t, *states(t))
        self.assertTrue(state['raw_valid'])
        self.assertFalse(state['bias_ready'])
        self.assertGreater(state['calibration_progress']['resets'], 0)

    def test_startup_window_never_spans_source_change_or_sensor_gap(self):
        for changed in ('session_id', 'calibration_id', 'gap_count', 'invalid_sample'):
            estimator = imu.ImuEstimator(.2, 'boot', warmup_s=0.)
            for i in range(61):
                t = 100+i*.005
                value = sample(i*128)
                wheel, social = states(t)
                if i >= 30 and changed != 'invalid_sample':
                    wheel[changed] = 1 if changed == 'gap_count' else 'new-source'
                if i == 30 and changed == 'invalid_sample':
                    value['raw_valid'] = False
                state = estimator.update(value, t, wheel, social)
            self.assertFalse(state['bias_ready'], changed)
            self.assertLess(state['calibration_progress']['elapsed_s'], .2)

    def test_startup_same_stamp_pose_mutation_cannot_be_used(self):
        estimator = imu.ImuEstimator(.2, 'boot', warmup_s=0.)
        estimator.update(sample(0), 100., *states(100.))
        wheel, social = states(100.005)
        wheel.update(sample_time_s=100., x_m=.00001)
        value = estimator.update(sample(128), 100.005, wheel, social)
        self.assertEqual(value['reason'], 'calibration_wheel_sample_mutated')
        self.assertEqual(value['calibration_progress']['samples'], 0)

    def test_online_bias_updates_preserve_identity_history_and_reference_branches(self):
        estimator = imu.ImuEstimator(.2, 'boot', 'session', warmup_s=0.)
        events, previous_yaw, previous_revision = [], 0., 0
        for i in range(17001):
            t = 100+i*.005
            gyro = (0., 0., 0. if i < 50 else math.radians(.21))
            state = estimator.update(sample(i*128, gyro=gyro), t, *states(t))
            if state['bias_revision'] != previous_revision:
                events.append(state)
                self.assertLess(abs(state['yaw_rad']-previous_yaw), math.radians(.21)*.0051)
                self.assertEqual(state['calibration_id'], estimator.calibration.result['calibration_id'])
            previous_yaw, previous_revision = state['yaw_rad'], state['bias_revision']
        self.assertGreaterEqual(len(events), 12)
        self.assertLess(abs(math.degrees(state['vertical_wz_rad_s'])), .03)
        self.assertAlmostEqual(math.degrees(state['vertical_wz_startup_bias_rad_s']), .21)
        self.assertGreater(math.degrees(state['yaw_startup_bias_rad']), 17.)
        self.assertGreater(state['yaw_rad'], 0.)  # No forced zero or historical rewrite.
        self.assertLess(state['yaw_rad'], state['yaw_startup_bias_rad'])
        self.assertEqual(state['startup_gyro_bias_rad_s'], [0.]*3)
        effective = list(state['gyro_bias_rad_s'])
        rejected = estimator.reject('test_gap', t+.2)
        self.assertEqual(rejected['gyro_bias_rad_s'], effective)
        self.assertEqual(rejected['bias_maintenance']['samples'], 0)
        self.assertEqual(rejected['yaw_rad'], state['yaw_rad'])

    def test_armed_very_slow_rotation_integrates_without_bias_change(self):
        estimator = imu.ImuEstimator(.2, 'boot', warmup_s=0.)
        estimator.calibration.result = REFERENCE
        for i in range(1001):
            t = 100+i*.005
            wheel, social = states(t)
            social['armed'] = True
            state = estimator.update(sample(i*128, gyro=(0., 0., math.radians(.05))), t, wheel, social)
        self.assertEqual(state['bias_revision'], 0)
        self.assertAlmostEqual(math.degrees(state['yaw_rad']), .25)
        self.assertEqual(state['bias_maintenance']['reason'], 'operator_not_disarmed_and_neutral')

    def test_audit_keeps_temperature_raw_branches_and_exactly_one_record_per_revision(self):
        estimator = imu.ImuEstimator(.2, 'boot', 'session', warmup_s=0.)
        estimator.calibration.result = REFERENCE
        estimator.maintenance = imu.StationaryBiasMaintenance(window_s=.2, update_period_s=5.,
                                                              session_id='session')
        with tempfile.TemporaryDirectory() as folder:
            audit = imu.AuditLog(Path(folder)/'audit')
            for i in range(100):
                t = 100+i*.005
                value = sample(i*128, gyro=(0., 0., math.radians(.21)))
                state = estimator.update(value, t, *states(t))
                audit.append(value, state)
            audit.close()
            records = [json.loads(line) for line in (audit.folder/'bias_events.jsonl').read_text().splitlines()]
            self.assertEqual(len(records), 1)
            self.assertEqual(records[0]['calibration_id'], 'startup-calibration')
            self.assertEqual(records[0]['bias_revision'], 1)
            self.assertEqual(records[0]['temperature_c'], 25.34)
            rows = [dict(zip(audit.COLUMNS, json.loads(line))) for line in (audit.folder/'raw_0.jsonl').read_text().splitlines()]
            self.assertEqual(rows[-1]['imu_temperature_c'], 25.34)
            self.assertAlmostEqual(rows[-1]['vertical_wz_raw_rad_s'], math.radians(.21))
            self.assertAlmostEqual(rows[-1]['vertical_wz_startup_bias_rad_s'], math.radians(.21))
            self.assertEqual(rows[-1]['bias_event_id'], records[0]['event_id'])
            self.assertEqual(json.loads((audit.folder/'calibration_current.json').read_text())['bias_revision'], 1)


if __name__ == '__main__':
    unittest.main()
