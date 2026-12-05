"""Offline IMU protocol, timing, calibration and read-only boundary tests."""
import ast
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import zed_imu_telemetry as imu


def report(ticks=64, gyro=(1, -2, 3), accel=(0, 0, 4096), valid=True):
    data = bytearray(64)
    data[0], data[1] = 1, 0 if valid else 1
    struct.pack_into('<Q', data, 2, ticks)
    struct.pack_into('<3h', data, 10, *gyro)
    struct.pack_into('<3h', data, 16, *accel)
    struct.pack_into('<h', data, 28, 2534)
    data[30] = 2
    struct.pack_into('<3h', data, 31, 16, -32, 48)
    data[46], data[47] = 123, 2
    return bytes(data)


def sample(ticks, gyro=(.001, .002, .003), accel=(0., 0., 9.8189)):
    data = imu.parse_report(report(ticks))
    data.update(gyro_rad_s=list(gyro), accel_m_s2=list(accel))
    return data


def states(t):
    wheel = dict(boot_id='boot', monotonic_s=t, sample_time_s=t, online=True,
                 valid=True, vx_m_s=0., vy_m_s=0., wz_rad_s=0., wheel_speed_m_s=[0.]*4,
                 session_id='wheel-session', calibration_id='wheel-calibration', gap_count=0,
                 x_m=0., y_m=0., yaw_rad=0., path_m=0.)
    social = dict(boot_id='boot', monotonic_s=t, active=False,
                  armed=False, neutral=True, awaiting_terminal=False, sent_twist=[0.]*3)
    return wheel, social


class ProtocolTests(unittest.TestCase):
    def test_layout_units_and_correct_environment_offset(self):
        value = imu.parse_report(report(2**53+1))
        self.assertEqual(value['device_ticks'], 2**53+1)
        self.assertEqual(value['raw_gyro'], [1, -2, 3])
        self.assertAlmostEqual(value['gyro_rad_s'][1], math.radians(-2000/32768))
        self.assertAlmostEqual(value['accel_m_s2'][2], 9.8189)
        self.assertAlmostEqual(value['imu_temperature_c'], 25.34)
        self.assertEqual(value['environment_status'], 2)
        self.assertAlmostEqual(value['magnetic_field_t'][2], 3e-6)

    def test_exact_packed_and_padded_lengths_supported(self):
        self.assertTrue(imu.parse_report(report()[:62])['raw_valid'])
        for size in (0, 1, 46, 61, 63, 65):
            with self.assertRaises(ValueError):
                imu.parse_report((report()+b'\0')[:size])

    def test_invalid_report_id_and_status_rejected(self):
        data = bytearray(report())
        data[0] = 0
        with self.assertRaises(ValueError):
            imu.parse_report(data)
        data[0], data[1] = 1, 3
        with self.assertRaises(ValueError):
            imu.parse_report(data)
        self.assertFalse(imu.parse_report(report(valid=False))['raw_valid'])

    def test_device_identity_requires_exact_serial_and_unique_match(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            path = root/'hidraw7/device'
            path.mkdir(parents=True)
            (path/'uevent').write_text('HID_ID='+imu.HID_ID+'\nHID_UNIQ=wrong\n')
            with self.assertRaises(RuntimeError):
                imu.find_device(root)
            (path/'uevent').write_text('HID_ID='+imu.HID_ID+'\nHID_UNIQ='+imu.SERIAL+'\n')
            self.assertEqual(imu.find_device(root), Path('/dev/hidraw7'))
            other = root/'hidraw8/device'
            other.mkdir(parents=True)
            (other/'uevent').write_text((path/'uevent').read_text())
            with self.assertRaises(RuntimeError):
                imu.find_device(root)

    def test_transport_only_stream_toggle_and_keepalive(self):
        capture = imu.HidCapture()
        capture.fd = 99
        capture.last_ping_s = 1.
        with patch.object(imu.fcntl, 'ioctl') as call, patch.object(imu.time, 'monotonic', return_value=2.1), patch.object(imu.select, 'select', return_value=([], [], [])):
            capture._stream(True)
            self.assertIsNone(capture.read())
            capture._stream(False)
        self.assertEqual([item.args[2] for item in call.call_args_list], [b'\x32\x01', b'\x21\xf2', b'\x32\x00'])

    def test_close_stops_stream_even_when_no_more_read_loop(self):
        capture = imu.HidCapture()
        capture.fd, capture.lock_fd, capture.streaming = 99, 98, True
        with patch.object(imu.fcntl, 'ioctl') as call, patch.object(imu.os, 'close') as close:
            capture.close()
            capture.close()
        self.assertEqual(call.call_args.args[2], b'\x32\x00')
        self.assertEqual([c.args[0] for c in close.call_args_list], [99, 98])


class ClockTests(unittest.TestCase):
    def test_large_integer_timestamp_deltas_stay_precise(self):
        clock = imu.DeviceClock()
        clock.update(2**53+1, 100.)
        value = clock.update(2**53+65, 100.0025)
        self.assertTrue(value['valid'])
        self.assertAlmostEqual(value['dt_s'], .0025)
        self.assertAlmostEqual(value['sample_time_s'], 100.0025)

    def test_duplicate_and_reversal_break_chain_then_reanchor(self):
        clock = imu.DeviceClock()
        clock.update(128, 100.)
        self.assertEqual(clock.update(128, 100.001)['reason'], 'duplicate_device_timestamp')
        self.assertEqual(clock.update(128, 100.002)['reason'], 'duplicate_device_timestamp')
        value = clock.update(192, 100.003)
        self.assertEqual(value['reason'], 'clock_anchor')
        self.assertIsNone(value['dt_s'])
        self.assertEqual(clock.update(64, 100.004)['reason'], 'device_timestamp_reversed')
        self.assertEqual(clock.update(128, 100.005)['reason'], 'clock_anchor')

    def test_hardware_host_gap_and_backwards_host_rejected(self):
        for tick, host, reason in [(4096, 100.0025, 'sample_gap'),
                                   (128, 100.2, 'sample_gap'), (128, 99., 'host_timestamp_reversed')]:
            clock = imu.DeviceClock()
            clock.update(64, 100.)
            self.assertEqual(clock.update(tick, host)['reason'], reason)

    def test_accumulated_clock_divergence_does_not_silently_integrate(self):
        clock = imu.DeviceClock()
        clock.update(0, 100.)
        result = None
        for i in range(1, 20):
            result = clock.update(i*64, 100.+i*.0125)
            if not result['valid']:
                break
        self.assertEqual(result['reason'], 'device_host_clock_diverged')

    def test_published_source_timestamp_never_later_than_receive(self):
        clock = imu.DeviceClock()
        clock.update(0, 100.)
        previous = 100.
        for i in range(1, 9):
            now = 100+i*.0005
            result = clock.update(i*64, now)
            self.assertTrue(result['valid'])
            self.assertLessEqual(result['sample_time_s'], now)
            self.assertGreater(result['sample_time_s'], previous)
            self.assertAlmostEqual(result['unadjusted_device_time_s'], 100+i*.0025)
            self.assertAlmostEqual(result['dt_s'], .0025)
            previous = result['sample_time_s']

    def test_half_percent_oscillator_difference_both_directions_is_not_a_gap(self):
        for rate in (.99456582, 1.00543418):
            clock = imu.DeviceClock()
            previous = 100.-1.
            for i in range(16000):
                # Alternating USB arrival delay; no dropped hardware samples.
                now = 100+i*.0025*rate+(i % 3)*.0003
                result = clock.update(i*64, now)
                self.assertTrue(result['valid'], (i, result))
                self.assertLessEqual(result['sample_time_s'], now)
                self.assertGreater(result['sample_time_s'], previous)
                self.assertLessEqual(now-result['sample_time_s'], .013)
                previous = result['sample_time_s']

    def test_offset_adaptation_cannot_hide_abrupt_device_jump(self):
        clock = imu.DeviceClock()
        clock.update(0, 100.)
        result = clock.update(1536, 100.0025)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'device_clock_interval_discontinuity')


class CalibrationTests(unittest.TestCase):
    def test_stationary_gate_requires_both_streams_and_wheel_source_fresh(self):
        wheel, social = states(100.)
        self.assertTrue(imu.stationary_gate(wheel, social, 100., 'boot')[0])
        cases = [(None, social), (wheel, None), (dict(wheel, boot_id='old'), social),
                 (dict(wheel, monotonic_s=99.), social), (dict(wheel, sample_time_s=99.), social),
                 (dict(wheel, valid=False), social), (dict(wheel, vx_m_s=.01), social),
                 (dict(wheel, wheel_speed_m_s=[.1, -.1, .1, -.1]), social),
                 (wheel, dict(social, active=True)), (wheel, dict(social, sent_twist=[.1, 0., 0.])),
                 (dict(wheel, wz_rad_s=float('nan')), social)]
        for a, b in cases:
            self.assertFalse(imu.stationary_gate(a, b, 100., 'boot')[0])

    def test_bias_and_specific_force_up_are_saved(self):
        calibration = imu.StationaryCalibration(.2)
        for i in range(82):
            calibration.add(sample(i*64, gyro=(.01, -.02, .003), accel=(0., 9.8, 0.)), 100+i*.0025, (True, 'ok'))
        value = calibration.result
        self.assertIsNotNone(value)
        self.assertEqual(value['gyro_bias_rad_s'], [.01, -.02, .003])
        self.assertEqual(value['up_unit_sensor'], [0., 1., 0.])
        self.assertFalse(value['yaw_sign_verified'])
        self.assertFalse(value['mechanical_extrinsics_verified'])

    def test_default_never_calibrates_automatically(self):
        calibration = imu.StationaryCalibration()
        for i in range(100):
            calibration.add(sample(i*64), 100+i*.0025, (True, 'ok'))
        self.assertIsNone(calibration.result)
        self.assertEqual(calibration.count, 0)

    def test_movement_resets_contiguous_window(self):
        calibration = imu.StationaryCalibration(.2)
        for i in range(40):
            calibration.add(sample(i*64), 100+i*.0025, (True, 'ok'))
        calibration.add(sample(40*64), 100.1, (False, 'action_active'))
        self.assertEqual(calibration.count, 0)
        self.assertEqual(calibration.resets, 1)
        for i in range(41, 100):
            calibration.add(sample(i*64), 100+i*.0025, (True, 'ok'))
        self.assertIsNone(calibration.result)

    def test_unstable_gyro_window_cannot_become_bias(self):
        calibration = imu.StationaryCalibration(.2)
        for i in range(100):
            calibration.add(sample(i*64, gyro=(.02 if i % 2 else -.02, 0., 0.)), 100+i*.0025, (True, 'ok'))
        self.assertIsNone(calibration.result)
        self.assertGreaterEqual(calibration.resets, 1)

    def test_large_constant_rotation_and_accel_outlier_rejected(self):
        for gyro, accel in [((.06, 0., 0.), (0., 0., 9.8)), ((0., 0., 0.), (0., 0., 12.))]:
            calibration = imu.StationaryCalibration(.2)
            for i in range(100):
                calibration.add(sample(i*64, gyro=gyro, accel=accel), 100+i*.0025, (True, 'ok'))
            self.assertIsNone(calibration.result)
            self.assertEqual(calibration.count, 0)


class EstimatorTests(unittest.TestCase):
    def make_calibrated(self):
        estimator = imu.ImuEstimator(.2, 'boot', 'session', warmup_s=0.)
        for i in range(82):
            t = 100+i*.0025
            estimator.update(sample(i*64, gyro=(0., .01, 0.), accel=(0., 9.8, 0.)), t, *states(t))
        self.assertTrue(estimator.snapshot(t)['bias_ready'])
        return estimator

    def test_raw_probe_valid_but_never_invents_yaw(self):
        estimator = imu.ImuEstimator(boot_id='boot')
        value = estimator.update(sample(0, gyro=(0., 0., 1.)), 100., *states(100.))
        self.assertTrue(value['raw_valid'])
        self.assertFalse(value['valid'])
        self.assertFalse(value['bias_ready'])
        self.assertIsNone(value['vertical_wz_rad_s'])
        self.assertEqual(value['yaw_rad'], 0.)

    def test_probe_recovers_disabled_reason_after_a_real_bad_sample(self):
        estimator = imu.ImuEstimator(boot_id='boot')
        estimator.update(sample(0), 100.)
        bad = estimator.update(sample(0), 100.001)
        self.assertEqual(bad['reason'], 'duplicate_device_timestamp')
        recovered = estimator.update(sample(64), 100.0025)
        self.assertTrue(recovered['raw_valid'])
        self.assertEqual(recovered['reason'], 'calibration_disabled')
        self.assertEqual(recovered['clock_reason'], 'clock_anchor')

    def test_rotated_imu_yaw_uses_up_projection_and_trapezoid(self):
        estimator = self.make_calibrated()
        for i in range(82, 482):
            t = 100+i*.0025
            value = estimator.update(sample(i*64, gyro=(.7, .21, .8), accel=(0., 9.8, 0.)), t)
        self.assertTrue(value['valid'])
        self.assertAlmostEqual(value['vertical_wz_rad_s'], .2)
        self.assertAlmostEqual(value['yaw_rad'], .2*(1.-.00125))
        self.assertEqual(value['gravity_down_unit_sensor'], [-0., -1., -0.])

    def test_gap_preserves_yaw_and_does_not_bridge_missing_motion(self):
        estimator = self.make_calibrated()
        a = estimator.update(sample(82*64, gyro=(0., 1.01, 0.)), 100.205)
        yaw = a['yaw_rad']
        b = estimator.update(sample(182*64, gyro=(0., 1.01, 0.)), 100.455)
        self.assertFalse(b['valid'])
        self.assertEqual(b['gap_count'], 1)
        self.assertEqual(b['yaw_rad'], yaw)
        c = estimator.update(sample(183*64, gyro=(0., 1.01, 0.)), 100.4575)
        self.assertTrue(c['valid'])
        self.assertEqual(c['reason'], 'yaw_anchor')
        self.assertEqual(c['yaw_rad'], yaw)
        d = estimator.update(sample(184*64, gyro=(0., 1.01, 0.)), 100.46)
        self.assertAlmostEqual(d['yaw_rad']-yaw, .0025)

    def test_integration_uses_device_delta_when_receive_time_is_clamped(self):
        estimator = self.make_calibrated()
        before = estimator.yaw_rad
        for j in range(1, 9):
            t = 100.2025+j*.0005
            value = estimator.update(sample((81+j)*64, gyro=(0., 1.01, 0.)), t)
            self.assertLessEqual(value['sample_time_s'], t)
        self.assertAlmostEqual(value['yaw_rad']-before, .0025*7.5)

    def test_duplicate_repeated_invalid_has_one_gap(self):
        estimator = self.make_calibrated()
        for i in range(4):
            value = estimator.update(sample(81*64), 100.205+i*.0025)
        self.assertFalse(value['valid'])
        self.assertEqual(value['gap_count'], 1)
        self.assertEqual(value['reason'], 'duplicate_device_timestamp')

    def test_stale_output_invalid_and_recovery_anchors(self):
        estimator = self.make_calibrated()
        value = estimator.snapshot(101.)
        self.assertFalse(value['valid'])
        self.assertEqual(value['reason'], 'imu_sample_stale')
        self.assertEqual(value['gap_count'], 1)
        self.assertEqual(estimator.snapshot(102.)['gap_count'], 1)

    def test_sensor_invalid_and_saturation_do_not_produce_yaw(self):
        estimator = self.make_calibrated()
        value = estimator.update(imu.parse_report(report(82*64, valid=False)), 100.205)
        self.assertFalse(value['valid'])
        self.assertEqual(value['reason'], 'imu_report_invalid')
        value = estimator.update(imu.parse_report(report(83*64, gyro=(32767, 0, 0))), 100.2075)
        self.assertFalse(value['valid'])
        self.assertEqual(value['reason'], 'imu_saturated_or_nonfinite')

    def test_no_control_or_ros_imports_or_subprocess(self):
        tree = ast.parse(Path(imu.__file__).read_text())
        imports = [n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
        imports += [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
        for forbidden in ('rclpy', 'can', 'subprocess', 'socket', 'social_session'):
            self.assertNotIn(forbidden, imports)

    def test_bounded_audit_rotates_without_discarding_calibration(self):
        with tempfile.TemporaryDirectory() as folder:
            audit = imu.AuditLog(Path(folder)/'audit', max_bytes=220)
            estimator = imu.ImuEstimator(boot_id='boot')
            for i in range(20):
                s = sample(i*64)
                value = estimator.update(s, 100+i*.0025)
                audit.append(s, value)
            audit.close()
            files = list(audit.folder.glob('raw_*.jsonl'))
            self.assertEqual(len(files), 4)
            for path in files:
                for line in path.read_text().splitlines():
                    self.assertEqual(len(json.loads(line)), len(audit.COLUMNS))


if __name__ == '__main__':
    unittest.main()
