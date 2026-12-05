#!/usr/bin/env python3
"""Experimental wheel/IMU observation. Reads files; never commands hardware."""
import argparse
from collections import deque
from contextlib import ExitStack
import fcntl
import hashlib
import json
import math
from pathlib import Path
import signal
import time
import uuid

import social_session as ipc
from telemetry_common import write_json
from wheel_odometry import TrialRecorder, RosOutput, read_ipc
from wheel_imu_odometry_core import WheelImuOdometry

ROOT = Path(__file__).resolve().parents[1]
WHEEL = Path('/run/svtrobo-telemetry/wheel_odometry.json')
IMU = Path('/run/svtrobo-telemetry/zed_imu.json')
OUTPUT = Path('/run/svtrobo-telemetry/wheel_imu_odometry.json')


def read_json(path):
    try:
        result = json.loads(Path(path).read_text())
        return result if isinstance(result, dict) else None
    except (OSError, ValueError):
        return None


def finite_document(value):
    if isinstance(value, float):
        return math.isfinite(value)
    if isinstance(value, dict):
        return all(finite_document(v) for v in value.values())
    if isinstance(value, (tuple, list)):
        return all(finite_document(v) for v in value)
    return True


def safe_document(value):
    """Invalid diagnostic fields must never prevent publishing invalid state."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k:safe_document(v) for k,v in value.items()}
    if isinstance(value, (tuple, list)):
        return [safe_document(v) for v in value]
    return value


class ImuMatcher:
    def __init__(self):
        self.buffer = deque(maxlen=100)
        self.latest = None

    def select(self, wheel, imu, now_s=None):
        if not wheel or not imu or wheel.get('valid') is not True or imu.get('valid') is not True:
            self.buffer.clear()
            return imu, None
        if imu.get('bias_ready') is not True:
            self.buffer.clear()
            return imu, 'latest_imu_bias_not_ready'
        if not finite_document(wheel) or not finite_document(imu):
            self.buffer.clear()
            return imu, 'nonfinite_source_data'
        identity = tuple(imu.get(k) for k in ('boot_id','session_id','calibration_id'))
        stamp = imu.get('sample_time_s')
        if not isinstance(stamp, (int,float)) or isinstance(stamp,bool):
            self.buffer.clear()
            return imu, 'invalid_latest_imu_timestamp'
        if now_s is not None:
            publication = imu.get('monotonic_s')
            if (not isinstance(publication, (int,float)) or isinstance(publication,bool)
                    or not 0 <= stamp <= publication <= now_s
                    or now_s-stamp > .25 or now_s-publication > .25):
                self.buffer.clear()
                return imu, 'latest_imu_stale_or_future'
        previous = self.latest
        self.latest = imu
        if previous is not None:
            previous_identity = tuple(previous.get(k) for k in ('boot_id','session_id','calibration_id'))
            if identity != previous_identity or imu.get('gap_count') != previous.get('gap_count'):
                self.buffer.clear()
            elif stamp < previous['sample_time_s']:
                self.buffer.clear()
                return imu, 'latest_imu_time_reversed'
            elif stamp == previous['sample_time_s']:
                fields = ('yaw_rad','vertical_wz_rad_s','bias_ready','gyro_bias_rad_s',
                          'gravity_unit_sensor','valid','gap_count')
                if any(imu.get(k) != previous.get(k) for k in fields):
                    self.buffer.clear()
                    return imu, 'latest_imu_changed_at_same_time'
        # Always replace an equal-time record with the latest complete state.
        if self.buffer and self.buffer[-1].get('sample_time_s') == stamp:
            self.buffer[-1] = imu
        else:
            self.buffer.append(imu)
        wheel_stamp = wheel.get('sample_time_s')
        if not isinstance(wheel_stamp,(int,float)) or not math.isfinite(wheel_stamp):
            return imu, None
        return min(self.buffer, key=lambda r:abs(r['sample_time_s']-wheel_stamp)), None


def calibration_config(wheel, imu, tau_s):
    config = dict(model='wheel_translation_gyro_wheel_complementary_yaw', tau_s=tau_s,
                  wheel_calibration_id=(wheel or {}).get('calibration_id'),
                  imu_calibration_id=(imu or {}).get('calibration_id'),
                  frame_id='odom_wheel_imu', child_frame_id='base_link', publish_tf=False,
                  provisional=True, translation_source='wheel_feedback_only',
                  independent_translation_measurement=False, yaw_sign_verified=False,
                  use_limit='Short level-floor comparisons; mechanical IMU extrinsic unverified')
    config['calibration_id'] = hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()[:20]
    return config


class RosFusionOutput(RosOutput):
    """Reuse message formatting, with separate topics and a separate origin."""
    def __init__(self, config):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.ros, self.message, self.string = rclpy, Odometry, String
        self.node, self._closed = None, False
        try:
            self.node = rclpy.create_node('svtrobo_wheel_imu_odometry')
            self.odom = self.node.create_publisher(Odometry, '/wheel_imu/odometry', 10)
            self.status = self.node.create_publisher(String, '/svtrobo/odometry/fusion_status', 10)
        except BaseException:
            self.close()
            raise
        self.config = config


def run(args):
    stopped = [False]
    def stop(*_):
        stopped[0] = True
    args.log_root.mkdir(parents=True, exist_ok=True)
    lock = (args.log_root/'collector.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    core = WheelImuOdometry(tau_s=args.tau_s, max_gap_s=.25, max_skew_s=.08)
    session_id = str(uuid.uuid4())
    config = calibration_config(None, None, args.tau_s)
    recorder = TrialRecorder(args.log_root, config)
    ros = None
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    matcher = ImuMatcher()
    start, next_publish, sequence, last_sample = time.monotonic(), 0., 0, None
    try:
        ros = RosFusionOutput(config) if args.ros else None
        while not stopped[0] and (not args.duration_s or time.monotonic()-start < args.duration_s):
            tick = time.monotonic()
            wheel, imu = read_json(args.wheel), read_json(args.imu)
            now = time.monotonic()
            selected_imu, pairing_error = matcher.select(wheel, imu, now_s=now)
            if pairing_error or not finite_document(wheel) or not finite_document(imu):
                core.invalidate(pairing_error or 'nonfinite_source_data', now_s=now)
                snapshot = core.snapshot()
            elif not wheel or not selected_imu:
                core.invalidate('source_file_unavailable', now_s=now)
                snapshot = core.snapshot()
            elif wheel.get('boot_id') != ipc.BOOT or selected_imu.get('boot_id') != ipc.BOOT:
                core.invalidate('source_not_current_boot', now_s=now)
                snapshot = core.snapshot()
            else:
                snapshot = core.update(wheel, selected_imu, now_s=now)
            config = calibration_config(wheel, selected_imu, args.tau_s)
            recorder.config = config
            if ros:
                ros.config = config
            sequence += 1
            snapshot.update(schema_version=1, kind='wheel_imu_odometry', read_only=True,
                            boot_id=ipc.BOOT, session_id=session_id, calibration_id=config['calibration_id'],
                            sequence=sequence, monotonic_s=now, monotonic_ns=int(now*1e9),
                            host_timestamp_ns=time.time_ns(), online=snapshot.get('valid', False),
                            config=config, distance_calibrated=(wheel or {}).get('distance_calibrated', False),
                            covariance_calibrated=False, yaw_sign_verified=False, last_trial=recorder.last_trial,
                            residual_rms_m_s=(wheel or {}).get('residual_rms_m_s', 0.),
                            wheel_speed_m_s=(wheel or {}).get('wheel_speed_m_s'),
                            steering_rad=(wheel or {}).get('steering_rad'),
                            feedback=dict(wheel={k:(wheel or {}).get(k) for k in
                                ('session_id','calibration_id','sample_time_s','valid','gap_count','x_m','y_m',
                                 'yaw_rad','path_m','vx_m_s','vy_m_s','wz_rad_s')},
                                imu={k:(selected_imu or {}).get(k) for k in
                                ('session_id','calibration_id','sample_time_s','valid','bias_ready','gap_count',
                                 'yaw_rad','vertical_wz_rad_s','gyro_bias_rad_s','gravity_unit_sensor',
                                 'up_unit_sensor','gravity_down_unit_sensor','device_ticks',
                                 'raw_valid','reason','bias_revision','bias_event_id','startup_gyro_bias_rad_s',
                                 'vertical_wz_raw_rad_s','vertical_wz_startup_bias_rad_s',
                                 'yaw_startup_bias_rad','bias_maintenance')},
                                pure_wheel=snapshot.get('pure_wheel'), pure_gyro=snapshot.get('pure_gyro')))
            snapshot = safe_document(snapshot)
            recorder.observe(read_ipc(ipc.INPUT), read_ipc(ipc.OUTPUT), snapshot)
            last_sample = snapshot
            if now >= next_publish:
                snapshot['last_trial'] = recorder.last_trial
                write_json(args.output, snapshot)
                if ros:
                    ros.publish(snapshot)
                next_publish = now+.05
            time.sleep(max(0., .02-(time.monotonic()-tick)))
    finally:
        with ExitStack() as cleanup:
            cleanup.callback(lock.close)
            if ros:
                cleanup.callback(ros.close)
            try:
                recorder.finish(reason='fusion_observer_stopped')
            finally:
                core.invalidate('fusion_observer_stopped', now_s=time.monotonic())
                final = dict(last_sample or {})
                final.update(core.snapshot())
                final.update(valid=False, online=False, reason='fusion_observer_stopped',
                             monotonic_s=time.monotonic(), monotonic_ns=time.monotonic_ns(), last_trial=recorder.last_trial)
                write_json(args.output, safe_document(final))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--wheel', type=Path, default=WHEEL)
    parser.add_argument('--imu', type=Path, default=IMU)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    parser.add_argument('--log-root', type=Path, default=ROOT/'log/wheel_imu_odometry')
    parser.add_argument('--tau-s', type=float, default=5.)
    parser.add_argument('--duration-s', type=float, default=0.)
    parser.add_argument('--ros', action='store_true')
    args = parser.parse_args(argv)
    if not math.isfinite(args.tau_s) or args.tau_s <= 0 or not math.isfinite(args.duration_s) or args.duration_s < 0:
        parser.error('Invalid time constant/duration')
    run(args)


if __name__ == '__main__':
    main()
