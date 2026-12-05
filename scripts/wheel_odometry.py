#!/usr/bin/env python3
"""Receive-only wheel odometry and physical D-pad trial recording.

No command publisher, CAN transmitter, motor enable or parameter writer exists
in this process. Running the service never starts a chassis driver. The origin
is local to this process/session, not a globally localised map pose.
"""
import argparse
from contextlib import ExitStack
import copy
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import time
import uuid

import yaml
import social_session as ipc
from social_motion_profile import PROFILES
from telemetry_common import write_json
from wheel_odometry_core import WheelOdometry
from wheel_odometry_can import PassiveWheelFeedback
from odometry_trials import summarize_trial

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT/'src/svtrobo_swerve/config/wheel_odometry.json'
DEFAULT_PARAMS = ROOT/'src/svtrobo_swerve/config/params.yaml'
DEFAULT_OUTPUT = Path('/run/svtrobo-telemetry/wheel_odometry.json')
STOPPED = False


def stop(*_):
    global STOPPED
    STOPPED = True


def load_config(path=DEFAULT_CONFIG, params_path=DEFAULT_PARAMS):
    config = json.loads(Path(path).read_text())
    params = yaml.safe_load(Path(params_path).read_text())['/**']['ros__parameters']
    robot, wheel = params['robot'], params['wheel']
    # This adapter is qualified against the installed physical channel mapping.
    signs = [wheel[k+'_direction'] for k in ('fl', 'fr', 'rl', 'rr')]
    if signs != [1, -1, -1, -1]:
        raise ValueError('Control wheel directions changed; recheck physical feedback mapping')
    zeros = [float(robot[k+'_motor_start_angle']) for k in ('fl', 'fr', 'rl', 'rr')]
    scale, circumference = float(config['translation_scale']), float(robot['wheel_perimeter'])
    if not all(math.isfinite(v) for v in zeros+[scale, circumference]):
        raise ValueError('Nonfinite odometry calibration')
    if not .5 <= scale <= 1.5 or not .1 <= circumference <= 2.:
        raise ValueError('Odometry scale/circumference outside reviewable range')
    if config.get('distance_calibrated') and not config.get('calibration_evidence'):
        raise ValueError('Ground calibration claim requires evidence')
    if config.get('publish_tf') is not False:
        raise ValueError('TF publication is not enabled by this read-only first version')
    for name in ('frame_id', 'child_frame_id'):
        if not isinstance(config.get(name), str) or not config[name] or config[name].startswith('/'):
            raise ValueError('Invalid frame id')
    config.update(steering_zeros_rad=zeros, wheel_perimeter_m=circumference,
                  physical_wheel_order=['FL', 'FR', 'RL', 'RR'],
                  raw_speed_mapping=['front_CH2/10', '-front_CH1/10', '-rear_CH1/10', '-rear_CH2/10'],
                  driver_chassis_radius_m=robot['chassis_radius'])
    config['calibration_id'] = hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()[:20]
    return config


def scaled_snapshot(snapshot, scale):
    """Apply only the externally fitted translation model; yaw stays unfitted."""
    result = copy.deepcopy(snapshot)
    result['raw_estimate'] = {k: snapshot[k] for k in ('x_m', 'y_m', 'path_m', 'vx_m_s', 'vy_m_s')}
    for key in result['raw_estimate']:
        result[key] *= scale
    return result


def read_ipc(path):
    try:
        record = ipc.read(path)
        return record if isinstance(record, dict) and ipc.fresh(record) else None
    except (OSError, ValueError, TypeError, AttributeError):
        return None


def command_integral(records):
    """A separate reference only; never feeds the measured odometry or scale fit."""
    x = y = yaw = path = 0.
    valid = True
    for a, b in zip(records, records[1:]):
        dt = b['monotonic_s']-a['monotonic_s']
        if not 0 < dt <= .25:
            valid = False
            continue
        vx, vy, wz = [(u+v)/2 for u, v in zip(a['sent_twist'], b['sent_twist'])]
        theta = wz*dt
        sinc = 1. if abs(theta) < 1e-8 else math.sin(theta)/theta
        cosc = theta/2 if abs(theta) < 1e-8 else (1-math.cos(theta))/theta
        dx, dy = dt*(sinc*vx-cosc*vy), dt*(cosc*vx+sinc*vy)
        x, y = x+math.cos(yaw)*dx-math.sin(yaw)*dy, y+math.sin(yaw)*dx+math.cos(yaw)*dy
        yaw += theta
        path += math.hypot(vx, vy)*dt
    return dict(dx_m=x, dy_m=y, dyaw_rad=yaw, path_m=path, valid=valid and len(records) >= 2,
                source='F710 sent_twist integral; command reference, not ground truth')


class TrialRecorder:
    """Observe request transitions without modifying either control IPC file."""
    def __init__(self, log_root, config):
        self.log_root, self.config = Path(log_root), config
        self.seen, self.initialized = set(), False
        self.active = None
        self.last_trial = None

    def begin(self, request, sample):
        request_id, direction = request['request_id'], request['direction']
        # UUID validation also prevents a request value becoming a filesystem path.
        uuid.UUID(request_id)
        folder = self.log_root/(datetime.datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+direction+'_'+request_id[:8])
        folder.mkdir(parents=True, exist_ok=False)
        self.active = dict(request_id=request_id, direction=direction, folder=folder,
                           samples=[], commands=[], input_last_seen=time.monotonic(),
                           stream=(folder/'samples.jsonl').open('w', buffering=1))
        write_json(folder/'metadata.json', dict(request=request, config=self.config,
                    created_at=datetime.datetime.now().astimezone().isoformat(), read_only=True))
        self.append(sample)

    def append(self, sample):
        current = self.active
        if current is None:
            return
        # Invalid samples are retained, not silently removed from trial quality.
        samples = current['samples']
        keys = ('boot_id', 'session_id', 'calibration_id', 'sample_time_s', 'valid', 'reason',
                'gap_count', 'x_m', 'y_m', 'yaw_rad', 'path_m')
        token = tuple(sample.get(k) for k in keys)
        if samples:
            previous = samples[-1]
            if token == tuple(previous.get(k) for k in keys):
                return
        value = {k: copy.deepcopy(sample.get(k)) for k in (
            'boot_id', 'session_id', 'calibration_id', 'monotonic_s', 'sample_time_s',
            'x_m', 'y_m', 'yaw_rad', 'path_m', 'vx_m_s', 'vy_m_s', 'wz_rad_s',
            'valid', 'reason', 'gap_count', 'coverage_complete', 'residual_rms_m_s',
            'wheel_speed_m_s', 'steering_rad')}
        samples.append(value)
        current['stream'].write(json.dumps(dict(odom=value, feedback=sample.get('feedback')), allow_nan=False)+'\n')

    def finish(self, state=None, reason=None):
        if self.active is None:
            return
        current, self.active = self.active, None
        current['stream'].close()
        target = PROFILES[current['direction']]['base_target_m']
        result = summarize_trial(current['request_id'], current['direction'], target, current['samples'])
        result.update(config=self.config, commanded=command_integral(current['commands']),
                      control_completed=(state or {}).get('result', {}).get('completed') is True,
                      control_stop_confirmed=(state or {}).get('stop_confirmed') is True,
                      control_error=(state or {}).get('result', {}).get('error'), recorder_error=reason)
        if reason or not result['control_completed'] or not result['control_stop_confirmed']:
            result['quality']['valid'] = False
            result['quality']['reasons'].append(reason or 'control_action_not_completed_and_stopped')
        write_json(current['folder']/'commands.json', current['commands'])
        write_json(current['folder']/'trial.json', result)
        self.last_trial = dict(path=str(current['folder']/'trial.json'), request_id=current['request_id'],
                               direction=current['direction'], estimated=result.get('estimated'),
                               quality=result['quality'])
        print('ODOMETRY_TRIAL '+json.dumps(self.last_trial, ensure_ascii=False), flush=True)

    def observe(self, request, state, sample):
        if not self.initialized:
            # Starting the observer mid-action must never invent a missing start.
            # read_ipc returns None until a valid fresh input record is available.
            # Missing startup input is not evidence that the controller was idle.
            if not isinstance(request, dict):
                return
            if request and request.get('request_id'):
                self.seen.add(request['request_id'])
            self.initialized = True
        request_id = (request or {}).get('request_id')
        if request and request.get('active') is True and request_id and request_id not in self.seen:
            self.seen.add(request_id)
            if self.active:
                self.finish(reason='new_request_before_prior_terminal')
            if request.get('direction') in PROFILES:
                self.begin(request, sample)
        if not self.active:
            return
        self.append(sample)
        current = self.active
        if request_id == current['request_id']:
            current['input_last_seen'] = time.monotonic()
            values, stamp = request.get('sent_twist'), request.get('monotonic_s')
            if (isinstance(values, list) and len(values) == 3 and all(
                    isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)
                    and (not current['commands'] or stamp > current['commands'][-1]['monotonic_s'])):
                current['commands'].append(dict(monotonic_s=stamp, sent_twist=values))
        if (state and state.get('request_id') == current['request_id']
                and state.get('phase') in ('finished', 'aborted')):
            self.finish(state=state)
        elif time.monotonic()-current['input_last_seen'] > 2.:
            self.finish(reason='control_input_missing_or_changed')
        elif len(current['samples']) > 12000:
            self.finish(reason='trial_exceeded_recording_limit')


class RosOutput:
    def __init__(self, config):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        # The process owns SIGINT/SIGTERM and saves its stopped state before ROS
        # teardown. Do not let rclpy asynchronously close this context first.
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.ros, self.message, self.string = rclpy, Odometry, String
        self.node, self._closed = None, False
        try:
            self.node = rclpy.create_node('svtrobo_wheel_odometry')
            self.odom = self.node.create_publisher(Odometry, '/wheel/odometry', 10)
            self.status = self.node.create_publisher(String, '/svtrobo/odometry/status', 10)
        except BaseException:
            self.close()
            raise
        self.config = config

    def publish(self, sample):
        status = self.string()
        status.data = json.dumps(sample, allow_nan=False)
        self.status.publish(status)
        # Do not rebroadcast a frozen old pose as a new valid odometry sample.
        if not sample['valid']:
            return
        msg = self.message()
        age = max(0., time.monotonic()-sample['sample_time_s'])
        stamp_ns = self.node.get_clock().now().nanoseconds-int(age*1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.header.frame_id, msg.child_frame_id = self.config['frame_id'], self.config['child_frame_id']
        msg.pose.pose.position.x, msg.pose.pose.position.y = sample['x_m'], sample['y_m']
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(sample['yaw_rad']/2), math.cos(sample['yaw_rad']/2)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = sample['vx_m_s'], sample['vy_m_s']
        msg.twist.twist.angular.z = sample['wz_rad_s']
        # Conservative engineering placeholders, not calibrated uncertainty.
        for index in (14, 21, 28):
            msg.pose.covariance[index] = msg.twist.covariance[index] = 1e6
        for index in (0, 7, 35):
            msg.pose.covariance[index] = (1e3 if not sample['coverage_complete']
                                          else .01+.02*sample['path_m'])
            msg.twist.covariance[index] = .01+sample.get('residual_rms_m_s', 0.)**2
        self.odom.publish(msg)
        self.ros.spin_once(self.node, timeout_sec=0.)

    def close(self):
        if self._closed:
            return
        node, self.node = self.node, None
        try:
            if node is not None:
                node.destroy_node()
        finally:
            # This also tolerates a context already shut down by another path.
            self.ros.try_shutdown()
            self._closed = True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--params', type=Path, default=DEFAULT_PARAMS)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--log-root', type=Path, default=ROOT/'log/wheel_odometry')
    parser.add_argument('--ros', action='store_true')
    parser.add_argument('--describe', action='store_true', help='Print configuration without opening devices')
    parser.add_argument('--duration-s', type=float, default=0.)
    args = parser.parse_args(argv)
    config = load_config(args.config, args.params)
    if args.describe:
        print(json.dumps(config, ensure_ascii=False, indent=2))
        return
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    session_id = str(uuid.uuid4())
    args.log_root.mkdir(parents=True, exist_ok=True)
    lock = (args.log_root/'collector.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    core = WheelOdometry(wheel_xy_m=config['wheel_xy_m'], max_gap_s=config['freshness_s'],
                         max_skew_s=config['max_skew_s'])
    recorder = TrialRecorder(args.log_root, config)
    ros = None
    reader, last_speed_stamps, next_open, next_publish = None, None, 0., 0.
    started, sequence = time.monotonic(), 0
    try:
        ros = RosOutput(config) if args.ros else None
        while not STOPPED and (args.duration_s <= 0 or time.monotonic()-started < args.duration_s):
            tick = time.monotonic()
            feedback = dict(valid=False, reason='CAN unavailable')
            try:
                if reader is None and tick >= next_open:
                    reader = PassiveWheelFeedback(config['steering_zeros_rad'])
                    reader.open()
                    last_speed_stamps = None
                if reader is not None:
                    reader.poll()
                    feedback = reader.snapshot()
            except (OSError, RuntimeError, ValueError) as error:
                feedback = dict(valid=False, reason=str(error))
                if reader:
                    reader.close()
                reader, next_open = None, time.monotonic()+2.
            now = time.monotonic()
            if feedback['valid']:
                stamps = feedback['source_times_s'][:4]
                if last_speed_stamps is None or all(a > b for a, b in zip(stamps, last_speed_stamps)):
                    speed = [rpm*config['wheel_perimeter_m']/60.
                             for rpm in feedback['wheel_rpm']]
                    core.update(feedback['sample_time_s'], speed, feedback['steering_rad'],
                                source_times_s=feedback['source_times_s'], now_s=now)
                    last_speed_stamps = stamps
            elif core.snapshot()['sample_time_s'] is not None:
                core.invalidate(feedback['reason'], now_s=now)
            sample = scaled_snapshot(core.snapshot(), config['translation_scale'])
            if sample['sample_time_s'] is None:
                sample['reason'] = feedback['reason']
            sequence += 1
            sample.update(schema_version=1, kind='wheel_odometry', read_only=True,
                          boot_id=ipc.BOOT, session_id=session_id, calibration_id=config['calibration_id'],
                          sequence=sequence, monotonic_s=now, monotonic_ns=int(now*1e9),
                          online=feedback['valid'], host_timestamp_ns=time.time_ns(),
                          feedback=feedback, config=config, distance_calibrated=config['distance_calibrated'],
                          world_localized=False, covariance_calibrated=False, last_trial=recorder.last_trial)
            recorder.observe(read_ipc(ipc.INPUT), read_ipc(ipc.OUTPUT), sample)
            if now >= next_publish:
                write_json(args.output, sample)
                if ros:
                    ros.publish(sample)
                next_publish = now+.05
            time.sleep(max(0., .02-(time.monotonic()-tick)))
    finally:
        # Every acquired resource must be released even if saving the final
        # record, closing a reader, or destroying a ROS node raises.
        with ExitStack() as cleanup:
            cleanup.callback(lock.close)
            if ros:
                cleanup.callback(ros.close)
            if reader:
                cleanup.callback(reader.close)
            try:
                recorder.finish(reason='odometry_observer_stopped')
            finally:
                core.invalidate('odometry_observer_stopped', now_s=time.monotonic())
                sample = scaled_snapshot(core.snapshot(), config['translation_scale'])
                sample.update(read_only=True, boot_id=ipc.BOOT, session_id=session_id,
                              monotonic_s=time.monotonic(), calibration_id=config['calibration_id'],
                              last_trial=recorder.last_trial)
                write_json(args.output, sample)


if __name__ == '__main__':
    main()
