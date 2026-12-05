#!/usr/bin/env python3
"""Pure distance feedback for the four qualified social-motion translations.

No devices, clocks, files, ROS or robot command publishers. The caller supplies
fresh wheel odometry and publishes returned velocities. Every exception means
zero command, and permanently fails this controller instance. Reaching a goal
is based on wheel odometry, not external ground truth.
"""
import hashlib
import json
import math

from social_motion_profile import PROFILES


DEFAULT_CONFIG = dict(
    freshness_s=.15, accel_m_s2=.06, min_rpm=2, rpm_margin=.1,
    wheel_perimeter_m=.647, kp_s_inv=1.8, stop_trigger_m=.002,
    stop_prediction_s=.04, max_stop_prediction_m=.001, final_tolerance_m=.005,
    settle_speed_m_s=.003, settle_hold_s=.5, settle_timeout_s=1.8,
    max_lateral_m=.03, max_yaw_rad=.08, max_reverse_m=.015,
    max_overshoot_m=.015, path_margin_m=.08, max_path_m=.45,
    no_progress_timeout_s=1.5, progress_step_m=.002, max_extension_s=2.,
)


class DistanceControlError(RuntimeError):
    def __init__(self, reason, state=None):
        super().__init__(reason)
        self.reason = reason
        self.state = dict(state or {}, base_velocity=[0., 0., 0.], reached=False,
                          status='failed', phase='failed', reason=reason)


def _number(value):
    try:
        return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)
    except OverflowError:
        return False


def _config_hash(value):
    if not isinstance(value, dict):
        raise ValueError('missing odometry config')
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


class DistanceController:
    """One action, one stop; a stopped-short action never restarts or reverses.

    Optional target/speed limits only reduce the existing direction's envelope.
    The original cue interval and deadline stay unchanged; max_speed_m_s is a
    cap, not a requested speed that can increase a shortened profile's peak.
    """
    def __init__(self, direction, config=None, boot_id=None, *,
                 target_distance_m=None, max_speed_m_s=None):
        if direction not in PROFILES or not isinstance(boot_id, str) or not boot_id:
            raise DistanceControlError('invalid_direction_or_boot')
        self.config = dict(DEFAULT_CONFIG)
        if config is not None:
            if not isinstance(config, dict) or set(config)-set(DEFAULT_CONFIG):
                raise DistanceControlError('unknown_distance_config_keys')
            self.config.update(config)
        c = self.config
        if any(not _number(v) or v <= 0 for v in c.values()):
            raise DistanceControlError('invalid_distance_config_value')
        ceilings = dict(freshness_s=.15, accel_m_s2=.06, final_tolerance_m=.005,
                        stop_trigger_m=.003, max_stop_prediction_m=.001,
                        settle_speed_m_s=.003, settle_timeout_s=1.8,
                        max_lateral_m=.03, max_yaw_rad=.08, max_reverse_m=.015,
                        max_overshoot_m=.015, path_margin_m=.08, max_path_m=.45,
                        no_progress_timeout_s=1.5, max_extension_s=2.)
        if any(c[k] > limit+1e-12 for k, limit in ceilings.items()):
            raise DistanceControlError('distance_config_exceeds_qualified_limits')
        if (not isinstance(c['min_rpm'], int) or c['min_rpm'] < 2 or c['rpm_margin'] != .1
                or not .1 <= c['wheel_perimeter_m'] <= 2.
                or c['settle_hold_s'] < .5 or c['settle_hold_s'] >= c['settle_timeout_s']
                or c['progress_step_m'] > .005 or c['kp_s_inv'] > 3.):
            raise DistanceControlError('invalid_distance_quantization_or_settle_config')
        self.direction, self.boot_id = direction, boot_id
        self.profile = dict(PROFILES[direction])
        target = self.profile['base_target_m']
        original_distance = math.hypot(target[0], target[1])
        self.unit = (target[0]/original_distance, target[1]/original_distance)
        start, end = self.profile['base_interval']
        original_peak = original_distance*1.875/(end-start)
        if (target_distance_m is not None and
                (not _number(target_distance_m) or not 0 < target_distance_m <= original_distance)):
            raise DistanceControlError('invalid_target_distance_override')
        if (max_speed_m_s is not None and
                (not _number(max_speed_m_s) or not 0 < max_speed_m_s <= original_peak)):
            raise DistanceControlError('invalid_max_speed_override')
        self.target_m = original_distance if target_distance_m is None else float(target_distance_m)
        if target_distance_m is not None:
            self.profile['base_target_m'] = (self.unit[0]*self.target_m,
                                             self.unit[1]*self.target_m, target[2])
        self.start_s = start
        self.deadline_s = self.profile['duration']+c['max_extension_s']
        self.peak_m_s = self.target_m*1.875/(end-start)
        if max_speed_m_s is not None:
            self.peak_m_s = min(self.peak_m_s, float(max_speed_m_s))
        self.rpm_step_m_s = c['wheel_perimeter_m']/60.
        self.max_rpm = math.floor(self.peak_m_s/self.rpm_step_m_s-c['rpm_margin']+1e-10)
        self.min_speed_m_s = (c['min_rpm']+c['rpm_margin'])*self.rpm_step_m_s
        if self.max_rpm < c['min_rpm'] or self.target_m+c['path_margin_m'] > c['max_path_m']+1e-12:
            raise DistanceControlError('profile_exceeds_quantized_distance_envelope')
        self.anchor_pose = self.identity = self.odom_config_hash = None
        self.last = None
        self.last_now = self.last_profile_t = None
        self.profile_origin_now = None
        self.phase = 'unanchored'
        self.failure = None
        self.ramp_m_s = 0.
        self.command_rpm = 0
        self.stop_started_s = self.settle_started_s = None
        self.last_progress_s = None
        self.progress_checkpoint_m = self.best_progress_m = 0.
        self.last_result = None

    def _fail(self, reason):
        self.failure, self.phase = reason, 'failed'
        self.ramp_m_s, self.command_rpm = 0., 0
        raise DistanceControlError(reason, self.last_result)

    def _validate(self, odom, now_s):
        if self.failure:
            self._fail(self.failure)
        if not _number(now_s) or not isinstance(odom, dict):
            self._fail('invalid_clock_or_odometry')
        if odom.get('valid') is not True or odom.get('online') is not True:
            self._fail('odometry_invalid_or_offline')
        for key in ('x_m', 'y_m', 'yaw_rad', 'path_m', 'vx_m_s', 'vy_m_s', 'wz_rad_s',
                    'sample_time_s', 'monotonic_s'):
            if not _number(odom.get(key)):
                self._fail('missing_or_nonfinite_odometry_'+key)
        if odom['path_m'] < 0:
            self._fail('negative_odometry_path')
        if not isinstance(odom.get('gap_count'), int) or isinstance(odom['gap_count'], bool) or odom['gap_count'] < 0:
            self._fail('invalid_odometry_gap_counter')
        for key in ('sample_time_s', 'monotonic_s'):
            age = now_s-odom[key]
            if age < -1e-7 or age > self.config['freshness_s']:
                self._fail('stale_or_future_'+key)
        if odom['sample_time_s'] > odom['monotonic_s']+1e-7:
            self._fail('sample_later_than_publication')
        identity = tuple(odom.get(k) for k in ('boot_id', 'session_id', 'calibration_id'))
        if identity[0] != self.boot_id or not all(isinstance(v, str) and v for v in identity):
            self._fail('invalid_odometry_identity')
        try:
            config_hash = _config_hash(odom.get('config'))
            perimeter = odom['config']['wheel_perimeter_m']
            if not _number(perimeter) or abs(perimeter-self.config['wheel_perimeter_m']) > 1e-9:
                self._fail('wheel_perimeter_mismatch')
            config_id = odom['config'].get('calibration_id')
            if config_id is not None and config_id != identity[2]:
                self._fail('inconsistent_odometry_calibration_id')
        except (KeyError, TypeError, ValueError, OverflowError):
            self._fail('invalid_odometry_config')
        if self.identity is not None:
            if identity != self.identity or config_hash != self.odom_config_hash:
                self._fail('odometry_identity_or_config_changed')
            if odom['gap_count'] != self.anchor_pose['gap_count']:
                self._fail('odometry_gap_changed')
        fingerprint = tuple(odom[k] for k in ('x_m', 'y_m', 'yaw_rad', 'path_m', 'vx_m_s', 'vy_m_s', 'wz_rad_s'))
        if self.last is not None:
            if now_s < self.last_now or odom['sample_time_s'] < self.last['sample_time_s'] or odom['monotonic_s'] < self.last['monotonic_s']:
                self._fail('time_reversed')
            if now_s-self.last_now > self.config['freshness_s']:
                self._fail('controller_update_gap')
            if odom['sample_time_s'] == self.last['sample_time_s'] and fingerprint != self.last['fingerprint']:
                self._fail('same_stamp_changed_pose_or_twist')
            if odom['path_m'] < self.last['path_m']-1e-9:
                self._fail('path_reversed')
        return identity, config_hash, fingerprint

    def _remember(self, odom, now_s, fingerprint):
        self.last = dict(sample_time_s=odom['sample_time_s'], monotonic_s=odom['monotonic_s'],
                         path_m=odom['path_m'], fingerprint=fingerprint)
        self.last_now = now_s

    def _geometry(self, odom):
        a = self.anchor_pose
        dx, dy = odom['x_m']-a['x_m'], odom['y_m']-a['y_m']
        cosine, sine = math.cos(a['yaw_rad']), math.sin(a['yaw_rad'])
        bx, by = cosine*dx+sine*dy, -sine*dx+cosine*dy
        ux, uy = self.unit
        progress, lateral = ux*bx+uy*by, -uy*bx+ux*by
        yaw = odom['yaw_rad']-a['yaw_rad']
        vx = math.cos(yaw)*odom['vx_m_s']-math.sin(yaw)*odom['vy_m_s']
        vy = math.sin(yaw)*odom['vx_m_s']+math.cos(yaw)*odom['vy_m_s']
        return dict(progress_m=progress, remaining_m=self.target_m-progress,
                    lateral_m=lateral, yaw_error_rad=yaw,
                    path_m=odom['path_m']-a['path_m'], measured_forward_m_s=ux*vx+uy*vy)

    def _result(self, geometry, speed=0., reached=False, reason=None):
        # Keep the existing qualified cardinal body command: no steering/yaw
        # correction is introduced. Anchor-frame lateral/yaw deviations are
        # monitored and stop the action when outside the qualified envelope.
        result = dict(geometry, direction=self.direction, target_m=self.target_m,
                      base_velocity=[self.unit[0]*speed, self.unit[1]*speed, 0.],
                      reached=reached, phase=self.phase,
                      status='reached' if reached else 'running', reason=reason or self.phase,
                      speed_m_s=speed, command_rpm=self.command_rpm,
                      rpm_margin=self.config['rpm_margin'] if self.command_rpm else 0.,
                      peak_limit_m_s=self.peak_m_s, deadline_s=self.deadline_s,
                      measured_distance_source='wheel_odometry', ground_distance_verified=False,
                      stop_latched=self.stop_started_s is not None,
                      odometry_session_id=self.identity[1], odometry_calibration_id=self.identity[2],
                      odometry_config_hash=self.odom_config_hash)
        self.last_result = result
        return result

    def anchor(self, odom, now_s):
        if self.anchor_pose is not None:
            self._fail('controller_already_anchored')
        identity, config_hash, fingerprint = self._validate(odom, now_s)
        if math.hypot(odom['vx_m_s'], odom['vy_m_s']) > self.config['settle_speed_m_s'] or abs(odom['wz_rad_s']) > .01:
            self._fail('anchor_requires_stationary_odometry')
        self.identity, self.odom_config_hash = identity, config_hash
        self.anchor_pose = {k: odom[k] for k in ('x_m', 'y_m', 'yaw_rad', 'path_m', 'gap_count')}
        self._remember(odom, now_s, fingerprint)
        self.phase = 'cue'
        return self._result(self._geometry(odom))

    def update(self, odom, now_s, profile_t):
        if self.anchor_pose is None:
            self._fail('controller_not_anchored')
        identity, config_hash, fingerprint = self._validate(odom, now_s)
        if not _number(profile_t) or profile_t < 0:
            self._fail('invalid_profile_time')
        if self.last_profile_t is not None and profile_t < self.last_profile_t:
            self._fail('profile_time_reversed')
        if self.profile_origin_now is None and profile_t > 0:
            self.profile_origin_now = now_s-profile_t
        elif self.profile_origin_now is not None and abs((now_s-self.profile_origin_now)-profile_t) > self.config['freshness_s']:
            self._fail('profile_clock_disagreement')
        dt = now_s-self.last_now
        self.last_profile_t = profile_t
        self._remember(odom, now_s, fingerprint)
        g = self._geometry(odom)
        c = self.config
        progress = g['progress_m']
        self.best_progress_m = max(self.best_progress_m, progress)
        checks = [(abs(g['lateral_m']) > c['max_lateral_m'], 'lateral_limit'),
                  (abs(g['yaw_error_rad']) > c['max_yaw_rad'], 'yaw_limit'),
                  (progress < -c['max_reverse_m'] or self.best_progress_m-progress > c['max_reverse_m'], 'reverse_limit'),
                  (progress > self.target_m+c['max_overshoot_m'], 'overshoot_limit'),
                  (g['path_m'] > min(self.target_m+c['path_margin_m'], c['max_path_m']), 'path_limit')]
        for failed, reason in checks:
            if failed:
                self._fail(reason)
        if self.phase == 'reached':
            if abs(g['remaining_m']) > c['final_tolerance_m']:
                self._fail('reached_pose_drift')
            if math.hypot(odom['vx_m_s'], odom['vy_m_s']) > c['settle_speed_m_s']:
                self._fail('reached_motion_detected')
            self.command_rpm = 0
            return self._result(g, reached=True)
        if profile_t > self.deadline_s:
            self._fail('distance_deadline')
        if self.stop_started_s is not None:
            self.command_rpm = 0
            self.phase = 'settling'
            if math.hypot(odom['vx_m_s'], odom['vy_m_s']) <= c['settle_speed_m_s']:
                if self.settle_started_s is None:
                    self.settle_started_s = now_s
                if now_s-self.settle_started_s >= c['settle_hold_s']:
                    if abs(g['remaining_m']) > c['final_tolerance_m']:
                        self._fail('stopped_outside_distance_tolerance')
                    self.phase = 'reached'
                    return self._result(g, reached=True)
            else:
                self.settle_started_s = None
            if now_s-self.stop_started_s > c['settle_timeout_s']:
                self._fail('distance_settle_timeout')
            return self._result(g)
        if profile_t < self.start_s:
            self.phase, self.command_rpm = 'cue', 0
            return self._result(g)
        # Only a small measured-velocity tail prediction is permitted. A large
        # generic braking-distance model would stop short with this slow base.
        prediction = min(c['max_stop_prediction_m'], max(0., g['measured_forward_m_s'])*c['stop_prediction_s'])
        stop_threshold = c['stop_trigger_m']+prediction
        if g['remaining_m'] <= stop_threshold:
            self.stop_started_s = now_s
            self.phase, self.command_rpm, self.ramp_m_s = 'settling', 0, 0.
            return self._result(g, reason='distance_stop_latched')
        if self.last_progress_s is not None:
            if progress-self.progress_checkpoint_m >= c['progress_step_m']:
                self.progress_checkpoint_m, self.last_progress_s = progress, now_s
            elif now_s-self.last_progress_s > c['no_progress_timeout_s']:
                self._fail('distance_progress_timeout')
        desired = min(self.peak_m_s, max(self.min_speed_m_s, c['kp_s_inv']*g['remaining_m']))
        self.ramp_m_s = min(desired, self.ramp_m_s+c['accel_m_s2']*dt)
        rpm = min(self.max_rpm, math.floor(self.ramp_m_s/self.rpm_step_m_s-c['rpm_margin']+1e-10))
        if rpm < c['min_rpm']:
            self.phase, self.command_rpm = 'ramping', 0
            return self._result(g)
        self.command_rpm, self.phase = rpm, 'tracking'
        speed = (rpm+c['rpm_margin'])*self.rpm_step_m_s
        if self.last_progress_s is None:
            self.last_progress_s = now_s
            self.progress_checkpoint_m = progress
        return self._result(g, speed=speed)
