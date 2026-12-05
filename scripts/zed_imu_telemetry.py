#!/usr/bin/env python3
"""ZED 2i HID telemetry and optional stationary-biased relative yaw observer.

No video, ROS, CAN or robot command interface. USB writes are restricted to
sensor-stream enable/disable and keepalive; neither reset command is used.
Raw sensors are not factory compensated. The static accelerometer measures
specific force UP, not the gravity vector DOWN. Projecting the corrected gyro
onto that axis estimates CCW yaw on a level floor; mounting/sign remain
unverified until compared against observed robot rotation.
"""
import argparse
from collections import deque
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import stat
import struct
import time
import uuid

from telemetry_common import BOOT_ID, write_json

SERIAL = '37220230'
HID_ID = '0003:00002B03:0000F881'
TICK_HZ = 25600
ACC_SCALE = 9.8189 * 8 / 32768
GYRO_SCALE = math.radians(1000 / 32768)
DEFAULT_OUTPUT = Path('/run/svtrobo-telemetry/zed_imu.json')
WHEEL_PATH = Path('/run/svtrobo-telemetry/wheel_odometry.json')
SOCIAL_PATH = Path('/run/svtrobo-control/svtrobo-social-input.json')
ROOT = Path(__file__).resolve().parents[1]


def norm(values):
    return math.sqrt(sum(v*v for v in values))


def parse_report(data):
    """Official packed RawData is 62 bytes, normally in a 64-byte HID report."""
    if len(data) not in (62, 64) or data[0] != 1:
        raise ValueError('invalid_report_length_or_id')
    if data[1] not in (0, 1):
        raise ValueError('invalid_imu_status')
    gyro = struct.unpack_from('<3h', data, 10)
    accel = struct.unpack_from('<3h', data, 16)
    return dict(raw_valid=data[1] == 0, device_ticks=struct.unpack_from('<Q', data, 2)[0],
                raw_gyro=list(gyro), raw_accel=list(accel),
                gyro_rad_s=[v*GYRO_SCALE for v in gyro],
                accel_m_s2=[v*ACC_SCALE for v in accel],
                imu_temperature_c=struct.unpack_from('<h', data, 28)[0]*.01,
                frame_sync=data[22], sync_capabilities=data[23],
                frame_sync_count=struct.unpack_from('<I', data, 24)[0],
                mag_status=data[30], magnetic_field_t=[v/16*1e-6 for v in struct.unpack_from('<3h', data, 31)],
                environment_status=data[47])


class DeviceClock:
    """Map integer MCU ticks to monotonic host time, never integrate across gaps."""
    def __init__(self, max_gap_s=.1, max_latency_s=.1):
        self.max_gap_s, self.max_latency_s = max_gap_s, max_latency_s
        self.last_ticks = self.last_host = self.anchor_ticks = self.anchor_host = None
        self.offset_minima = deque()
        self.offset_window_s = 2.

    def break_chain(self):
        self.anchor_ticks = self.anchor_host = None
        self.offset_minima.clear()

    def update(self, ticks, host_s):
        reason = None
        if not isinstance(ticks, int) or ticks < 0 or not math.isfinite(host_s):
            self.break_chain()
            return dict(valid=False, reason='invalid_timestamp', sample_time_s=None, dt_s=None)
        if self.last_ticks is not None:
            dt = (ticks-self.last_ticks)/TICK_HZ
            host_dt = host_s-self.last_host
            if dt == 0:
                reason = 'duplicate_device_timestamp'
            elif dt < 0:
                reason = 'device_timestamp_reversed'
            elif host_dt < 0:
                reason = 'host_timestamp_reversed'
            elif dt > self.max_gap_s or host_dt > self.max_gap_s:
                reason = 'sample_gap'
            elif dt-host_dt > .02:
                # An abrupt device jump is not a small oscillator-rate error.
                # Do not let timestamp-offset adaptation conceal missing data.
                reason = 'device_clock_interval_discontinuity'
        else:
            dt = None
        self.last_ticks, self.last_host = ticks, host_s
        if reason:
            self.break_chain()
            return dict(valid=False, reason=reason, sample_time_s=None, dt_s=dt)
        if self.anchor_ticks is None:
            self.anchor_ticks, self.anchor_host = ticks, host_s
            self.offset_minima.append((host_s, host_s))
            return dict(valid=True, reason='clock_anchor', sample_time_s=host_s,
                        device_mapped_time_s=host_s, unadjusted_device_time_s=host_s, dt_s=None)
        elapsed_device_s = (ticks-self.anchor_ticks)/TICK_HZ
        offset = host_s-elapsed_device_s
        # Sliding lower envelope of USB receive offsets. The nominal MCU tick
        # clock differs from this host by about 0.54% on the observed device;
        # a fixed first-packet offset falsely declares periodic future samples.
        # A short window also follows a slower MCU clock without treating a long
        # USB delay as current. Device/host gaps were checked BEFORE adaptation.
        while self.offset_minima and self.offset_minima[0][0] < host_s-self.offset_window_s:
            self.offset_minima.popleft()
        while self.offset_minima and self.offset_minima[-1][1] >= offset:
            self.offset_minima.pop()
        self.offset_minima.append((host_s, offset))
        sample_s = elapsed_device_s+self.offset_minima[0][1]
        lag = host_s-sample_s
        if not -1e-8 <= lag <= self.max_latency_s:
            self.break_chain()
            return dict(valid=False, reason='device_host_clock_diverged', sample_time_s=sample_s, dt_s=dt)
        # USB arrival is an upper bound on capture time. A small MCU/host clock
        # rate difference must not publish future timestamps. The minimum of
        # these two monotonic sequences stays monotonic. Yaw integration uses
        # the unmodified device delta, never this clamped cross-source stamp.
        return dict(valid=True, reason='clock_ok', sample_time_s=min(sample_s, host_s),
                    device_mapped_time_s=sample_s,
                    unadjusted_device_time_s=self.anchor_host+elapsed_device_s, dt_s=dt)


def stationary_gate(wheel, social, now_s, boot_id=BOOT_ID):
    """Calibration requires fresh, current-boot, independently observed stop."""
    try:
        for value in (wheel, social):
            if not isinstance(value, dict) or value.get('boot_id') != boot_id:
                return False, 'missing_or_wrong_boot_control_state'
            age = now_s-float(value['monotonic_s'])
            if not 0 <= age <= .25:
                return False, 'stale_control_state'
        if wheel.get('valid') is not True or wheel.get('online') is not True:
            return False, 'wheel_feedback_invalid'
        if not 0 <= now_s-float(wheel['sample_time_s']) <= .25:
            return False, 'wheel_sample_stale'
        velocity = [float(wheel[k]) for k in ('vx_m_s', 'vy_m_s', 'wz_rad_s')]
        if not all(math.isfinite(v) for v in velocity) or norm(velocity[:2]) > .003 or abs(velocity[2]) > .008:
            return False, 'wheels_moving'
        speeds = wheel.get('wheel_speed_m_s')
        if not isinstance(speeds, list) or len(speeds) != 4 or not all(math.isfinite(float(v)) and abs(float(v)) <= .003 for v in speeds):
            return False, 'individual_wheels_not_stopped'
        if social.get('active') is not False or social.get('awaiting_terminal'):
            return False, 'action_active'
        if social.get('armed') is not False or social.get('neutral') is not True:
            return False, 'operator_not_disarmed_and_neutral'
        command = social.get('sent_twist')
        if not isinstance(command, list) or len(command) != 3 or not all(math.isfinite(float(v)) and abs(float(v)) <= 1e-6 for v in command):
            return False, 'teleop_command_active'
    except (KeyError, TypeError, ValueError, OverflowError):
        return False, 'malformed_control_state'
    return True, 'stationary_verified'


def stationary_wheel_source(wheel):
    """Metadata required to avoid combining independent wheel observations."""
    source = tuple(wheel[k] for k in ('boot_id', 'session_id', 'calibration_id', 'gap_count'))
    if (not all(isinstance(x, str) and x for x in source[:3])
            or type(source[3]) is not int or source[3] < 0):
        raise ValueError('invalid wheel source identity')
    source_time = float(wheel['sample_time_s'])
    pose = tuple(float(wheel[k]) for k in ('x_m', 'y_m', 'yaw_rad', 'path_m'))
    if not all(math.isfinite(x) for x in pose+(source_time,)):
        raise ValueError('nonfinite wheel pose or timestamp')
    return source, source_time, pose


class StationaryCalibration:
    def __init__(self, duration_s=0):
        if not math.isfinite(duration_s) or duration_s < 0:
            raise ValueError('invalid calibration duration')
        self.duration_s = duration_s
        self.result = None
        self.resets = 0
        self.reset('calibration_disabled' if not duration_s else 'waiting_for_stationary')

    def reset(self, reason):
        if self.result is not None:
            return
        if getattr(self, 'count', 0):
            self.resets += 1
        self.count = 0
        self.start_s = self.last_s = None
        self.mean = [0.]*6
        self.m2 = [0.]*6
        self.temp_min = self.temp_max = self.temp_first = self.temp_last = None
        self.temp_sum = self.time_sum = self.time_square_sum = self.time_temp_sum = 0.
        self.reason = 'calibration_disabled' if not self.duration_s else reason

    def add(self, sample, sample_s, gate):
        if self.result is not None or not self.duration_s:
            return
        if not gate[0]:
            self.reset(gate[1])
            return
        values = sample['gyro_rad_s']+sample['accel_m_s2']
        temperature = sample.get('imu_temperature_c')
        if not isinstance(temperature, (int, float)) or not math.isfinite(temperature) or not -40 <= temperature <= 100:
            self.reset('temperature_unavailable')
            return
        if (not all(math.isfinite(v) for v in values) or norm(values[:3]) > .05
                or not 8.8 <= norm(values[3:]) <= 10.8):
            self.reset('imu_not_stationary')
            return
        if self.last_s is not None and not 0 < sample_s-self.last_s <= .1:
            self.reset('calibration_sample_gap')
        if self.start_s is None:
            self.start_s = sample_s
        self.last_s = sample_s
        self.count += 1
        elapsed = sample_s-self.start_s
        if self.temp_first is None:
            self.temp_first = self.temp_min = self.temp_max = temperature
        self.temp_last = temperature
        self.temp_min, self.temp_max = min(self.temp_min, temperature), max(self.temp_max, temperature)
        self.temp_sum += temperature
        self.time_sum += elapsed
        self.time_square_sum += elapsed*elapsed
        self.time_temp_sum += elapsed*temperature
        for i, value in enumerate(values):
            delta = value-self.mean[i]
            self.mean[i] += delta/self.count
            self.m2[i] += delta*(value-self.mean[i])
        self.reason = 'collecting_stationary'
        if elapsed < self.duration_s or self.count < self.duration_s*100:
            return
        temperature_slope = self.temperature_slope()
        if self.temp_max-self.temp_min > .35 or abs(temperature_slope) > .015:
            self.reset('waiting_for_temperature_stability')
            return
        std = [math.sqrt(max(0., v/max(1, self.count-1))) for v in self.m2]
        if max(std[:3]) > .006 or max(std[3:]) > .12 or norm(self.mean[:3]) > .035:
            self.reset('stationary_variance_or_bias_excessive')
            return
        g = norm(self.mean[3:])
        result = dict(serial=SERIAL, gyro_bias_rad_s=self.mean[:3],
                      up_unit_sensor=[v/g for v in self.mean[3:]],
                      mean_accel_m_s2=self.mean[3:], accel_norm_m_s2=g,
                      gyro_std_rad_s=std[:3], accel_std_m_s2=std[3:],
                      sample_count=self.count, duration_s=elapsed,
                      start_monotonic_s=self.start_s, end_monotonic_s=sample_s,
                      temperature_c=dict(first=self.temp_first, last=self.temp_last,
                                         minimum=self.temp_min, maximum=self.temp_max,
                                         mean=self.temp_sum/self.count, slope_c_s=temperature_slope),
                      method='stationary gyro mean; static specific force defines up',
                      yaw_sign_verified=False, mechanical_extrinsics_verified=False)
        result['calibration_id'] = hashlib.sha256(json.dumps(result, sort_keys=True).encode()).hexdigest()[:20]
        self.result = result
        self.reason = 'calibration_ready'

    def progress(self):
        return dict(enabled=bool(self.duration_s), target_s=self.duration_s,
                    elapsed_s=0. if self.start_s is None else self.last_s-self.start_s,
                    samples=self.count, resets=self.resets, reason=self.reason,
                    temperature_min_c=self.temp_min, temperature_max_c=self.temp_max,
                    temperature_slope_c_s=self.temperature_slope())

    def temperature_slope(self):
        denominator = self.count*self.time_square_sum-self.time_sum*self.time_sum
        return 0. if denominator <= 1e-12 else (self.count*self.time_temp_sum-self.time_sum*self.temp_sum)/denominator


class StationaryBiasMaintenance:
    """Bounded zero-rate updates under an explicit *assumed* stationary state.

    Wheel stop cannot prove world-frame rest (e.g. carrying or yaw-sliding the
    robot). No sensor-only classifier here can distinguish constant very slow
    external yaw from bias. Consequently updates require disarmed controls and
    multiple stability checks, are bounded/audited, and never zero the yaw.
    """
    def __init__(self, enabled=True, window_s=20., update_period_s=5., session_id='offline'):
        if not all(math.isfinite(v) and v > 0 for v in (window_s, update_period_s)):
            raise ValueError('maintenance durations must be positive and finite')
        self.enabled = bool(enabled)
        self.session_id = session_id
        self.window_s, self.update_period_s = window_s, update_period_s
        self.effective_bias = self.startup_bias = None
        self.revision = 0
        self.last_event = None
        self.last_update_s = None
        self.reset_count = 0
        self.source_identity = self.last_source_time = None
        self.reset('waiting_for_initial_calibration')

    def reset(self, reason):
        if getattr(self, 'samples', None):
            self.reset_count += 1
        self.samples = deque()
        self.reason = reason
        self.eligible = False
        self.wheel_anchor = None
        self.last_observation_s = None
        self.source_identity = self.last_source_time = None
        self.last_source_pose = None
        self.stats = None

    def initialize(self, calibrated):
        if self.effective_bias is None:
            self.startup_bias = list(calibrated['gyro_bias_rad_s'])
            self.effective_bias = list(self.startup_bias)

    def update(self, sample, t, wheel, social, gate, calibrated):
        self.initialize(calibrated)
        if not self.enabled:
            self.reset('maintenance_disabled')
            return
        if not gate[0]:
            self.reset(gate[1])
            return
        # Gate uses fresh independent observations, never sent commands alone.
        try:
            source, source_time, pose = stationary_wheel_source(wheel)
            if any(abs(float(v)) > .0005 for v in wheel['wheel_speed_m_s']) or abs(float(wheel['wz_rad_s'])) > .001:
                self.reset('wheel_micro_motion')
                return
        except (KeyError, TypeError, ValueError, OverflowError):
            self.reset('maintenance_source_metadata_missing')
            return
        if self.source_identity is not None and (source != self.source_identity or source_time < self.last_source_time):
            self.reset('maintenance_source_changed_or_reversed')
            self.source_identity, self.last_source_time = source, source_time
            return
        if (self.last_source_pose is not None and source_time == self.last_source_time
                and pose != self.last_source_pose):
            self.reset('maintenance_wheel_sample_mutated')
            return
        self.source_identity, self.last_source_time = source, source_time
        self.last_source_pose = pose
        if self.last_observation_s is not None and not 0 < t-self.last_observation_s <= .1:
            self.reset('maintenance_sample_gap')
        self.last_observation_s = t
        if self.wheel_anchor is None:
            self.wheel_anchor = pose
        if (math.hypot(pose[0]-self.wheel_anchor[0], pose[1]-self.wheel_anchor[1]) > .001
                or abs(pose[2]-self.wheel_anchor[2]) > .003
                or abs(pose[3]-self.wheel_anchor[3]) > .001):
            self.reset('wheel_pose_not_stationary')
            return
        gyro, accel = sample['gyro_rad_s'], sample['accel_m_s2']
        temp = sample.get('imu_temperature_c')
        accel_norm = norm(accel)
        residual = [x-b for x, b in zip(gyro, self.effective_bias)]
        up = calibrated['up_unit_sensor']
        if (not isinstance(temp, (int, float)) or not math.isfinite(temp) or not -40 <= temp <= 100
                or not 8.8 <= accel_norm <= 10.8):
            self.reset('maintenance_temperature_or_acceleration_invalid')
            return
        if norm(residual) > math.radians(2.):
            self.reset('angular_motion_observed')
            return
        if sum(x*y for x, y in zip(accel, up))/accel_norm < math.cos(math.radians(.75)):
            self.reset('acceleration_direction_changed')
            return
        self.samples.append((t, tuple(gyro), tuple(accel), temp))
        # Retain one observation immediately before the window boundary.
        while len(self.samples) > 1 and self.samples[1][0] <= t-self.window_s:
            self.samples.popleft()
        elapsed = t-self.samples[0][0]
        self.reason = 'collecting_disarmed_stationary_window'
        if elapsed < self.window_s or len(self.samples) < self.window_s*100:
            return
        if self.last_update_s is not None and t-self.last_update_s < self.update_period_s:
            return
        self.last_update_s = t
        count = len(self.samples)
        means = [sum(row[1][i] for row in self.samples)/count for i in range(3)]
        accel_means = [sum(row[2][i] for row in self.samples)/count for i in range(3)]
        gyro_std = [math.sqrt(sum((row[1][i]-means[i])**2 for row in self.samples)/count) for i in range(3)]
        accel_std = [math.sqrt(sum((row[2][i]-accel_means[i])**2 for row in self.samples)/count) for i in range(3)]
        temperatures = [row[3] for row in self.samples]
        tm = sum(row[0]-self.samples[0][0] for row in self.samples)/count
        temp_mean = sum(temperatures)/count
        denominator = sum((row[0]-self.samples[0][0]-tm)**2 for row in self.samples)
        temp_slope = sum((row[0]-self.samples[0][0]-tm)*(row[3]-temp_mean) for row in self.samples)/max(denominator, 1e-12)
        error = [x-b for x, b in zip(means, self.effective_bias)]
        self.stats = dict(samples=count, window_s=elapsed, mean_gyro_rad_s=means,
                          gyro_std_rad_s=gyro_std, accel_std_m_s2=accel_std,
                          temperature_mean_c=temp_mean, temperature_min_c=min(temperatures),
                          temperature_max_c=max(temperatures), temperature_slope_c_s=temp_slope,
                          mean_residual_rad_s=error)
        if max(gyro_std) > .0035 or max(accel_std) > .04:
            self.reset('maintenance_imu_variance_excessive')
            return
        if max(temperatures)-min(temperatures) > .35 or abs(temp_slope) > .015:
            self.reset('maintenance_temperature_unstable')
            return
        if norm(error) > math.radians(.35):
            self.reset('residual_rate_not_identifiable_as_small_bias')
            return
        self.eligible = True
        if norm(error) < math.radians(.003):
            self.reason = 'stationary_bias_within_update_deadband'
            return
        factor = min(.2, math.radians(.02)/norm(error))
        updated = [b+factor*e for b, e in zip(self.effective_bias, error)]
        if norm([b-a for b, a in zip(updated, self.startup_bias)]) > math.radians(.75):
            self.reset('maintenance_total_bias_adjustment_limit')
            return
        previous = list(self.effective_bias)
        self.effective_bias = updated
        self.revision += 1
        self.reason = 'stationary_bias_updated'
        self.last_event = dict(event_id=self.session_id+':stationary-bias-'+str(self.revision), bias_revision=self.revision,
                               monotonic_s=t, previous_bias_rad_s=previous, effective_bias_rad_s=list(updated),
                               step_rad_s=[b-a for a, b in zip(previous, updated)],
                               source_identity=list(source), statistics=self.stats,
                               temperature_c=temp, stationary_is_assumed=True,
                               yaw_reset=False, history_rewritten=False)

    def snapshot(self):
        elapsed = self.samples[-1][0]-self.samples[0][0] if self.samples else 0.
        return dict(enabled=self.enabled, eligible=self.eligible, reason=self.reason,
                    window_s=self.window_s, collected_s=elapsed, samples=len(self.samples),
                    reset_count=self.reset_count, bias_revision=self.revision,
                    effective_bias_rad_s=self.effective_bias, last_event=self.last_event,
                    statistics=self.stats, stationary_is_assumed=True,
                    update_period_s=self.update_period_s, maximum_step_deg_s=.02,
                    maximum_total_adjustment_deg_s=.75, maximum_window_residual_deg_s=.35,
                    identifiability_limit='Slow constant external yaw with zero wheel feedback cannot be fully distinguished from gyro bias.')


class ImuEstimator:
    def __init__(self, calibrate_s=0, boot_id=BOOT_ID, session_id=None, *, warmup_s=60., maintenance_enabled=True):
        if not isinstance(warmup_s, (int, float)) or not math.isfinite(warmup_s) or warmup_s < 0:
            raise ValueError('invalid warmup duration')
        self.boot_id = boot_id
        self.session_id = session_id or str(uuid.uuid4())
        self.clock = DeviceClock()
        self.calibration = StationaryCalibration(calibrate_s)
        self.maintenance = StationaryBiasMaintenance(maintenance_enabled, session_id=self.session_id)
        self.warmup_s = warmup_s
        self.first_sample_s = None
        self.calibration_source = self.calibration_source_time = None
        self.calibration_wheel_anchor = self.calibration_last_pose = None
        self.sequence = self.gap_count = 0
        self.yaw_rad = 0.
        self.yaw_startup_bias_rad = self.yaw_raw_rad = 0.
        self.previous = None
        self.had_valid = self.in_gap = False
        self.latest = {}
        self.reason = 'waiting_for_report'
        self.valid = self.raw_valid = False

    def reject(self, reason, now_s, break_clock=True):
        if self.had_valid and not self.in_gap:
            self.gap_count += 1
        self.in_gap = True
        self.previous = None
        self.valid = self.raw_valid = False
        self.reason = reason
        self.calibration.reset(reason)
        self.calibration_source = self.calibration_source_time = None
        self.calibration_wheel_anchor = self.calibration_last_pose = None
        self.maintenance.reset(reason)
        if break_clock:
            self.clock.break_chain()
        return self.snapshot(now_s)

    def update(self, sample, host_s, wheel=None, social=None):
        self.sequence += 1
        timing = self.clock.update(sample['device_ticks'], host_s)
        self.latest = dict(sample, host_receive_monotonic_s=host_s, **timing)
        if not sample['raw_valid']:
            return self.reject('imu_report_invalid', host_s)
        if not timing['valid']:
            return self.reject(timing['reason'], host_s, break_clock=False)
        if (not all(math.isfinite(v) for v in sample['gyro_rad_s']+sample['accel_m_s2'])
                or any(abs(v) >= 32760 for v in sample['raw_gyro']+sample['raw_accel'])):
            return self.reject('imu_saturated_or_nonfinite', host_s)
        self.raw_valid = True
        self.had_valid = True
        self.in_gap = False
        source_s = timing['sample_time_s']
        if self.first_sample_s is None:
            self.first_sample_s = source_s
        gate = stationary_gate(wheel, social, host_s, self.boot_id)
        if self.calibration.result is None:
            gate = self.calibration_source_gate(wheel, gate)
        if self.calibration.duration_s and source_s-self.first_sample_s < self.warmup_s:
            self.calibration.reset('warming_up')
        else:
            self.calibration.add(sample, source_s, gate)
        calibrated = self.calibration.result
        if calibrated is None:
            self.previous = None
            self.valid = False
            self.reason = self.calibration.reason
        else:
            self.maintenance.update(sample, source_s, wheel, social, gate, calibrated)
            up = calibrated['up_unit_sensor']
            raw_wz = sum(v*u for v, u in zip(sample['gyro_rad_s'], up))
            startup_wz = raw_wz-sum(b*u for b, u in zip(calibrated['gyro_bias_rad_s'], up))
            wz = raw_wz-sum(b*u for b, u in zip(self.maintenance.effective_bias, up))
            self.latest['vertical_wz_rad_s'] = wz
            self.latest['vertical_wz_raw_rad_s'] = raw_wz
            self.latest['vertical_wz_startup_bias_rad_s'] = startup_wz
            if self.previous is not None and timing['dt_s'] is not None:
                dt = timing['dt_s']
                if not 0 < dt <= .1:
                    return self.reject('integration_time_gap', host_s)
                self.yaw_rad += .5*(self.previous[1]+wz)*dt
                self.yaw_startup_bias_rad += .5*(self.previous[2]+startup_wz)*dt
                self.yaw_raw_rad += .5*(self.previous[3]+raw_wz)*dt
                self.reason = 'integrated'
            else:
                self.reason = 'yaw_anchor'
            self.previous = (source_s, wz, startup_wz, raw_wz)
            self.valid = True
        return self.snapshot(host_s)

    def calibration_source_gate(self, wheel, gate):
        """A startup window may not straddle a source reset or wheel movement."""
        if gate[0]:
            try:
                source, source_time, pose = stationary_wheel_source(wheel)
                if self.calibration_source is not None:
                    if source != self.calibration_source or source_time < self.calibration_source_time:
                        gate = False, 'calibration_source_changed_or_reversed'
                    elif source_time == self.calibration_source_time and pose != self.calibration_last_pose:
                        gate = False, 'calibration_wheel_sample_mutated'
                if (any(abs(float(v)) > .0005 for v in wheel['wheel_speed_m_s'])
                        or abs(float(wheel['wz_rad_s'])) > .001):
                    gate = False, 'calibration_wheel_micro_motion'
                anchor = self.calibration_wheel_anchor or pose
                if (math.hypot(pose[0]-anchor[0], pose[1]-anchor[1]) > .001
                        or abs(pose[2]-anchor[2]) > .003 or abs(pose[3]-anchor[3]) > .001):
                    gate = False, 'calibration_wheel_pose_not_stationary'
                if gate[0]:
                    self.calibration_source, self.calibration_source_time = source, source_time
                    self.calibration_wheel_anchor, self.calibration_last_pose = anchor, pose
            except (KeyError, TypeError, ValueError, OverflowError):
                gate = False, 'calibration_source_metadata_missing'
        if not gate[0]:
            self.calibration_source = self.calibration_source_time = None
            self.calibration_wheel_anchor = self.calibration_last_pose = None
        return gate

    def snapshot(self, now_s):
        result = self.calibration.result or {}
        source_s = self.latest.get('sample_time_s')
        age = None if source_s is None else now_s-source_s
        if source_s is not None and (age < -.02 or age > .1) and self.raw_valid:
            self.reject('imu_sample_stale', now_s)
        up = result.get('up_unit_sensor')
        return dict(schema_version=2, kind='zed_imu', boot_id=self.boot_id,
                    session_id=self.session_id, calibration_id=result.get('calibration_id'),
                    sequence=self.sequence, monotonic_s=now_s, monotonic_ns=round(now_s*1e9),
                    sample_time_s=source_s, sample_age_s=age,
                    device_mapped_time_s=self.latest.get('device_mapped_time_s'),
                    unadjusted_device_time_s=self.latest.get('unadjusted_device_time_s'),
                    device_dt_s=self.latest.get('dt_s'),
                    clock_valid=self.latest.get('valid', False), clock_reason=self.latest.get('reason'),
                    host_receive_monotonic_s=self.latest.get('host_receive_monotonic_s'),
                    device_ticks=self.latest.get('device_ticks'), device_tick_hz=TICK_HZ,
                    online=True, read_only=True, robot_commands=False,
                    sensor_control_writes=['stream_enable_disable', 'keepalive'],
                    valid=self.valid, raw_valid=self.raw_valid, reason=self.reason,
                    bias_ready=bool(result), gyro_bias_rad_s=self.maintenance.effective_bias,
                    startup_gyro_bias_rad_s=result.get('gyro_bias_rad_s'),
                    bias_revision=self.maintenance.revision,
                    bias_event_id=None if self.maintenance.last_event is None else self.maintenance.last_event['event_id'],
                    bias_maintenance=self.maintenance.snapshot(),
                    bias_model='bounded_disarmed_stationary_updates_v1',
                    calibration_identity_scope='startup reference; revisions evolve effective bias without yaw reset',
                    gravity_unit_sensor=up, up_unit_sensor=up,
                    gravity_down_unit_sensor=None if up is None else [-v for v in up],
                    gravity_unit_convention='static accelerometer specific force UP',
                    vertical_wz_rad_s=self.latest.get('vertical_wz_rad_s') if self.valid else None,
                    vertical_wz_raw_rad_s=self.latest.get('vertical_wz_raw_rad_s') if self.raw_valid else None,
                    vertical_wz_startup_bias_rad_s=self.latest.get('vertical_wz_startup_bias_rad_s') if self.valid else None,
                    yaw_rad=self.yaw_rad, gap_count=self.gap_count,
                    yaw_startup_bias_rad=self.yaw_startup_bias_rad, yaw_raw_rad=self.yaw_raw_rad,
                    coverage_complete=self.gap_count == 0,
                    gyro_rad_s=self.latest.get('gyro_rad_s'), accel_m_s2=self.latest.get('accel_m_s2'),
                    imu_temperature_c=self.latest.get('imu_temperature_c'),
                    calibration_progress=self.calibration.progress(),
                    warmup=dict(minimum_s=self.warmup_s,
                                elapsed_s=0. if self.first_sample_s is None else max(0., (source_s or self.first_sample_s)-self.first_sample_s),
                                remaining_s=self.warmup_s if self.first_sample_s is None else max(0., self.warmup_s-((source_s or self.first_sample_s)-self.first_sample_s))),
                    yaw_sign_verified=False, mechanical_extrinsics_verified=False,
                    orientation_available=False, world_localized=False,
                    estimate_scope='relative session yaw; level floor; mounting/sign not verified',
                    timestamp_source='MCU ticks mapped by 2s minimum USB receive offset; not video synced')


def find_device(sys_root=Path('/sys/class/hidraw'), dev_root=Path('/dev')):
    matches = []
    for path in sorted(Path(sys_root).glob('hidraw*')):
        try:
            fields = dict(line.split('=', 1) for line in (path/'device/uevent').read_text().splitlines() if '=' in line)
            if fields.get('HID_ID') == HID_ID and fields.get('HID_UNIQ') == SERIAL:
                matches.append(Path(dev_root)/path.name)
        except OSError:
            continue
    if len(matches) != 1:
        raise RuntimeError('Expected exactly one ZED 2i HID with serial '+SERIAL)
    return matches[0]


class HidCapture:
    """Restricted HID transport. No arbitrary feature command method is exposed."""
    def __init__(self):
        self.fd = self.lock_fd = None
        self.streaming = False
        self.device = None
        self.last_ping_s = None

    def open(self):
        self.lock_fd = os.open('/run/lock/svtrobo-zed-imu-'+SERIAL+'.lock',
                               os.O_CREAT | os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW, 0o660)
        fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.device = find_device()
        expected = self.device.stat()
        if not stat.S_ISCHR(expected.st_mode):
            raise RuntimeError('ZED HID path is not a character device')
        self.fd = os.open(self.device, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC | os.O_NOFOLLOW)
        opened = os.fstat(self.fd)
        if opened.st_rdev != expected.st_rdev or find_device() != self.device:
            raise RuntimeError('ZED HID changed while opening')
        self._stream(True)
        self.streaming = True
        self.last_ping_s = time.monotonic()

    def _stream(self, enable):
        fcntl.ioctl(self.fd, (3 << 30) | (2 << 16) | (0x48 << 8) | 6,
                    bytes([0x32, 1 if enable else 0]))

    def read(self, timeout_s=.01):
        now = time.monotonic()
        if now-self.last_ping_s >= 1.:
            fcntl.ioctl(self.fd, (3 << 30) | (2 << 16) | (0x48 << 8) | 6, bytes([0x21, 0xF2]))
            self.last_ping_s = now
        if not select.select([self.fd], [], [], timeout_s)[0]:
            return None
        try:
            data = os.read(self.fd, 64)
        except BlockingIOError:
            return None
        if not data:
            raise OSError('ZED HID disconnected')
        return data, time.monotonic()

    def close(self):
        try:
            if self.fd is not None and self.streaming:
                self._stream(False)
        finally:
            self.streaming = False
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            if self.lock_fd is not None:
                os.close(self.lock_fd)
                self.lock_fd = None


class AuditLog:
    """Bounded four-slot, 16 MiB/slot raw report audit; calibration is separate."""
    COLUMNS = ['sequence', 'device_ticks', 'host_monotonic_ns', 'sample_monotonic_ns',
               'raw_gyro', 'raw_accel', 'valid', 'reason', 'yaw_rad', 'vertical_wz_rad_s', 'gap_count',
               'raw_valid', 'clock_reason', 'imu_temperature_c',
               'vertical_wz_raw_rad_s', 'vertical_wz_startup_bias_rad_s',
               'yaw_startup_bias_rad', 'yaw_raw_rad', 'bias_revision', 'bias_event_id']

    def __init__(self, folder, max_bytes=16*1024*1024):
        self.folder, self.max_bytes = Path(folder), max_bytes
        self.folder.mkdir(parents=True, exist_ok=False)
        self.slot = self.size = 0
        self.stream = (self.folder/'raw_0.jsonl').open('w', buffering=65536)
        self.events = (self.folder/'bias_events.jsonl').open('w', buffering=1)
        self.last_event_id = None

    def append(self, sample, state):
        source = state.get('sample_time_s')
        row = [state['sequence'], sample.get('device_ticks'), state['monotonic_ns'],
               None if source is None else round(source*1e9), sample.get('raw_gyro'), sample.get('raw_accel'),
               state['valid'], state['reason'], state['yaw_rad'], state['vertical_wz_rad_s'], state['gap_count'],
               state['raw_valid'], state['clock_reason'], sample.get('imu_temperature_c'),
               state['vertical_wz_raw_rad_s'], state['vertical_wz_startup_bias_rad_s'],
               state['yaw_startup_bias_rad'], state['yaw_raw_rad'], state['bias_revision'],
               state['bias_event_id']]
        line = json.dumps(row, separators=(',', ':'), allow_nan=False)+'\n'
        if self.size+len(line) > self.max_bytes:
            self.stream.close()
            self.slot = (self.slot+1) % 4
            self.stream = (self.folder/f'raw_{self.slot}.jsonl').open('w', buffering=65536)
            self.size = 0
        self.stream.write(line)
        self.size += len(line)
        event = state['bias_maintenance']['last_event']
        if event and event['event_id'] != self.last_event_id:
            record = dict(event, boot_id=state['boot_id'], session_id=state['session_id'],
                          calibration_id=state['calibration_id'], sample_time_s=source,
                          device_ticks=sample.get('device_ticks'), sequence=state['sequence'],
                          yaw_rad=state['yaw_rad'], yaw_startup_bias_rad=state['yaw_startup_bias_rad'],
                          startup_gyro_bias_rad_s=state['startup_gyro_bias_rad_s'])
            self.events.write(json.dumps(record, separators=(',', ':'), allow_nan=False)+'\n')
            write_json(self.folder/'calibration_current.json', record)
            self.last_event_id = event['event_id']

    def close(self):
        self.stream.close()
        self.events.close()


def read_json(path):
    try:
        value = json.loads(Path(path).read_text())
        return value if isinstance(value, dict) else None
    except (OSError, ValueError):
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration-s', type=float, default=0., help='Zero runs until signalled')
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--log-root', type=Path, default=ROOT/'log/zed_imu')
    parser.add_argument('--calibrate-stationary-s', type=float, default=0.)
    parser.add_argument('--warmup-s', type=float, default=60.,
                        help='Minimum raw-sampling warmup before initial calibration; default 60 s')
    parser.add_argument('--no-bias-maintenance', action='store_true',
                        help='Keep the startup bias fixed; raw and startup-reference branches remain available')
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration_s) or args.duration_s < 0:
        parser.error('duration must be finite and nonnegative')
    if args.calibrate_stationary_s and not 5 <= args.calibrate_stationary_s <= 120:
        parser.error('stationary calibration must be 5..120 seconds, or zero to disable')
    if not math.isfinite(args.warmup_s) or not 0 <= args.warmup_s <= 600:
        parser.error('warmup must be finite and within 0..600 seconds')
    estimator = ImuEstimator(args.calibrate_stationary_s, warmup_s=args.warmup_s,
                             maintenance_enabled=not args.no_bias_maintenance)
    capture = HidCapture()
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    audit = AuditLog(args.log_root/(stamp+'_'+estimator.session_id[:8]))
    write_json(audit.folder/'metadata.json', dict(boot_id=BOOT_ID, session_id=estimator.session_id,
                serial=SERIAL, raw_columns=audit.COLUMNS, raw_ring_slots=4, slot_max_bytes=audit.max_bytes,
                raw_units='integer sensor counts; gyro rad/s per LSB='+str(GYRO_SCALE),
                acc_m_s2_per_lsb=ACC_SCALE, audit_schema_version=2,
                bias_model='bounded_disarmed_stationary_updates_v1',
                bias_event_file='bias_events.jsonl', temperature_model=None,
                stationary_is_assumed=True, yaw_history_rewritten=False,
                args={k: str(v) for k, v in vars(args).items()}))
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    start = time.monotonic()
    last_output = last_gate = last_flush = start-1.
    wheel = social = None
    calibration_saved = False
    failure = None
    try:
        capture.open()
        while running and (not args.duration_s or time.monotonic()-start < args.duration_s):
            now = time.monotonic()
            if now-last_gate >= .05:
                wheel, social = read_json(WHEEL_PATH), read_json(SOCIAL_PATH)
                last_gate = now
            received = capture.read()
            if received is not None:
                data, host_s = received
                try:
                    sample = parse_report(data)
                except ValueError as error:
                    sample = {}
                    estimator.sequence += 1
                    state = estimator.reject(str(error), host_s)
                else:
                    state = estimator.update(sample, host_s, wheel, social)
                audit.append(sample, state)
            now = time.monotonic()
            if now-last_output >= .05:
                state = estimator.snapshot(now)
                state.update(device=str(capture.device), serial=SERIAL, audit_directory=str(audit.folder),
                             host_timestamp_ns=time.time_ns())
                write_json(args.output, state)
                last_output = now
            if estimator.calibration.result and not calibration_saved:
                write_json(audit.folder/'calibration.json', dict(estimator.calibration.result,
                            boot_id=BOOT_ID, session_id=estimator.session_id))
                calibration_saved = True
            if now-last_flush >= 1.:
                audit.stream.flush()
                last_flush = now
    except Exception as error:
        failure = type(error).__name__+': '+str(error)
        raise
    finally:
        try:
            capture.close()
        finally:
            state = estimator.reject('observer_stopped' if failure is None else failure, time.monotonic())
            state.update(online=False, serial=SERIAL, audit_directory=str(audit.folder),
                         host_timestamp_ns=time.time_ns())
            write_json(args.output, state)
            write_json(audit.folder/'final_state.json', state)
            audit.close()


if __name__ == '__main__':
    main()
