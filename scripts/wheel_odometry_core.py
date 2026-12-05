#!/usr/bin/env python3
"""Feedback-only four-steer-wheel odometry; no ROS, CAN, files or clock I/O.

Body axes are x forward, y left, yaw counterclockwise. Every wheel array uses
FL, FR, RL, RR. Steering is the actual angle relative to its calibrated zero,
not the target angle. RPM and steering freshness must come from reception of
actual feedback, never the publication time of a cached ROS message.

The no-slip least-squares model is (u_i,v_i)=(vx-wz*y_i,vy+wz*x_i).
It cannot detect common-mode wheel slip, prove world position or calibrate wheel
circumference. A rejected interval permanently marks coverage incomplete until
a new WheelOdometry instance starts a new relative trajectory.
"""
from dataclasses import dataclass
import math
from numbers import Real


WHEEL_ORDER = ('front_left', 'front_right', 'rear_left', 'rear_right')
WHEEL_XY_M = ((.175, .175), (.175, -.175), (-.175, .175), (-.175, -.175))
WHEEL_PERIMETER_M = .647


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(f'{name} must be a finite real number')
    return float(value)


def _vector(values, length, name):
    try:
        result = tuple(values)
    except TypeError as exc:
        raise ValueError(f'{name} must have {length} values') from exc
    if len(result) != length:
        raise ValueError(f'{name} must have {length} values')
    return tuple(_number(v, name) for v in result)


def raw_rpm_to_wheel_m_s(raw_speed_0p1rpm, wheel_perimeter_m=WHEEL_PERIMETER_M):
    """Map raw [frontCH1,frontCH2,rearCH1,rearCH2] to signed FL/FR/RL/RR.

    606C:03 is signed 0.1 RPM; front CH1 is physically FR. These signs are from
    the recorded passive-forward-push test. Do NOT supply the already negated
    /all_wheel_rpm array here. No sub-RPM deadband or encoder-count scale is used.
    """
    raw = _vector(raw_speed_0p1rpm, 4, 'raw_speed_0p1rpm')
    perimeter = _number(wheel_perimeter_m, 'wheel_perimeter_m')
    if perimeter <= 0 or any(not -32768 <= v <= 32767 for v in raw):
        raise ValueError('invalid circumference or signed 16-bit raw RPM')
    scale = perimeter / 600.0
    return tuple(v * scale for v in (raw[1], -raw[0], -raw[2], -raw[3]))


@dataclass(frozen=True)
class TwistEstimate:
    vx_m_s: float
    vy_m_s: float
    wz_rad_s: float
    residual_rms_m_s: float
    residual_max_m_s: float
    residual_xy_m_s: tuple


def solve_twist(wheel_speed_m_s, steering_rad, wheel_xy_m=WHEEL_XY_M):
    """Unweighted eight-equation/three-unknown rigid-body velocity fit.

    RMS is sqrt(mean of four squared 2D residual norms), in m/s. Residuals
    compare observed wheel velocity to fitted rigid-body velocity, so wheel
    disagreement/lateral slip is exposed rather than averaged silently.
    """
    speeds = _vector(wheel_speed_m_s, 4, 'wheel_speed_m_s')
    angles = _vector(steering_rad, 4, 'steering_rad')
    try:
        xy = tuple(_vector(pair, 2, 'wheel_xy_m') for pair in wheel_xy_m)
    except TypeError as exc:
        raise ValueError('wheel_xy_m must contain four XY pairs') from exc
    if len(xy) != 4:
        raise ValueError('wheel_xy_m must contain four XY pairs')
    xbar = sum(p[0] for p in xy) / 4
    ybar = sum(p[1] for p in xy) / 4
    uv = tuple((s * math.cos(a), s * math.sin(a)) for s, a in zip(speeds, angles))
    ubar = sum(p[0] for p in uv) / 4
    vbar = sum(p[1] for p in uv) / 4
    radius2 = sum((x-xbar)**2 + (y-ybar)**2 for x, y in xy)
    if radius2 <= 1e-12 or not math.isfinite(radius2):
        raise ValueError('wheel geometry cannot resolve yaw')
    wz = sum(-(y-ybar)*(u-ubar) + (x-xbar)*(v-vbar)
             for (x, y), (u, v) in zip(xy, uv)) / radius2
    vx, vy = ubar + wz*ybar, vbar - wz*xbar
    # Remove only machine-scale cancellation, not a physical speed deadband.
    vx, vy, wz = (0.0 if abs(v) < 1e-14 else v for v in (vx, vy, wz))
    residuals = tuple((u-(vx-wz*y), v-(vy+wz*x))
                      for (x, y), (u, v) in zip(xy, uv))
    norms = tuple(math.hypot(*p) for p in residuals)
    result = TwistEstimate(vx, vy, wz, math.hypot(*norms)/2, max(norms), residuals)
    if not all(math.isfinite(v) for v in (vx, vy, wz, result.residual_rms_m_s)):
        raise ValueError('nonfinite kinematics result')
    return result


class WheelOdometry:
    """Integrate only adjacent, fresh, complete actual-feedback observations.

    Source timestamps are RPM FL/FR/RL/RR followed by steering FL/FR/RL/RR,
    all in the same monotonic clock as sample_time_s and now_s. The adapter
    should use min(RPM source timestamps) as sample_time_s. All four RPM source
    timestamps must advance before the next observation is integrated.

    Constant mean body twist is integrated using the SE(2) exponential. Path
    is the trapezoidal integral of body-center linear speed, NOT wheel travel.
    Invalid data never changes pose or extrapolates a previous twist. A gap
    breaks the integration chain; the next valid sample only anchors it.
    """
    def __init__(self, *, wheel_xy_m=WHEEL_XY_M, max_gap_s=.25, max_skew_s=.10,
                 max_wheel_speed_m_s=1., max_linear_speed_m_s=1.,
                 max_angular_speed_rad_s=3., max_residual_rms_m_s=.15,
                 max_wheel_accel_m_s2=12., max_steering_rate_rad_s=20.):
        self.wheel_xy_m = tuple(tuple(p) for p in wheel_xy_m)
        solve_twist((0.,)*4, (0.,)*4, self.wheel_xy_m)
        for name, value in locals().copy().items():
            if name.startswith('max_'):
                value = _number(value, name)
                if value <= 0:
                    raise ValueError(f'{name} must be positive')
                setattr(self, name, value)
        self._previous = None
        self._last_accepted_time = None
        self._last_source_times = None
        self._gap_open = False
        self._state = dict(sample_time_s=None, x_m=0., y_m=0., yaw_rad=0., path_m=0.,
                           vx_m_s=0., vy_m_s=0., wz_rad_s=0., valid=False,
                           reason='not_initialized', gap_count=0, coverage_complete=True,
                           residual_rms_m_s=None, residual_max_m_s=None,
                           wheel_speed_m_s=None, steering_rad=None)

    def snapshot(self):
        result = dict(self._state)
        for key in ('wheel_speed_m_s', 'steering_rad'):
            if result[key] is not None:
                result[key] = list(result[key])
        return result

    def invalidate(self, reason, now_s):
        """Break continuity once per consecutive invalid interval; preserve pose."""
        _number(now_s, 'now_s')
        if not self._gap_open:
            self._state['gap_count'] += 1
        self._gap_open = True
        self._previous = None
        self._state.update(valid=False, reason=str(reason), coverage_complete=False,
                           vx_m_s=0., vy_m_s=0., wz_rad_s=0.)
        return self.snapshot()

    def _waiting(self, reason):
        # Cached or partially refreshed RPM is not a new sample and cannot add
        # distance. Waiting within freshness limits does not itself make a gap.
        self._state.update(valid=False, reason=reason, vx_m_s=0., vy_m_s=0., wz_rad_s=0.)
        return self.snapshot()

    def update(self, sample_time_s, wheel_speed_m_s, steering_rad, source_times_s, now_s):
        try:
            now = _number(now_s, 'now_s')
            stamp = _number(sample_time_s, 'sample_time_s')
            speeds = _vector(wheel_speed_m_s, 4, 'wheel_speed_m_s')
            angles = _vector(steering_rad, 4, 'steering_rad')
            sources = _vector(source_times_s, 8, 'source_times_s')
            if stamp < 0 or now < 0 or any(t < 0 for t in sources):
                raise ValueError('negative_timestamp')
            if stamp > now or any(t > now for t in sources):
                raise ValueError('future_timestamp')
            if now-stamp > self.max_gap_s or any(now-t > self.max_gap_s for t in sources):
                raise ValueError('stale_feedback')
            if max(sources)-min(sources) > self.max_skew_s:
                raise ValueError('feedback_skew')
            if self._last_accepted_time is not None and stamp < self._last_accepted_time:
                raise ValueError('nonmonotonic_sample_time')
            if self._last_source_times is not None:
                if any(a < b for a, b in zip(sources, self._last_source_times)):
                    raise ValueError('nonmonotonic_source_time')
                if any(a == b for a, b in zip(sources[:4], self._last_source_times[:4])):
                    return self._waiting('waiting_for_new_rpm')
            if stamp == self._last_accepted_time:
                raise ValueError('duplicate_sample_time')
            if max(abs(s) for s in speeds) > self.max_wheel_speed_m_s:
                raise ValueError('wheel_speed_limit')
            estimate = solve_twist(speeds, angles, self.wheel_xy_m)
            if math.hypot(estimate.vx_m_s, estimate.vy_m_s) > self.max_linear_speed_m_s:
                raise ValueError('linear_speed_limit')
            if abs(estimate.wz_rad_s) > self.max_angular_speed_rad_s:
                raise ValueError('angular_speed_limit')
            if estimate.residual_rms_m_s > self.max_residual_rms_m_s:
                raise ValueError('wheel_consistency_residual')
            if self._previous is not None:
                previous = self._previous
                dt = stamp-previous['time']
                if dt > self.max_gap_s:
                    raise ValueError('sample_gap')
                if dt <= 0:
                    raise ValueError('nonmonotonic_sample_time')
                if any(abs(a-b) > self.max_wheel_accel_m_s2*dt + .002
                       for a, b in zip(speeds, previous['speeds'])):
                    raise ValueError('wheel_acceleration_jump')
                if any(abs(math.remainder(a-b, 2*math.pi)) > self.max_steering_rate_rad_s*dt + .002
                       for a, b in zip(angles, previous['angles'])):
                    raise ValueError('steering_angle_jump')
                prior = previous['estimate']
                vx = (prior.vx_m_s+estimate.vx_m_s)/2
                vy = (prior.vy_m_s+estimate.vy_m_s)/2
                wz = (prior.wz_rad_s+estimate.wz_rad_s)/2
                theta = wz*dt
                if abs(theta) < 1e-6:
                    sinc = 1-theta*theta/6+theta**4/120
                    cosc = theta/2-theta**3/24+theta**5/720
                else:
                    sinc, cosc = math.sin(theta)/theta, (1-math.cos(theta))/theta
                dx, dy = dt*(sinc*vx-cosc*vy), dt*(cosc*vx+sinc*vy)
                yaw = self._state['yaw_rad']
                self._state['x_m'] += math.cos(yaw)*dx-math.sin(yaw)*dy
                self._state['y_m'] += math.sin(yaw)*dx+math.cos(yaw)*dy
                self._state['yaw_rad'] += theta
                self._state['path_m'] += dt*(math.hypot(prior.vx_m_s, prior.vy_m_s)
                                            + math.hypot(estimate.vx_m_s, estimate.vy_m_s))/2
                reason = 'integrated'
            else:
                reason = 'anchored'
            self._previous = dict(time=stamp, speeds=speeds, angles=angles, estimate=estimate)
            self._last_accepted_time = stamp
            self._last_source_times = sources
            self._gap_open = False
            self._state.update(sample_time_s=stamp, vx_m_s=estimate.vx_m_s,
                               vy_m_s=estimate.vy_m_s, wz_rad_s=estimate.wz_rad_s,
                               residual_rms_m_s=estimate.residual_rms_m_s,
                               residual_max_m_s=estimate.residual_max_m_s,
                               wheel_speed_m_s=speeds, steering_rad=angles,
                               valid=True, reason=reason)
            return self.snapshot()
        except (ValueError, OverflowError, TypeError) as exc:
            # Bad now_s must still invalidate without passing NaN to JSON state.
            return self.invalidate(str(exc), 0.)
