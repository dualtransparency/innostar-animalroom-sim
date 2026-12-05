#!/usr/bin/env python3
"""Offline complementary wheel/gyro odometry; no hardware, clocks or files.

All three branches translate using wheel body-frame vx/vy. ``pure_gyro`` means
gyro heading with wheel translation, never acceleration-derived displacement.
IMU yaw must be unwrapped, bias-corrected integration of angular velocity
projected on the stationary specific-force up vector. That axis assumption is
provisional on a horizontal floor: its sign has not been physically verified,
and dynamic tilt is not compensated. None of these poses is ground truth.
"""
import copy
import math


IDENTITY_FIELDS = ('boot_id', 'session_id', 'calibration_id')


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _number(value, name):
    if not _finite(value):
        raise ValueError(name+' must be finite numeric')
    return float(value)


def _identity(record, source):
    result = {}
    for key in IDENTITY_FIELDS:
        value = record.get(key)
        if not isinstance(value, str) or not value:
            raise ValueError(source+' missing '+key)
        result[key] = value
    return result


def _pose():
    return dict(x_m=0., y_m=0., yaw_rad=0., path_m=0., wz_rad_s=0.)


def _integrate(previous, vx, vy, delta_yaw, dt, path_increment):
    # Exact constant-mean-body-twist SE(2) integration; world rotation uses the
    # start heading. This agrees with straight motion in the zero-yaw limit.
    if abs(delta_yaw) < 1e-6:
        sinc = 1.-delta_yaw**2/6.+delta_yaw**4/120.
        cosc = delta_yaw/2.-delta_yaw**3/24.+delta_yaw**5/720.
    else:
        sinc = math.sin(delta_yaw)/delta_yaw
        cosc = (1.-math.cos(delta_yaw))/delta_yaw
    dx, dy = dt*(sinc*vx-cosc*vy), dt*(cosc*vx+sinc*vy)
    c, s = math.cos(previous['yaw_rad']), math.sin(previous['yaw_rad'])
    result = dict(x_m=previous['x_m']+c*dx-s*dy,
                  y_m=previous['y_m']+s*dx+c*dy,
                  yaw_rad=previous['yaw_rad']+delta_yaw,
                  path_m=previous['path_m']+path_increment, wz_rad_s=delta_yaw/dt)
    if not all(_finite(value) for value in result.values()):
        raise ValueError('nonfinite_integrated_pose')
    return result


class WheelImuOdometry:
    """Integrate only fresh, matched, independently advancing source pairs.

    update(wheel_dict, imu_dict, now_s) returns a detached snapshot. The caller
    selects the nearest IMU observation; the core enforces <=max_skew_s. Both
    source integration timestamps must advance. A cached/partially new pair
    does not integrate or renew sample_time_s. A real gap breaks the chain;
    recovery's first good pair anchors without translating or rotating poses.

    alpha=exp(-wheel_dt/tau_s). Gyro delta predicts heading, then a wrapped
    angular error to the aligned cumulative wheel-yaw reference corrects it.
    Absolute source yaw origins never have to match. Poses remain unwrapped.
    """
    def __init__(self, *, tau_s=5., max_gap_s=.25, max_skew_s=.08):
        for key, value in (('tau_s', tau_s), ('max_gap_s', max_gap_s), ('max_skew_s', max_skew_s)):
            value = _number(value, key)
            if value <= 0:
                raise ValueError(key+' must be positive')
            setattr(self, key, value)
        self._poses = {key: _pose() for key in ('pure_wheel', 'pure_gyro', 'fused')}
        self._previous = self._identities = self._source_gaps = None
        self._wheel_reference = 0.
        self._gap_open = False
        self._recovery_after_s = None
        self._state = dict(valid=False, reason='not_initialized', updated=False,
                           sample_time_s=None, gap_count=0, coverage_complete=True,
                           alignment_epoch=0, vx_m_s=0., vy_m_s=0.,
                           matched_skew_s=None, source_sample_times_s=None,
                           alpha=None, tau_s=self.tau_s, source_ids=None,
                           provisional=True, estimate_is_ground_truth=False,
                           world_localized=False, yaw_sign_verified=False,
                           dynamic_tilt_compensated=False, horizontal_floor_only=True,
                           translation_source='wheel_feedback_vx_vy',
                           gyro_branch_uses_wheel_translation=True)

    def snapshot(self):
        result = copy.deepcopy(self._state)
        result.update(copy.deepcopy(self._poses['fused']))
        result.update(copy.deepcopy(self._poses))
        return result

    def invalidate(self, reason, now_s):
        _number(now_s, 'now_s')
        started = self._state['sample_time_s'] is not None
        if started and not self._gap_open:
            self._state['gap_count'] += 1
            # An old buffered pair from before this failure cannot be used as
            # the recovery anchor and then bridge the missing interval.
            self._recovery_after_s = max(now_s, *(self._state['source_sample_times_s'] or []))
        self._gap_open = True
        self._previous = None
        self._state.update(valid=False, reason=str(reason), updated=False,
                           vx_m_s=0., vy_m_s=0.)
        if started:
            self._state['coverage_complete'] = False
        for pose in self._poses.values():
            pose['wz_rad_s'] = 0.
        return self.snapshot()

    def update(self, wheel, imu, now_s):
        try:
            now = _number(now_s, 'now_s')
            if now < 0:
                raise ValueError('negative_time')
            if not isinstance(wheel, dict) or not isinstance(imu, dict):
                raise ValueError('missing_source')
            if imu.get('bias_ready') is not True:
                raise ValueError('imu_bias_not_ready')
            for name, source in (('wheel', wheel), ('imu', imu)):
                if source.get('valid') is not True:
                    raise ValueError(name+'_invalid:'+str(source.get('reason')))
            identities = dict(wheel=_identity(wheel, 'wheel'), imu=_identity(imu, 'imu'))
            if identities['wheel']['boot_id'] != identities['imu']['boot_id']:
                raise ValueError('source_boot_mismatch')
            times, publications, gaps = [], [], []
            for name, source in (('wheel', wheel), ('imu', imu)):
                stamp = _number(source.get('sample_time_s'), name+' sample_time_s')
                publication = _number(source.get('monotonic_s'), name+' monotonic_s')
                if (stamp < 0 or publication < stamp or not 0 <= now-stamp <= self.max_gap_s
                        or not 0 <= now-publication <= self.max_gap_s):
                    raise ValueError(name+'_stale_or_future_sample')
                count = source.get('gap_count')
                if not isinstance(count, int) or isinstance(count, bool) or count < 0:
                    raise ValueError(name+'_invalid_gap_count')
                times.append(stamp)
                publications.append(publication)
                gaps.append(count)
            skew = abs(times[0]-times[1])
            if skew > self.max_skew_s+1e-12:
                raise ValueError('source_time_mismatch')
            vx, vy = [_number(wheel.get(key), 'wheel '+key) for key in ('vx_m_s', 'vy_m_s')]
            wyaw = _number(wheel.get('yaw_rad'), 'wheel yaw_rad')
            gyaw = _number(imu.get('yaw_rad'), 'imu yaw_rad')
            _number(imu.get('vertical_wz_rad_s'), 'imu vertical_wz_rad_s')
            current = dict(times=times, publications=publications, vx=vx, vy=vy,
                           wheel_yaw=wyaw, gyro_yaw=gyaw)
            changed_identity = self._identities is not None and self._identities != identities
            changed_gap = self._source_gaps is not None and self._source_gaps != gaps
            self._identities, self._source_gaps = identities, gaps
            self._state['source_ids'] = copy.deepcopy(identities)
            if changed_identity or changed_gap:
                return self.invalidate('source_identity_changed' if changed_identity else 'source_gap_changed', now)
            previous = self._previous
            if previous is None:
                if self._recovery_after_s is not None and min(times) <= self._recovery_after_s:
                    return self.invalidate('waiting_for_post_gap_pair', now)
                self._previous = current
                self._wheel_reference = self._poses['fused']['yaw_rad']
                self._gap_open = False
                self._recovery_after_s = None
                self._state['alignment_epoch'] += 1
                self._state.update(valid=True, reason='anchored', updated=True, sample_time_s=times[0],
                                   source_sample_times_s=times, matched_skew_s=skew, alpha=None,
                                   vx_m_s=vx, vy_m_s=vy)
                return self.snapshot()
            deltas = [a-b for a, b in zip(times, previous['times'])]
            if (any(dt < 0 for dt in deltas)
                    or any(a < b for a, b in zip(publications, previous['publications']))):
                raise ValueError('source_time_reversed')
            if any(dt > self.max_gap_s+1e-12 for dt in deltas):
                raise ValueError('sample_gap')
            if any(dt == 0 for dt in deltas):
                if ((deltas[0] == 0 and (wyaw, vx, vy) !=
                     (previous['wheel_yaw'], previous['vx'], previous['vy']))
                        or (deltas[1] == 0 and gyaw != previous['gyro_yaw'])):
                    raise ValueError('changed_value_at_same_source_time')
                self._state.update(updated=False, reason='waiting_for_paired_samples')
                return self.snapshot()
            dt = deltas[0]
            dw, dg = wyaw-previous['wheel_yaw'], gyaw-previous['gyro_yaw']
            predicted = self._poses['fused']['yaw_rad']+dg
            wheel_reference = self._wheel_reference+dw
            if not all(_finite(value) for value in (dw, dg, predicted, wheel_reference)):
                raise ValueError('nonfinite_yaw_delta')
            alpha = math.exp(-dt/self.tau_s)
            error = math.remainder(wheel_reference-predicted, 2.*math.pi)
            fused_delta = dg+(1.-alpha)*error
            mean_vx, mean_vy = (previous['vx']+vx)/2., (previous['vy']+vy)/2.
            distance = dt*(math.hypot(previous['vx'], previous['vy'])+math.hypot(vx, vy))/2.
            poses = {key: _integrate(self._poses[key], mean_vx, mean_vy, delta, dt, distance)
                     for key, delta in (('pure_wheel', dw), ('pure_gyro', dg), ('fused', fused_delta))}
            self._poses, self._previous, self._wheel_reference = poses, current, wheel_reference
            self._gap_open = False
            self._state.update(valid=True, reason='integrated', updated=True,
                               sample_time_s=times[0], source_sample_times_s=times,
                               matched_skew_s=skew, alpha=alpha, vx_m_s=vx, vy_m_s=vy)
            return self.snapshot()
        except (ValueError, OverflowError, TypeError) as exc:
            return self.invalidate(str(exc), now_s if _finite(now_s) else 0.)
