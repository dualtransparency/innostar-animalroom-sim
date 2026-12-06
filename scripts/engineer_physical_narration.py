"""Read-only trip narration from already validated UI status/odometry snapshots.

No device acquisition, control clients or file access. Distances remain local
odometry estimates, never ground truth or planned-route lengths.
"""
import math
import time


def _dict(value):
    return value if isinstance(value, dict) else {}


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _identity(value):
    return isinstance(value, str) and 0 < len(value) <= 160


class PhysicalNarrator:
    """Observe an existing motion view and OdometryTrail.summary().

    A trip baseline must be observed while the request is preparing. Attaching
    during movement provides current status, but cannot claim a whole-trip
    distance. Any discontinuity invalidates that trip until a new request.
    """
    def __init__(self, *, clock=time.monotonic, boot_id=None):
        self.clock, self.boot_id = clock, boot_id
        self._run_id = ''
        self._baseline = self._last_sample = None
        self._complete = False
        self._running_seen = self._summary_sent = False
        self._previous_clock = self._state_stamp = None
        self._reported_at = 0.
        self._reported_distance = 0.
        self._last_spoken_at = 0.
        self._comment_due_at = math.inf
        self._comment_index = 0
        self._details = dict(source='physical', state='unknown', stage='',
            distance_m=None, distance_complete=False, available=False, age_s=None,
            updated_monotonic_s=None, run_id='', progress=None, reason='no_observation')

    def _sample(self, odom, now):
        odom = _dict(odom)
        row = _dict(odom.get('current'))
        identity = _dict(row.get('identity'))
        if (odom.get('valid') is not True or odom.get('source') not in
                ('wheel_odometry', 'wheel_imu_odometry') or
                not all(_identity(identity.get(k)) for k in ('boot_id', 'session_id', 'calibration_id')) or
                not _identity(self.boot_id) or identity.get('boot_id') != self.boot_id):
            return None
        stamp, receipt = row.get('sample_time_s'), row.get('source_stamp_ns')
        if (not _finite(stamp) or not _finite(receipt) or
                not 0 <= now-stamp <= .5 or not 0 <= now-receipt/1e9 <= .5):
            return None
        path, x, y = (row.get(k) for k in ('path_m', 'x_m', 'y_m'))
        vx, vy = row.get('vx_m_s'), row.get('vy_m_s')
        if (not all(_finite(v) for v in (path, x, y, vx, vy)) or path < 0 or
                math.hypot(vx, vy) > 2. or not _finite(odom.get('path_m')) or
                abs(path-odom['path_m']) > 1e-9 or
                not _identity(row.get('frame')) or not _identity(row.get('child_frame')) or
                type(row.get('gap_count')) is not int or row['gap_count'] < 0 or
                type(row.get('coverage_complete')) is not bool or
                type(odom.get('gap_count')) is not int or odom['gap_count'] < 0):
            return None
        return dict(stamp=stamp, receipt=receipt/1e9, path=path, point=(x, y),
            speed=math.hypot(vx, vy), identity=(odom['source'],
                *(identity[k] for k in ('boot_id', 'session_id', 'calibration_id')),
                row['frame'], row['child_frame']),
            gaps=(row['gap_count'], row['coverage_complete'], odom['gap_count']))

    @staticmethod
    def _continuous(previous, current):
        if previous['identity'] != current['identity'] or previous['gaps'] != current['gaps']:
            return False
        dt = current['stamp']-previous['stamp']
        delta = current['path']-previous['path']
        chord = math.dist(previous['point'], current['point'])
        if not 0 <= dt <= 1. or delta < -1e-9:
            return False
        if dt == 0:
            return delta == 0 and chord == 0 and current['speed'] == previous['speed']
        return delta <= 2.*dt+1e-6 and chord <= 2.*dt+1e-6

    def observe(self, view, odom):
        now = self.clock()
        view, state = _dict(view), _dict(_dict(view).get('state'))
        stamp = state.get('monotonic_s')
        clock_reversed = (not _finite(now) or self._previous_clock is not None and now < self._previous_clock)
        self._previous_clock = now
        fresh = (not clock_reversed and view.get('connected') is True and
            _identity(self.boot_id) and state.get('boot_id') == self.boot_id and
            _finite(stamp) and 0 <= now-stamp <= .5)
        if not fresh:
            self._complete = False
            self._details.update(available=False, distance_m=None, distance_complete=False,
                reason='control_unavailable', updated_monotonic_s=now)
            return []
        identity = tuple(state.get(k) for k in ('boot_id', 'session_id', 'request_id'))
        has_request = all(_identity(value) for value in identity)
        run_id = ':'.join(identity) if has_request else ''
        phase, stage = state.get('phase', 'unknown'), state.get('stage', '')
        sample = self._sample(odom, now)
        changed = run_id != self._run_id
        if changed:
            self._run_id = run_id
            self._baseline = sample if has_request and phase == 'preparing' else None
            self._complete = self._baseline is not None
            self._last_sample = sample
            self._running_seen = self._summary_sent = False
            self._reported_at, self._reported_distance = now, 0.
            self._last_spoken_at, self._comment_due_at = now, now+35.
            self._comment_index = 0
            self._state_stamp = stamp
        else:
            if self._state_stamp is not None and stamp < self._state_stamp:
                self._complete = False
            if (sample is None or self._last_sample is None or
                    not self._continuous(self._last_sample, sample)):
                self._complete = False
            self._last_sample = sample
            self._state_stamp = stamp
        if phase in ('running', 'executing'):
            self._running_seen = True
        distance = sample['path']-self._baseline['path'] if self._complete and sample else None
        if distance is not None and distance < -1e-9:
            self._complete, distance = False, None
        control = _dict(state.get('tracking')) or _dict(state.get('distance_control'))
        done, remaining = control.get('progress_m'), control.get('remaining_m')
        progress = (done/(done+remaining) if control.get('valid') is not False and
            all(_finite(v) and v >= 0 for v in (done, remaining)) and done+remaining > 0 else None)
        fault = bool(state.get('fault_latched')) or stage == 'cleanup_fault'
        self._details = dict(source='physical', state='failed' if fault else phase,
            stage='' if fault else stage,
            distance_m=max(0., distance) if distance is not None else None,
            distance_complete=self._complete, available=True,
            age_s=max(now-stamp, now-sample['stamp'], now-sample['receipt']) if sample else now-stamp,
            updated_monotonic_s=now, run_id=run_id, progress=None if fault else progress,
            reason='execution_fault' if fault else 'ok' if self._complete else 'trip_distance_unavailable')
        events = []
        moving = (phase in ('running', 'executing') and
            stage in ('executing_segment', 'base_only_continuing') and
            not fault and state.get('stop_confirmed') is not True and
            sample is not None and sample['speed'] > .005)
        if (self._complete and moving and now-self._reported_at >= 20. and
                now-self._last_spoken_at >= 10. and
                distance-self._reported_distance >= .25):
            events.append(self._event('journey_progress'))
            self._reported_at, self._reported_distance = now, distance
            self._last_spoken_at = now
        if (has_request and moving and now >= self._comment_due_at and
                now-self._last_spoken_at >= 10.):
            event = self._event('walking_comment')
            event['details']['variant'] = ('continuing', 'monitoring')[self._comment_index % 2]
            events.append(event)
            self._comment_index += 1
            self._last_spoken_at, self._comment_due_at = now, now+45.
        if (self._complete and self._running_seen and not self._summary_sent and not fault and
                phase == 'finished' and _dict(state.get('result')).get('completed') is True and
                state.get('stop_confirmed') is True):
            events.append(self._event('journey_summary'))
            self._summary_sent = True
        return events

    def _event(self, key):
        return dict(key=key, context='physical', run_id=self._run_id, details=dict(self._details))

    def snapshot(self):
        """Return fresh status facts; polling this never acquires measurements."""
        result = dict(self._details)
        now, updated = self.clock(), result.get('updated_monotonic_s')
        prior_age = result.get('age_s')
        age = now-updated+prior_age if all(_finite(v) for v in (now, updated, prior_age)) else None
        if age is None or not 0 <= age <= .5:
            result.update(available=False, distance_m=None, distance_complete=False,
                progress=None, state='unknown', stage='', reason='status_stale')
        result['age_s'] = age
        return result
