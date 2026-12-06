"""Read-only progress facts for engineer speech, independent of Qt and devices.

Distance is the sum of observed simulated XY segments, not plan length or a
time/progress estimate. Missing intervals make a run's total incomplete. The
caller owns wording, priority, speech playback, and any physical odometry path.
"""
import math
import re
import time


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _point(frame):
    if not isinstance(frame, dict):
        return None
    pose = frame.get('base_pose')
    xyz = pose.get('xyz') if isinstance(pose, dict) else None
    if isinstance(xyz, (list, tuple)) and len(xyz) >= 2 and all(_number(v) for v in xyz[:2]):
        return tuple(float(v) for v in xyz[:2])
    return None


class ProgressNarrator:
    """observe_simulation(run, status) -> bounded structured speech events.

    ``snapshot()`` returns the last facts with a current age, never a new poll.
    It is available for at most 3 seconds after a valid observation. A partial
    distance remains useful for diagnostics but MUST NOT be spoken as a total.
    Automatic progress requires complete sampling and recent actual movement.
    Sampling should use the same already-read status and frame as the viewer.
    """
    def __init__(self, *, clock=time.monotonic):
        self.clock = clock
        self.run_id = None
        self._snapshot = None
        self._point = None
        self._elapsed = None
        self._wall = None
        self._state = None
        self._distance = 0.
        self._complete = False
        self._started = 0.
        self._last_progress = 0.
        self._last_report_distance = 0.
        self._last_spoken = -math.inf
        self._comment_due = 0.
        self._comment_count = 0
        self._last_moving = -math.inf
        self._summary_sent = False

    def snapshot(self):
        """Return copied facts; freshness does not imply hardware health."""
        if self._snapshot is None:
            return {'source': 'simulation', 'context': 'simulation', 'available': False}
        result = dict(self._snapshot)
        now = self.clock()
        age = now - result['updated_monotonic_s'] if _number(now) else math.inf
        result.update(age_s=age, available=_number(age) and 0 <= age <= 3.)
        return result

    def _event(self, key, **extra):
        details = dict(self._snapshot, **extra)
        return {'key': key, 'details': details, 'context': 'simulation', 'run_id': self.run_id}

    def observe_simulation(self, run, status):
        if (not isinstance(status, dict) or status.get('source') != 'simulation' or
                status.get('hardware_execution_eligible') is not False):
            # A rejected source must not leave a previously fresh simulation
            # snapshot available for an on-demand real-world status request.
            self._snapshot = None
            self._complete = False
            self._point = None
            return []
        run_id = getattr(run, 'run_id', None)
        if not isinstance(run_id, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}', run_id):
            self._snapshot = None
            self._complete = False
            self._point = None
            return []
        now = self.clock()
        if not _number(now):
            self._snapshot = None
            self._complete = False
            return []
        elapsed = status.get('elapsed_s')
        elapsed = float(elapsed) if _number(elapsed) and elapsed >= 0 else None
        state, stage = status.get('state'), status.get('stage')
        state = state if state in ('running', 'paused', 'blocked', 'completed', 'stopped', 'failed') else 'unknown'
        stage = stage if isinstance(stage, str) and re.fullmatch(r'[a-z_]{1,40}', stage) else 'unknown'
        try:
            point = _point(run.frame())
        except Exception:
            point = None
        first = run_id != self.run_id
        if first:
            self.run_id = run_id
            self._distance = 0.
            self._complete = point is not None and elapsed is not None and elapsed <= .1 and state != 'completed'
            self._started = self._last_progress = now
            self._last_report_distance = 0.
            self._last_spoken = self._last_moving = -math.inf
            self._comment_due = now + 35.
            self._comment_count = 0
            self._summary_sent = state == 'completed'
        else:
            gap = now - self._wall
            sim_dt = elapsed - self._elapsed if elapsed is not None and self._elapsed is not None else None
            distance = math.dist(point, self._point) if point is not None and self._point is not None else None
            # A long paused interval with exactly unchanged simulation time and
            # position contains no lost motion. Otherwise do not bridge gaps.
            known_pause = self._state in ('paused', 'blocked') and sim_dt == 0 and distance == 0
            valid = (distance is not None and sim_dt is not None and sim_dt >= 0 and gap >= 0 and
                     (gap <= 3. or known_pause) and distance <= .02 + 2. * sim_dt and
                     not (sim_dt == 0 and distance > 1e-7))
            if not valid:
                self._complete = False
            elif distance > 1e-7:
                # Paused/blocked state is not a motion observation. If a frozen
                # frame changes underneath us, discard that segment and total.
                frozen_change = (self._state in ('stopped', 'completed', 'failed') or
                                 (self._state in ('paused', 'blocked') and state != 'running'))
                if frozen_change:
                    self._complete = False
                else:
                    self._distance += distance
                    self._last_moving = now
        self._point, self._elapsed, self._wall, self._state = point, elapsed, now, state
        progress = status.get('progress')
        progress = float(progress) if _number(progress) and 0 <= progress <= 1 else None
        self._snapshot = {
            'source': 'simulation', 'context': 'simulation', 'run_id': run_id,
            'state': state, 'stage': stage, 'distance_m': self._distance,
            'distance_complete': self._complete, 'progress': progress,
            'updated_monotonic_s': now, 'elapsed_s': elapsed,
        }
        if first:
            return []
        if state == 'completed':
            if not self._summary_sent:
                self._summary_sent = True
                if self._complete:
                    return [self._event('journey_summary')]
            return []
        if state != 'running' or stage != 'navigate' or now-self._last_moving > 2.:
            return []
        if now-self._last_spoken < 10.:
            return []
        # Comments have priority within this low-frequency observer so periodic
        # distance updates do not starve them. The audio queue may still drop
        # either in favour of mission milestones or alerts.
        if now >= self._comment_due:
            variant = ('continuing', 'monitoring')[self._comment_count % 2]
            self._comment_count += 1
            self._comment_due = now + 45.
            self._last_spoken = now
            return [self._event('walking_comment', variant=variant)]
        if (self._complete and now-self._last_progress >= 20. and
                self._distance-self._last_report_distance >= .25):
            self._last_progress = self._last_spoken = now
            self._last_report_distance = self._distance
            return [self._event('journey_progress')]
        return []
