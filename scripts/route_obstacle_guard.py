#!/usr/bin/env python3
"""Pure four-range-sensor route guard and bounded local recovery proposals.

No IO, clocks, threads, control commands or inferred free space. Each call uses
the caller's monotonic clock and the *sensor* sample timestamps. Missing ranges
are unknown, never infinity. The default policy requires range availability;
the explicit skip_invalid policy ignores missing channels without claiming
observed free space. Confirmed near obstacles remain latched stops. Optional
detours are proposals only: the executor must validate the swept body volume,
arbitrate/preview the changed plan and explicitly accept each proposal before
motion. Four single rays alone do not establish collision-free corridors.
"""
from dataclasses import dataclass
import copy
import math


DIRECTIONS = ('front', 'right', 'rear', 'left')
VECTORS = {'front': (1., 0.), 'right': (0., -1.), 'rear': (-1., 0.), 'left': (0., 1.)}
OPPOSITE = {'front': 'rear', 'rear': 'front', 'left': 'right', 'right': 'left'}


def finite(value):
    try:
        return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def dictionary(value):
    return value if isinstance(value, dict) else {}


def fresh(value, now, limit):
    return finite(value) and finite(now) and 0 <= now-value <= limit


@dataclass(frozen=True)
class GuardConfig:
    trigger_m: float = .20
    consecutive_samples: int = 5
    release_m: float = .30
    release_samples: int = 3
    range_freshness_s: float = .5
    range_missing_timeout_s: float = 1.
    range_recovery_samples: int = 2
    odometry_freshness_s: float = .3
    max_recovery_s: float = 60.
    max_recovery_path_m: float = 1.
    max_attempts: int = 2
    escape_step_m: float = .10
    detour_step_m: float = .20
    position_tolerance_m: float = .015
    repeated_region_m: float = .15
    proposal_deadline_s: float = 12.

    def __post_init__(self):
        floats = ('trigger_m', 'release_m', 'range_freshness_s', 'range_missing_timeout_s', 'odometry_freshness_s',
                  'max_recovery_s', 'max_recovery_path_m', 'escape_step_m', 'detour_step_m',
                  'position_tolerance_m', 'repeated_region_m', 'proposal_deadline_s')
        if not all(finite(getattr(self, k)) and getattr(self, k) > 0 for k in floats):
            raise ValueError('Guard configuration must contain positive finite values')
        if not (self.trigger_m < self.release_m <= 1. and self.escape_step_m <= .20
                and self.detour_step_m <= .20 and self.range_freshness_s <= 1.
                and self.range_missing_timeout_s <= 1.
                and self.odometry_freshness_s <= 1. and self.max_recovery_s <= 120.
                and self.max_recovery_path_m <= 2. and self.proposal_deadline_s <= 30.):
            raise ValueError('Guard configuration exceeds bounded recovery envelope')
        for name in ('consecutive_samples', 'release_samples', 'range_recovery_samples', 'max_attempts'):
            value = getattr(self, name)
            if type(value) is not int or not 1 <= value <= 10:
                raise ValueError('Invalid discrete guard bound')


class RouteObstacleGuard:
    """Stateful pure policy scoped to one route execution/odometry identity.

    ``step(distance_record, odom_record, goal_xy, now, stationary=False)``
    returns ``action`` (continue/wait/stop/propose_detour/resume/abort), ``state``,
    ``reason``, counters and (when present) one <=20 cm body-axis proposal.
    ``accept_detour`` requires explicit swept-clearance validation by the
    executor. Acceptance itself never sends a command. Keep the same instance
    across route segments so attempted blocked regions remain remembered.
    ``wait`` requires zero commanded motion while preserving the task. A short
    range dropout must recover with two independent valid samples within one
    second; repeated reads do not satisfy recovery. Longer faults latch abort.
    ``missing_range_policy='skip_invalid'`` instead ignores missing channels,
    uses each valid new sample immediately, and never pauses for ranges alone.
    It cannot be combined with optional detour generation. ``continue`` means
    no confirmed obstacle from available data, not verified clear space.
    """
    def __init__(self, boot_id, *, allow_detours=False, config=None, missing_range_policy='required'):
        if not isinstance(boot_id, str) or not boot_id:
            raise ValueError('A host boot identity is required')
        self.boot_id = boot_id
        self.config = config or GuardConfig()
        if not isinstance(self.config, GuardConfig):
            raise ValueError('Expected GuardConfig')
        if missing_range_policy not in ('required', 'skip_invalid'):
            raise ValueError('Expected missing range policy required or skip_invalid')
        if missing_range_policy == 'skip_invalid' and allow_detours is True:
            raise ValueError('Partial range data cannot authorize detour generation')
        self.missing_range_policy = missing_range_policy
        self.allow_detours = allow_detours is True
        self.state = 'cruise'
        self.reason = 'clear'
        self.identity = None
        self.gap_count = None
        self.last_now = None
        self.last_odom_stamp = None
        self.last_odom_pose = None
        self.last_path = None
        self.last_sensor_stamp = {name: None for name in DIRECTIONS}
        self.last_sensor_value = {name: None for name in DIRECTIONS}
        self.missing_since = {name: None for name in DIRECTIONS}
        self.range_recovery_counts = {name: 0 for name in DIRECTIONS}
        self.range_wait_previous_state = None
        self.near_counts = {name: 0 for name in DIRECTIONS}
        self.clear_counts = {name: 0 for name in DIRECTIONS}
        self.invalid_channels = list(DIRECTIONS)
        self.readings = {}
        self.mapping_verified = False
        self.blocked_direction = None
        self.blocked_goal = None
        self.blocked_point = None
        self.recovery_started = None
        self.recovery_start_path = None
        self.attempts = 0
        self.blocked_regions = []
        self.proposal = None
        self.proposal_accepted = False
        self.proposal_accepted_at = None
        self.proposal_counter = 0
        self.recovery_stage = None
        self.bypass_direction = None

    def _result(self, action, reason=None):
        if reason is not None:
            self.reason = reason
        return dict(action=action, state=self.state, reason=self.reason,
                    counts=dict(self.near_counts), clear_counts=dict(self.clear_counts),
                    missing_range_policy=self.missing_range_policy,
                    valid_channels=[name for name in DIRECTIONS if name not in self.invalid_channels],
                    invalid_channels=list(self.invalid_channels),
                    degraded=bool(self.invalid_channels), space_verified_clear=False,
                    range_wait_s=max((self.last_now-since for since in self.missing_since.values()
                                      if since is not None), default=0.) if self.missing_range_policy == 'required' else 0.,
                    range_wait_by_channel_s={name:self.last_now-since for name,since in self.missing_since.items()
                                             if since is not None} if self.missing_range_policy == 'required' else {},
                    range_recovery_counts=dict(self.range_recovery_counts),
                    mapping_verified=self.mapping_verified, attempts=self.attempts,
                    proposal=copy.deepcopy(self.proposal) if self.proposal else None,
                    automatic_detour_available=self.allow_detours and self.mapping_verified
                    and not self.invalid_channels,
                    swept_clearance_verified=False, global_optimum_claimed=False)

    def _abort(self, reason):
        self.state = 'aborted'
        self.proposal_accepted = False
        return self._result('abort', reason)

    def _validate_odom(self, odom, now):
        d = dictionary(odom)
        if d.get('valid') is not True or d.get('online') is not True:
            return 'odometry_unavailable'
        if not all(finite(d.get(k)) for k in ('x_m', 'y_m', 'yaw_rad', 'path_m')):
            return 'odometry_nonfinite'
        if abs(d['x_m']) > 10000 or abs(d['y_m']) > 10000 or d['path_m'] < 0:
            return 'odometry_out_of_range'
        if not all(fresh(d.get(k), now, self.config.odometry_freshness_s)
                   for k in ('sample_time_s', 'monotonic_s')):
            return 'odometry_stale_or_future'
        if d['sample_time_s'] > d['monotonic_s']:
            return 'odometry_sample_after_publication'
        identity = tuple(d.get(k) for k in ('boot_id', 'session_id', 'calibration_id'))
        gap = d.get('gap_count')
        if (identity[0] != self.boot_id or not all(isinstance(x, str) and x for x in identity)
                or type(gap) is not int or gap < 0):
            return 'odometry_identity_invalid'
        if self.identity is not None and (self.identity != identity or self.gap_count != gap):
            return 'odometry_identity_or_gap_changed'
        if self.last_odom_stamp is not None and d['sample_time_s'] < self.last_odom_stamp:
            return 'odometry_time_reversed'
        pose = tuple(d[k] for k in ('x_m', 'y_m', 'yaw_rad', 'path_m'))
        if d['sample_time_s'] == self.last_odom_stamp and pose != self.last_odom_pose:
            return 'same_odometry_sample_changed'
        if self.last_path is not None and d['path_m'] < self.last_path-1e-9:
            return 'odometry_path_reversed'
        self.identity, self.gap_count = identity, gap
        self.last_odom_stamp, self.last_path = d['sample_time_s'], d['path_m']
        self.last_odom_pose = pose
        return None

    def _read_ranges(self, record, now):
        r = dictionary(record)
        stamp = r.get('monotonic_ns')
        parent_ok = (type(r.get('schema_version')) is int and r.get('schema_version') == 1 and r.get('kind') == 'distance'
                     and r.get('boot_id') == self.boot_id and r.get('online') is True
                     and finite(stamp) and fresh(stamp/1e9, now, self.config.range_freshness_s))
        self.mapping_verified = parent_ok and r.get('direction_mapping_verified') is True
        sensors = dictionary(r.get('sensors'))
        self.invalid_channels, self.readings = [], {}
        for name in DIRECTIONS:
            d = dictionary(sensors.get(name))
            value, source_ns = d.get('distance_m'), d.get('monotonic_ns')
            previous = self.last_sensor_stamp[name]
            ok = (parent_ok and d.get('valid') is True and d.get('status_code') == 0
                  and finite(value) and .04 <= value <= 4.
                  and finite(source_ns) and fresh(source_ns/1e9, now, self.config.range_freshness_s)
                  and source_ns <= stamp and (previous is None or source_ns >= previous)
                  and (self.missing_range_policy == 'skip_invalid' or self.missing_since[name] is None
                       or source_ns/1e9 >= self.missing_since[name])
                  and (source_ns != previous or value == self.last_sensor_value[name]))
            if not ok:
                self.invalid_channels.append(name)
                if self.missing_since[name] is None:self.missing_since[name] = now
                self.range_recovery_counts[name] = 0
                self.near_counts[name] = self.clear_counts[name] = 0
                continue
            self.readings[name] = float(value)
            is_new = previous is None or source_ns > previous
            if self.missing_range_policy == 'skip_invalid':
                self.missing_since[name] = None
                self.range_recovery_counts[name] = 0
            elif self.missing_since[name] is not None:
                if is_new:self.range_recovery_counts[name] += 1
                recovered_in_time = (now-self.missing_since[name] < self.config.range_missing_timeout_s
                    and self.range_recovery_counts[name] >= self.config.range_recovery_samples)
                if recovered_in_time:
                    self.missing_since[name] = None
                    self.range_recovery_counts[name] = 0
                else:
                    self.invalid_channels.append(name)
            if previous is not None and source_ns == previous:
                continue  # Multiple GUI/control polls never create new samples.
            self.last_sensor_stamp[name] = source_ns
            self.last_sensor_value[name] = value
            self.near_counts[name] = min(self.config.consecutive_samples,
                self.near_counts[name]+1) if value < self.config.trigger_m else 0
            self.clear_counts[name] = min(self.config.release_samples,
                self.clear_counts[name]+1) if value >= self.config.release_m else 0

    def _block(self, near, goal, odom, now):
        point = (odom['x_m'], odom['y_m'])
        # A same-location retry remains blocked even if a caller changes a
        # nearby goal slightly. Regions are scoped by this pinned odom identity.
        if any(math.dist(point, item['point']) < self.config.repeated_region_m
               and math.dist(goal, item['goal']) < .25 for item in self.blocked_regions):
            return self._abort('repeated_blocked_region')
        if self.attempts >= self.config.max_attempts:
            return self._abort('recovery_attempt_limit')
        self.attempts += 1
        self.blocked_regions.append(dict(point=point, goal=tuple(goal)))
        self.blocked_direction = min(near, key=lambda k: self.readings[k])
        self.blocked_goal, self.blocked_point = tuple(goal), point
        self.recovery_started, self.recovery_start_path = now, odom['path_m']
        self.recovery_stage = 'escape'
        self.state = 'blocked'
        return self._result('stop', 'five_near_samples')

    def _proposal(self, direction, distance, odom, now, stage):
        # Never subtract unknown/invalid ranges or treat a narrow ray as a map.
        if self.readings.get(direction, -1) < distance+self.config.release_m:
            return self._abort('insufficient_clearance_'+direction)
        x, y = VECTORS[direction]
        c, s = math.cos(odom['yaw_rad']), math.sin(odom['yaw_rad'])
        target = [odom['x_m']+distance*(c*x-s*y), odom['y_m']+distance*(s*x+c*y), odom['yaw_rad']]
        if math.dist(target[:2], self.blocked_goal) < self.config.repeated_region_m:
            return self._abort('detour_target_overlaps_original_blocked_goal')
        self.proposal_counter += 1
        self.proposal = dict(proposal_id=str(self.proposal_counter), stage=stage,
            direction=direction, distance_m=distance,
            start_pose_xyyaw=[odom['x_m'], odom['y_m'], odom['yaw_rad']],
            target_pose_xyyaw=target, original_goal_xy=list(self.blocked_goal),
            monotonic_s=now, must_validate_swept_clearance=True,
            requires_new_execution_authorization=True)
        self.proposal_accepted = False
        self.proposal_accepted_at = None
        self.state = 'proposal_pending'
        return self._result('propose_detour', 'executor_clearance_and_plan_review_required')

    def accept_detour(self, proposal_id, now, *, swept_clearance_validated=False):
        """Accept one current proposal only after the executor's independent check.

        This does not authorize or publish a robot command. The executor retains
        responsibility for the modified preview/hash/arbiter and segment limits.
        """
        if (not self.allow_detours or self.state != 'proposal_pending' or self.proposal is None
                or str(proposal_id) != self.proposal['proposal_id']
                or swept_clearance_validated is not True
                or not fresh(self.proposal['monotonic_s'], now, 1.)
                or not fresh(self.last_now, now, self.config.odometry_freshness_s)):
            raise ValueError('Current proposal and independent swept-clearance validation required')
        self.proposal_accepted = True
        self.proposal_accepted_at = now
        self.state = self.proposal['stage']

    def step(self, distance_record, odom_record, goal_xy, now, *, stationary=False):
        if self.state == 'aborted':
            return self._result('abort')
        if not finite(now) or now < 0 or self.last_now is not None and now < self.last_now:
            return self._abort('clock_invalid_or_reversed')
        self.last_now = now
        if not isinstance(goal_xy, (list, tuple)) or len(goal_xy) != 2 or not all(finite(v) and abs(v) <= 10000 for v in goal_xy):
            return self._abort('invalid_route_goal')
        error = self._validate_odom(odom_record, now)
        if error:
            return self._abort(error)
        self._read_ranges(distance_record, now)
        if self.invalid_channels and self.missing_range_policy == 'required':
            # A temporary missing range means STOP AND WAIT, not blind motion.
            # Per-channel deadlines cannot be reset by alternating faulty rays
            # or by one good sample between failures.
            if any(since is not None and now-since >= self.config.range_missing_timeout_s
                   for since in self.missing_since.values()):
                return self._abort('range_feedback_timeout')
            if self.state != 'waiting_for_ranges':
                self.range_wait_previous_state = self.state
            self.state = 'waiting_for_ranges'
            return self._result('wait', 'range_feedback_transient')
        if self.state == 'waiting_for_ranges':
            self.state = self.range_wait_previous_state or 'cruise'
            self.range_wait_previous_state = None
        near = [name for name in DIRECTIONS if self.near_counts[name] >= self.config.consecutive_samples]
        if self.state == 'cruise':
            if near:
                return self._block(near, goal_xy, odom_record, now)
            if self.invalid_channels:
                return self._result('continue', 'range_feedback_skipped')
            return self._result('continue', 'clear' if not any(self.near_counts.values()) else 'near_sample_pending')
        if math.dist(goal_xy, self.blocked_goal) > .01:
            return self._abort('route_goal_changed_during_recovery')
        if (now-self.recovery_started > self.config.max_recovery_s
                or odom_record['path_m']-self.recovery_start_path > self.config.max_recovery_path_m):
            return self._abort('recovery_time_or_distance_limit')
        if not self.allow_detours:
            return self._result('stop', 'obstacle_stop_latched')
        if not self.mapping_verified:
            return self._result('stop', 'sensor_directions_unverified')
        if self.proposal is not None:
            if not self.proposal_accepted:
                # Never move because this callback happened repeatedly.
                return self._result('stop', 'proposal_waiting_executor_acceptance')
            direction = self.proposal['direction']
            if self.readings[direction] < self.config.trigger_m:
                return self._abort('new_obstacle_in_recovery_direction')
            if now-self.proposal_accepted_at > self.config.proposal_deadline_s:
                return self._abort('recovery_step_timeout')
            target = self.proposal['target_pose_xyyaw']
            start = self.proposal['start_pose_xyyaw']
            if (math.hypot(odom_record['x_m']-start[0], odom_record['y_m']-start[1])
                    > self.proposal['distance_m']+.04
                    or abs(math.remainder(odom_record['yaw_rad']-start[2], 2*math.pi)) > math.radians(2.)):
                return self._abort('recovery_motion_envelope_exceeded')
            reached = math.hypot(odom_record['x_m']-target[0], odom_record['y_m']-target[1]) <= self.config.position_tolerance_m
            if not reached:
                return self._result('continue', 'accepted_recovery_step')
            if not stationary:
                return self._result('stop', 'verify_recovery_step_stationary')
            stage = self.proposal['stage']
            self.proposal = None
            self.proposal_accepted = False
            if stage == 'escape':
                self.recovery_stage = 'bypass'
            elif stage == 'bypass':
                self.recovery_stage = 'rejoin'
            else:
                return self._abort('unexpected_recovery_stage')
        if not stationary:
            return self._result('stop', 'verify_four_wheel_stop')
        if self.recovery_stage == 'escape':
            return self._proposal(OPPOSITE[self.blocked_direction], self.config.escape_step_m, odom_record, now, 'escape')
        if self.recovery_stage == 'bypass':
            sides = ('left', 'right') if self.blocked_direction in ('front', 'rear') else ('front', 'rear')
            eligible = [name for name in sides if self.readings[name] >= self.config.release_m+self.config.detour_step_m]
            if not eligible:
                return self._abort('no_observed_local_escape_candidate')
            # Greedy local choice only: prefer clearance, then goal progress.
            def score(name):
                x, y = VECTORS[name];c, s = math.cos(odom_record['yaw_rad']), math.sin(odom_record['yaw_rad'])
                px, py = odom_record['x_m']+.2*(c*x-s*y), odom_record['y_m']+.2*(s*x+c*y)
                return self.readings[name], -math.hypot(goal_xy[0]-px, goal_xy[1]-py)
            self.bypass_direction = max(eligible, key=score)
            return self._proposal(self.bypass_direction, self.config.detour_step_m, odom_record, now, 'bypass')
        if self.recovery_stage == 'rejoin':
            # Resuming the old segment blindly could drive straight back into
            # the obstacle. Require hysteresis on all rays, and explicitly ask
            # the executor to rebuild the remainder from the actual stopped pose.
            if not all(self.clear_counts[name] >= self.config.release_samples for name in DIRECTIONS):
                return self._result('stop', 'waiting_for_release_hysteresis')
            if near:
                return self._abort('obstacle_persists_after_recovery')
            self.state = 'rejoin_pending'
            return self._result('resume', 'recompile_remaining_route_from_current_pose')
        return self._abort('invalid_guard_state')

    def confirm_rejoined(self, *, independently_validated=False):
        """Clear recovery only when the remaining route was independently rebuilt.

        Blocked-region memory remains. The original open-loop segment is never
        implicitly resumed by the guard.
        """
        if self.state != 'rejoin_pending' or independently_validated is not True:
            raise ValueError('A validated replacement remainder is required')
        self.state = 'cruise'
        self.reason = 'validated_rejoin'
        self.recovery_stage = self.blocked_direction = self.blocked_goal = self.blocked_point = None
        self.recovery_started = self.recovery_start_path = None
        self.proposal = None
        self.near_counts = {name: 0 for name in DIRECTIONS}
        self.clear_counts = {name: 0 for name in DIRECTIONS}
