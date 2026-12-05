#!/usr/bin/env python3
"""Pure near-obstacle pause/release policy; no devices, IPC, clocks or commands.

Unobserved ranges are skipped while running. Once a direction triggers a pause,
missing data can never release that latch. This module does not plan detours or
claim collision-free space: it only lets an executor pause the *same* task and,
after clearance plus an independent stop check, resume its original target.
"""
from dataclasses import dataclass
import math

from route_obstacle_guard import DIRECTIONS, GuardConfig, RouteObstacleGuard, finite


@dataclass(frozen=True)
class PauseConfig:
    trigger_m: float = .20
    consecutive_samples: int = 5
    release_m: float = .35
    release_samples: int = 3
    range_freshness_s: float = .5
    odometry_freshness_s: float = .3
    max_pause_s: float = 60.
    max_total_pause_s: float = 180.
    repeated_region_m: float = .20
    max_region_pauses: int = 3
    max_pause_events: int = 64
    stopped_speed_m_s: float = .003
    stopped_wz_rad_s: float = .015

    def __post_init__(self):
        numbers = ('trigger_m', 'release_m', 'range_freshness_s', 'odometry_freshness_s',
                   'max_pause_s', 'max_total_pause_s', 'repeated_region_m',
                   'stopped_speed_m_s', 'stopped_wz_rad_s')
        if not all(finite(getattr(self, k)) and getattr(self, k) > 0 for k in numbers):
            raise ValueError('Pause configuration requires finite positive values')
        if not (self.trigger_m < self.release_m <= 1. and self.range_freshness_s <= 1.
                and self.odometry_freshness_s <= 1. and self.max_pause_s <= 300.
                and self.max_pause_s <= self.max_total_pause_s <= 1800.
                and self.repeated_region_m <= 1. and self.stopped_speed_m_s <= .01
                and self.stopped_wz_rad_s <= .05):
            raise ValueError('Pause configuration exceeds bounded policy envelope')
        for name, maximum in (('consecutive_samples', 10), ('release_samples', 10),
                              ('max_region_pauses', 10), ('max_pause_events', 128)):
            value = getattr(self, name)
            if type(value) is not int or not 1 <= value <= maximum:
                raise ValueError('Invalid discrete pause bound')


class RouteObstaclePause:
    """One instance spans all segments of one route/odometry identity.

    ``stationary_confirmed`` must come from the executor's current independent
    four-wheel stop check; a zero command or ``paused=True`` is not that proof.
    Odometry velocity is checked as well. ``resume`` is a single edge, never a
    new goal or a detour. The executor should ramp again from zero.

    Optional ``brake_required_directions`` bypasses the five-sample delay for
    the executor's dynamic stopping-distance check. Supply ``safe_release_m``
    as a number or per-direction mapping computed for the intended resumed
    speed. Its maximum is latched while paused. If absent, or above the sensor's
    4 m supported range, this incident becomes ``hold`` pending operator action.

    ``hold`` retains the task and commands no motion; only cancellation or a
    separately reviewed replacement task should leave it. ``abort`` represents
    a true clock/odometry/goal error, not ordinary obstacle waiting.
    """
    def __init__(self, boot_id, *, config=None):
        self.config = config or PauseConfig()
        if not isinstance(self.config, PauseConfig):
            raise ValueError('Expected PauseConfig')
        self._observer = RouteObstacleGuard(boot_id, missing_range_policy='skip_invalid',
            config=GuardConfig(trigger_m=self.config.trigger_m,
                consecutive_samples=self.config.consecutive_samples,
                release_m=self.config.release_m, release_samples=self.config.release_samples,
                range_freshness_s=self.config.range_freshness_s,
                odometry_freshness_s=self.config.odometry_freshness_s))
        self.state = 'running'
        self.reason = 'available_ranges_clear'
        self.last_now = None
        self.latched_directions = set()
        self.release_thresholds = {}
        self.release_counts = {name: 0 for name in DIRECTIONS}
        self.release_last_stamp = {name: None for name in DIRECTIONS}
        self.blocked_point = None
        self.paused_goal = None
        self.pause_started = None
        self.completed_pause_s = 0.
        self.attempts = 0
        self.region_attempts = 0
        self.pause_events = []
        self.resume_count = 0
        self.last_resumed_directions = []
        self.last_resumed_goal = None
        self.predictive_braking = False
        self.hold_reason = None

    @property
    def active(self):
        return self.state in ('paused', 'held')

    def _elapsed(self):
        return max(0., self.last_now-self.pause_started) if self.pause_started is not None else 0.

    def _result(self, action, reason=None):
        if reason is not None:
            self.reason = reason
        unknown = list(self._observer.invalid_channels)
        return dict(action=action, state=self.state, active=self.active, reason=self.reason,
            counts=dict(self._observer.near_counts), release_counts=dict(self.release_counts),
            latched_directions=[n for n in DIRECTIONS if n in self.latched_directions],
            release_thresholds_m=dict(self.release_thresholds),
            blocked_point=list(self.blocked_point) if self.blocked_point is not None else None,
            original_goal_xy=list(self.paused_goal) if self.paused_goal is not None else None,
            attempts=self.attempts, region_attempts=self.region_attempts,
            pause_elapsed_s=self._elapsed(), total_pause_s=self.completed_pause_s+self._elapsed(),
            resume_count=self.resume_count, resumed_directions=list(self.last_resumed_directions),
            resumed_goal_xy=list(self.last_resumed_goal) if self.last_resumed_goal is not None else None,
            predictive_braking=self.predictive_braking,
            missing_range_policy='skip_invalid', valid_channels=[n for n in DIRECTIONS if n not in unknown],
            invalid_channels=unknown, degraded=bool(unknown),
            readings_m=dict(self._observer.readings),
            mapping_verified=self._observer.mapping_verified,
            automatic_detour_available=False, space_verified_clear=False,
            preserve_task=action in ('pause', 'hold'), same_goal_resume=action == 'resume')

    def _abort(self, reason):
        self.state = 'aborted'
        return self._result('abort', reason)

    def _hold(self, reason):
        self.state = 'held'
        self.hold_reason = reason
        return self._result('hold', reason)

    def _threshold(self, direction, supplied):
        if supplied is None:
            return None
        value = supplied.get(direction) if isinstance(supplied, dict) else supplied
        return max(self.config.release_m, value) if finite(value) and value > 0 else None

    def _latch(self, directions, supplied, brake_directions):
        for direction in directions:
            # Only predictive braking contributes an adaptive threshold. Its
            # maximum is retained when the executor later observes zero speed.
            threshold = self._threshold(direction, supplied) if direction in brake_directions else None
            if direction in brake_directions and threshold is None:
                self.hold_reason = 'braking_release_distance_missing'
            threshold = self.config.release_m if threshold is None else threshold
            previous = self.release_thresholds.get(direction)
            if previous is None or threshold > previous:
                self.release_thresholds[direction] = threshold
                self.release_counts[direction] = 0
                self.release_last_stamp[direction] = self._observer.last_sensor_stamp[direction]
            self.latched_directions.add(direction)
            if threshold > 4.:
                self.hold_reason = 'release_distance_exceeds_sensor_range'
        self.predictive_braking = self.predictive_braking or bool(brake_directions)

    def _begin_pause(self, directions, brakes, supplied, goal, odom, now):
        self.state = 'paused'
        self.pause_started = now
        self.blocked_point = (odom['x_m'], odom['y_m'])
        self.paused_goal = tuple(goal)
        self.latched_directions.clear()
        self.release_thresholds.clear()
        self.release_counts = {name: 0 for name in DIRECTIONS}
        self.release_last_stamp = {name: None for name in DIRECTIONS}
        self.predictive_braking = False
        self.hold_reason = None
        self.last_resumed_directions = []
        self.last_resumed_goal = None
        self.attempts += 1
        self.region_attempts = 1+sum(math.dist(self.blocked_point, event['point']) <= self.config.repeated_region_m
                                     for event in self.pause_events)
        if len(self.pause_events) < self.config.max_pause_events:
            self.pause_events.append(dict(point=self.blocked_point, goal=self.paused_goal))
        else:
            self.hold_reason = 'pause_event_limit'
        self._latch(directions, supplied, brakes)
        if self.region_attempts >= self.config.max_region_pauses:
            self.hold_reason = 'repeated_obstacle_region'
        if self.hold_reason:
            return self._hold(self.hold_reason)
        return self._result('pause', 'predictive_braking_pause' if brakes else 'five_near_samples_pause')

    def step(self, distance_record, odom_record, goal_xy, now, *, stationary_confirmed=False,
             brake_required_directions=(), safe_release_m=None):
        if self.state == 'aborted':
            return self._result('abort')
        if not finite(now) or now < 0 or self.last_now is not None and now < self.last_now:
            return self._abort('clock_invalid_or_reversed')
        self.last_now = now
        self._observer.last_now = now
        if not isinstance(goal_xy, (list, tuple)) or len(goal_xy) != 2 or not all(finite(v) and abs(v) <= 10000 for v in goal_xy):
            return self._abort('invalid_route_goal')
        error = self._observer._validate_odom(odom_record, now)
        if error:
            return self._abort(error)
        if self.active and math.dist(goal_xy, self.paused_goal) > .01:
            return self._abort('route_goal_changed_while_paused')
        if (not isinstance(brake_required_directions, (list, tuple, set, frozenset))
                or any(name not in DIRECTIONS for name in brake_required_directions)):
            return self._abort('invalid_braking_directions')
        if safe_release_m is not None:
            values = list(safe_release_m.values()) if isinstance(safe_release_m, dict) else [safe_release_m]
            if (isinstance(safe_release_m, dict) and any(name not in DIRECTIONS for name in safe_release_m)
                    or not all(finite(value) and value > 0 for value in values)):
                return self._abort('invalid_release_distance')
        self._observer._read_ranges(distance_record, now)
        brakes = set(brake_required_directions)
        near = {name for name in DIRECTIONS if self._observer.near_counts[name] >= self.config.consecutive_samples}
        if self.state == 'running':
            if near or brakes:
                return self._begin_pause(near | brakes, brakes, safe_release_m, goal_xy, odom_record, now)
            return self._result('continue', 'range_feedback_skipped' if self._observer.invalid_channels
                                else 'near_sample_pending' if any(self._observer.near_counts.values()) else 'available_ranges_clear')
        self._latch(near | brakes | self.latched_directions, safe_release_m, brakes)
        if self.state == 'held':
            return self._result('hold', self.hold_reason)
        if self.hold_reason:
            return self._hold(self.hold_reason)
        if self._elapsed() >= self.config.max_pause_s:
            return self._hold('obstacle_pause_timeout')
        if self.completed_pause_s+self._elapsed() >= self.config.max_total_pause_s:
            return self._hold('total_obstacle_wait_limit')
        for name in self.latched_directions:
            if name in self._observer.invalid_channels:
                self.release_counts[name] = 0
                continue
            stamp = self._observer.last_sensor_stamp[name]
            if stamp == self.release_last_stamp[name]:
                continue
            self.release_last_stamp[name] = stamp
            value = self._observer.readings[name]
            self.release_counts[name] = min(self.config.release_samples, self.release_counts[name]+1) if value >= self.release_thresholds[name] else 0
        if not all(self.release_counts[name] >= self.config.release_samples
                   and name not in self._observer.invalid_channels for name in self.latched_directions):
            return self._result('pause', 'waiting_for_obstacle_clearance')
        # A new direction already shows a near reading but has not accumulated
        # five samples yet. Do not restart into that observation; let it clear
        # or become another latched direction while stationary.
        if near - self.latched_directions or any(value < self.config.trigger_m for value in self._observer.readings.values()):
            return self._result('pause', 'new_near_range_before_release')
        speeds = [odom_record.get(k) for k in ('vx_m_s', 'vy_m_s', 'wz_rad_s')]
        stopped = (stationary_confirmed is True and all(finite(v) for v in speeds)
                   and math.hypot(speeds[0], speeds[1]) <= self.config.stopped_speed_m_s
                   and abs(speeds[2]) <= self.config.stopped_wz_rad_s)
        if not stopped:
            return self._result('pause', 'waiting_for_independent_stop_confirmation')
        if brakes:
            return self._result('pause', 'predictive_braking_still_required')
        self.completed_pause_s += self._elapsed()
        self.pause_started = None
        self.last_resumed_directions = [n for n in DIRECTIONS if n in self.latched_directions]
        self.last_resumed_goal = self.paused_goal
        self.latched_directions.clear()
        self.paused_goal = None
        self.state = 'running'
        self.resume_count += 1
        self._observer.near_counts = {name: 0 for name in DIRECTIONS}
        return self._result('resume', 'obstacle_cleared_resume_same_target')
