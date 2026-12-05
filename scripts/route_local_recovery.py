#!/usr/bin/env python3
"""Bounded sparse-range recovery proposals. Pure Python: no IO or motion output.

This is a reactive policy, NOT a collision-free-space or swept-volume proof.
Four point ranges cannot observe the whole body, corners, or moving obstacles.
The executor owns stop confirmation, steering, live braking, cancellation and
the original route authorization. It may execute only a returned candidate,
then report the *measured* result with ``record_step`` before planning again.
``fresh_valid`` must already exclude stale/invalid samples. Distinct source
sample IDs are additionally required to release the original approach.
"""
import copy
import hashlib
import json
import math


POLICY = {'version': 1, 'max_step_m': .20, 'max_path_m': 1.,
          'max_steps': 8, 'speed_m_s': .05, 'max_time_s': 90.}
DIRECTIONS = ('front', 'right', 'rear', 'left')
VECTORS = {'front': (1., 0.), 'right': (0., -1.),
           'rear': (-1., 0.), 'left': (0., 1.)}
OPPOSITE = {'front': 'rear', 'rear': 'front', 'left': 'right', 'right': 'left'}
EVIDENCE = 'bounded_sparse_range_reactive'
POINT_MEMORY_MARGIN_M = .025
INCIDENT_RETREAT_LIMIT_M = .20
SIDE_RETRY_COOLDOWN_S = .5


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def _pose(odom):
    if not isinstance(odom, dict):
        raise ValueError('invalid_odometry')
    values = [odom.get(k) for k in ('x_m', 'y_m', 'yaw_rad')]
    if not all(_finite(v) for v in values):
        raise ValueError('invalid_odometry')
    if odom.get('valid') is False or odom.get('online') is False:
        raise ValueError('invalid_odometry')
    if 'path_m' in odom and (not _finite(odom['path_m']) or odom['path_m'] < 0.):
        raise ValueError('invalid_odometry_path')
    return tuple(float(v) for v in values)


def _world(vector, yaw):
    x, y = vector
    return (x*math.cos(yaw)-y*math.sin(yaw),
            x*math.sin(yaw)+y*math.cos(yaw))


def _dot(a, b):
    return a[0]*b[0]+a[1]*b[1]


def _angle(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def segment_hits_point_memory(start_pose, target_xy, obstacle_xy,
                              footprint_length_m, footprint_width_m):
    """A remembered point intersects a fixed-heading rectangular body sweep.

    Equivalent to a center-line segment against the point's Minkowski rectangle.
    This checks only a remembered point estimate; it proves nothing about the
    unobserved scene. The 25 mm margin is a local planning allowance, not a
    statement that sensor extrinsics/odometry have been calibrated to 25 mm.
    """
    origin = _world((start_pose[0]-obstacle_xy[0], start_pose[1]-obstacle_xy[1]), -start_pose[2])
    delta = _world((target_xy[0]-start_pose[0], target_xy[1]-start_pose[1]), -start_pose[2])
    extents = (footprint_length_m*.5+POINT_MEMORY_MARGIN_M,
               footprint_width_m*.5+POINT_MEMORY_MARGIN_M)
    lower, upper = 0., 1.
    for position, movement, extent in zip(origin, delta, extents):
        if abs(movement) < 1e-12:
            if abs(position) > extent:
                return False
            continue
        entry, leave = sorted(((-extent-position)/movement, (extent-position)/movement))
        lower, upper = max(lower, entry), min(upper, leave)
        if lower > upper:
            return False
    return True


class LocalRecoveryPlanner:
    """One instance per route; budgets and failed regions span its incidents.

    ``plan`` returns action=select/rejoin/hold and an ordered candidate list.
    Each candidate's dx/dy is BODY-frame translation; its target pose is world
    frame. No candidate rotates. Optional ``incident_memory`` restores only a
    memory returned by this class; callers should normally retain the instance.
    A different original goal, or a new call after rejoin, starts a new incident
    without resetting the route's cumulative step/path/active-time budgets.
    """
    def __init__(self):
        self.memory = {'version': 1, 'steps': 0, 'path_m': 0., 'active_time_s': 0.,
                       'active': False, 'incident': None, 'history': [],
                       'failed_regions': [], 'visited': [], 'last_now': None,
                       'obstacle_points_xy': [], 'point_memory': [],
                       'point_retirement_audit': [], 'identity': None, 'fault': None}
        self._candidates = {}

    def _result(self, action, reason, candidates=None):
        return {'action': action, 'reason': reason, 'candidates': candidates or [],
                'memory': copy.deepcopy(self.memory), 'policy': dict(POLICY),
                'evidence': EVIDENCE, 'space_verified_clear': False,
                'swept_clearance_verified': False, 'preserve_task': True}

    def _reset_point_sequences(self):
        for point in self.memory['point_memory']:
            if point.get('active', True):
                point['clear_count'] = 0
                point['clear_samples'] = []
        retry = (self.memory.get('incident') or {}).get('side_retry')
        if retry:
            retry['clear_count'] = 0
            retry['clear_source_stamps'] = []

    def _clock(self, now):
        if not _finite(now):
            raise ValueError('invalid_clock')
        previous = self.memory['last_now']
        if previous is not None:
            if now < previous:
                raise ValueError('clock_regressed')
            if self.memory['active']:
                self.memory['active_time_s'] += now-previous
        self.memory['last_now'] = float(now)

    def _budget_reason(self):
        if self.memory['steps'] >= POLICY['max_steps']:
            return 'recovery_step_budget'
        if self.memory['path_m'] >= POLICY['max_path_m']-.005:
            return 'recovery_path_budget'
        if self.memory['active_time_s'] >= POLICY['max_time_s']:
            return 'recovery_time_budget'
        return None

    def _restore(self, memory):
        if memory is None or self.memory['last_now'] is not None:
            return
        required = set(self.memory)-{'obstacle_points_xy', 'point_memory', 'point_retirement_audit'}
        if not isinstance(memory, dict) or not required.issubset(memory) or memory.get('version') != 1:
            raise ValueError('invalid_incident_memory')
        if (type(memory['steps']) is not int or memory['steps'] < 0
                or any(not _finite(memory[k]) or memory[k] < 0
                       for k in ('path_m', 'active_time_s'))
                or type(memory['active']) is not bool
                or any(not isinstance(memory[k], list)
                       for k in ('history', 'failed_regions', 'visited'))):
            raise ValueError('invalid_incident_memory')
        self.memory = copy.deepcopy(memory)
        self.memory.setdefault('obstacle_points_xy', [])
        # Old point-only memories have no ray provenance. Preserve their
        # exclusions; never invent the missing evidence needed to retire them.
        self.memory.setdefault('point_memory', [dict(point_xy=list(point), active=True,
            direction=None, observation_yaw_rad=None, face_offset_m=None,
            provenance='legacy_unknown', clear_count=0, last_source_stamp=None,
            last_range_m=None, clear_samples=[])
            for point in self.memory['obstacle_points_xy']])
        self.memory.setdefault('point_retirement_audit', [])

    def _begin(self, pose, goal, readings, valid, blocked, length, width, now, sample_ids):
        vector = (goal[0]-pose[0], goal[1]-pose[1])
        approach = max(DIRECTIONS, key=lambda d: _dot(_world(VECTORS[d], pose[2]), vector))
        usable = [d for d in (blocked or []) if d in DIRECTIONS]
        direction = min(usable, key=lambda d: readings.get(d, math.inf)) if usable else approach
        forward = _world(VECTORS[direction], pose[2])
        distance = readings.get(direction) if direction in valid else None
        # Outer-face assumption is explicitly an estimate, not calibrated extrinsics.
        face = .5*(length if direction in ('front', 'rear') else width)
        hit = ([pose[0]+forward[0]*(face+distance), pose[1]+forward[1]*(face+distance)]
               if distance is not None else None)
        if hit is not None and not any(math.dist(hit, old) < .05
                                       for old in self.memory['obstacle_points_xy']):
            self.memory['obstacle_points_xy'].append(hit)
            self.memory['obstacle_points_xy'] = self.memory['obstacle_points_xy'][-32:]
            self.memory['point_memory'].append(dict(point_xy=list(hit), active=True,
                direction=direction, observation_yaw_rad=pose[2], face_offset_m=face,
                provenance='footprint_face_assumption_not_calibrated_extrinsics',
                created_monotonic_s=float(now), original_source_stamp=(sample_ids or {}).get(direction),
                clear_count=0, last_source_stamp=(sample_ids or {}).get(direction),
                last_range_m=distance, clear_samples=[]))
            self.memory['point_memory'] = self.memory['point_memory'][-32:]
        self.memory['incident'] = {'start_pose': list(pose), 'original_goal_xy': list(goal),
            'start_goal_distance_m': math.dist(pose[:2], goal), 'blocked_direction': direction,
            'approach_world': list(forward), 'obstacle_world_xy_estimate': hit,
            'obstacle_estimate_source': 'footprint_face_assumption_not_calibrated_extrinsics',
            'side_direction': None, 'clear_counts': dict.fromkeys(DIRECTIONS, 0),
            'sample_ids': dict.fromkeys(DIRECTIONS), 'sample_values': dict.fromkeys(DIRECTIONS),
            'retreated_m': 0., 'lateral_m': 0., 'net_progress_m': 0.,
            'start_step': self.memory['steps'], 'retreat_path_m': 0.,
            'side_retry': None, 'side_retry_used': False}
        self.memory['active'] = True
        self.memory['visited'].append(list(pose[:2]))
        self.memory['visited'] = self.memory['visited'][-32:]

    def _retire_observed_points(self, pose, readings, valid, sample_ids, length, width, now):
        """Retire only an old point superseded by three farther same-ray samples.

        This does not label a corridor free. A displaced/narrow ray cannot erase
        an old point, and unknown data or changed geometry cannot supply proof.
        The retained audit records the exact source stamps and ray residuals.
        """
        for point in self.memory['point_memory']:
            if not point.get('active', True):
                continue
            direction = point.get('direction')
            old_yaw, old_face = point.get('observation_yaw_rad'), point.get('face_offset_m')
            stamp = (sample_ids or {}).get(direction)
            def reset():
                point['clear_count'] = 0
                point['clear_samples'] = []
            if (direction not in DIRECTIONS or not _finite(old_yaw) or not _finite(old_face)
                    or direction not in valid or not _finite(stamp) or stamp <= 0):
                reset()
                continue
            value = readings[direction]
            old_stamp = point.get('last_source_stamp')
            if old_stamp is not None:
                if not _finite(old_stamp) or stamp < old_stamp:
                    reset()
                    continue
                if stamp == old_stamp:
                    if value != point.get('last_range_m'):
                        reset()  # Conflicting data cannot count as a new sample.
                    # A robot moving off the ray invalidates a partial sequence
                    # even when the receiver has not produced a new sample yet.
                    local = _world((point['point_xy'][0]-pose[0],
                                    point['point_xy'][1]-pose[1]), -pose[2])
                    ray = VECTORS[direction]
                    cross = abs(_dot(local, (-ray[1], ray[0])))
                    face = .5*(length if direction in ('front', 'rear') else width)
                    if (cross > .02 or _angle(pose[2], old_yaw) > math.radians(1.)
                            or abs(face-old_face) > 1e-6):
                        reset()
                    continue
            point['last_source_stamp'] = stamp
            point['last_range_m'] = value
            local = _world((point['point_xy'][0]-pose[0], point['point_xy'][1]-pose[1]), -pose[2])
            ray = VECTORS[direction]
            cross = abs(_dot(local, (-ray[1], ray[0])))
            face = .5*(length if direction in ('front', 'rear') else width)
            expected_range = _dot(local, ray)-face
            heading_delta = _angle(pose[2], old_yaw)
            if (cross > .02 or heading_delta > math.radians(1.) or abs(face-old_face) > 1e-6
                    or expected_range <= 0 or value < expected_range+.10):
                reset()
                continue
            point['clear_count'] = min(3, point.get('clear_count', 0)+1)
            point['clear_samples'].append(dict(source_stamp=stamp, observed_range_m=value,
                old_point_range_m=expected_range, perpendicular_error_m=cross,
                heading_error_rad=heading_delta, monotonic_s=float(now)))
            point['clear_samples'] = point['clear_samples'][-3:]
            if point['clear_count'] == 3:
                point['active'] = False
                point['retired_monotonic_s'] = float(now)
                point['retired_reason'] = 'three_new_same_ray_samples_observe_at_least_10cm_beyond_old_point'
                audit = dict(point_xy=list(point['point_xy']), direction=direction,
                    original_source_stamp=point.get('original_source_stamp'),
                    reason=point['retired_reason'], samples=copy.deepcopy(point['clear_samples']),
                    monotonic_s=float(now), space_verified_clear=False)
                self.memory['point_retirement_audit'].append(audit)
                self.memory['point_retirement_audit'] = self.memory['point_retirement_audit'][-32:]
        self.memory['obstacle_points_xy'] = [list(p['point_xy']) for p in self.memory['point_memory']
                                            if p.get('active', True)]

    def _restore_incident_retreat(self, incident):
        if 'retreat_path_m' not in incident:
            # Legacy records did not tag the incident. Counting all retained
            # route history is conservative; net position must never reset the
            # amount of actual retreat that has already been consumed.
            history = self.memory['history'][incident.get('start_step', 0):]
            incident['retreat_path_m'] = sum(item.get('actual_distance_m', 0.) for item in history
                if item.get('direction') == OPPOSITE[incident['blocked_direction']])
            incident['retreat_accounting_source'] = 'legacy_actual_step_history'
        incident.setdefault('side_retry', None)
        incident.setdefault('side_retry_used', False)

    def _retry_ready(self, incident, readings, valid, stamps, thresholds, now):
        """One retry only, after fresh evidence following an explicit dropout.

        The first post-failure valid source stamp is a baseline, not a clear
        sample. Three strictly later samples and a cooldown are needed. A
        missing/near/conflicting observation interrupts this sequence.
        """
        retry = incident['side_retry']
        if retry.get('state') == 'exhausted':
            return False, 'transient_side_retry_exhausted'
        direction = retry['direction']
        stamp = (stamps or {}).get(direction)
        def reset():
            retry['clear_count'] = 0
            retry['clear_source_stamps'] = []
        if direction not in valid or not _finite(stamp) or stamp <= 0:
            reset()
            return False, 'waiting_for_side_range_recovery'
        value = readings[direction]
        old = retry.get('last_source_stamp')
        if old is None:
            retry['baseline_source_stamp'] = retry['last_source_stamp'] = stamp
            retry['last_range_m'] = value
            reset()
            return False, 'waiting_for_side_range_recovery'
        if stamp < old or (stamp == old and value != retry.get('last_range_m')):
            reset()
            return False, 'waiting_for_side_range_recovery'
        if stamp > old:
            retry['last_source_stamp'] = stamp
            retry['last_range_m'] = value
            if value >= thresholds[direction]:
                retry['clear_count'] = min(3, retry['clear_count']+1)
                retry['clear_source_stamps'].append(stamp)
                retry['clear_source_stamps'] = retry['clear_source_stamps'][-3:]
            else:
                reset()
        if value < thresholds[direction]:
            reset()
        ready = retry['clear_count'] >= 3 and now-retry['failed_monotonic_s'] >= SIDE_RETRY_COOLDOWN_S
        retry['state'] = 'ready' if ready else 'waiting_samples'
        return ready, 'side_range_recovered_retry_once' if ready else 'waiting_for_side_range_recovery'

    def plan(self, odom, readings_m, fresh_valid, original_goal_xy,
             incident_memory=None, footprint_length_m=.60, footprint_width_m=.60,
             *, now=None, blocked_directions=None, range_sample_ids=None):
        """Observe fresh feedback and propose; this method never accepts a step.

        ``range_sample_ids`` maps directions to distinct monotonic sensor stamps.
        Repeated GUI/control polls cannot count as new clearance observations.
        Missing IDs allow low-speed retreat/side proposals but never rejoin.
        Invalid dimensions (including None) hold; they must be supplied from a
        configuration whose hardware dimensions the executor has checked.
        """
        self._candidates = {}
        try:
            self._restore(incident_memory)
            pose = _pose(odom)
            if (not isinstance(original_goal_xy, (list, tuple)) or len(original_goal_xy) != 2
                    or not all(_finite(v) for v in original_goal_xy)):
                raise ValueError('invalid_original_goal')
            goal = tuple(float(v) for v in original_goal_xy)
            if not all(_finite(v) and .2 <= v <= 2.
                       for v in (footprint_length_m, footprint_width_m)):
                self._reset_point_sequences()
                return self._result('hold', 'footprint_dimensions_unavailable')
            if now is None:
                now = odom.get('monotonic_s')
            self._clock(now)
            identity = [odom.get(k) for k in ('boot_id', 'session_id', 'calibration_id', 'gap_count')]
            if self.memory['identity'] is not None and identity != self.memory['identity']:
                raise ValueError('odometry_identity_or_gap_changed')
            self.memory['identity'] = identity
            readings = {d: float(v) for d, v in (readings_m or {}).items()
                        if d in DIRECTIONS and _finite(v) and 0. <= v <= 4.}
            valid = set(fresh_valid or ()).intersection(readings).intersection(DIRECTIONS)
            if self.memory['fault']:
                return self._result('hold', self.memory['fault'])
            budget = self._budget_reason()
            if budget:
                return self._result('hold', budget)
            if any(readings[d] < .12 for d in valid):
                self._reset_point_sequences()
                return self._result('hold', 'range_below_12cm')
            incident = self.memory['incident']
            if (not self.memory['active'] or incident is None
                    or math.dist(goal, incident['original_goal_xy']) > .01):
                self._begin(pose, goal, readings, valid, blocked_directions,
                            footprint_length_m, footprint_width_m, now, range_sample_ids)
                incident = self.memory['incident']
            if _angle(pose[2], incident['start_pose'][2]) > math.radians(3.):
                raise ValueError('recovery_heading_changed')
            blocked = incident['blocked_direction']
            self._restore_incident_retreat(incident)
            thresholds = {d: max(.55, .5*(footprint_length_m
                            if d in ('front', 'rear') else footprint_width_m)+.25)
                          for d in DIRECTIONS}
            for direction in DIRECTIONS:
                stamp = (range_sample_ids or {}).get(direction)
                if direction not in valid or stamp is None:
                    incident['clear_counts'][direction] = 0
                    continue
                old = incident['sample_ids'][direction]
                if stamp == old:
                    if readings[direction] != incident['sample_values'][direction]:
                        incident['clear_counts'][direction] = 0
                    continue
                if (_finite(stamp) and _finite(old) and stamp < old):
                    incident['clear_counts'][direction] = 0
                    continue
                incident['sample_ids'][direction] = stamp
                incident['sample_values'][direction] = readings[direction]
                incident['clear_counts'][direction] = (min(3, incident['clear_counts'][direction]+1)
                    if readings[direction] >= thresholds[direction] else 0)
            delta = (pose[0]-incident['start_pose'][0], pose[1]-incident['start_pose'][1])
            forward = incident['approach_world']
            lateral = abs(_dot(delta, (-forward[1], forward[0])))
            advance = _dot(delta, forward)
            progress = incident['start_goal_distance_m']-math.dist(pose[:2], goal)
            incident.update(retreated_m=max(0., -advance), lateral_m=lateral,
                            net_progress_m=progress)
            lateral_done = lateral >= .13
            clear = incident['clear_counts'][blocked] >= 3
            self._retire_observed_points(pose, readings, valid, range_sample_ids,
                                        footprint_length_m, footprint_width_m, now)
            def remembered_hit(start, end):
                return any(segment_hits_point_memory(start, end, point,
                    footprint_length_m, footprint_width_m) for point in self.memory['obstacle_points_xy'])
            rejoin_blocked = remembered_hit(pose, goal)
            incident['rejoin_blocked_by_point_memory'] = rejoin_blocked
            retry = incident['side_retry']
            if retry:
                retry_ready, retry_reason = self._retry_ready(incident, readings, valid,
                    range_sample_ids, thresholds, now)
                if not retry_ready:
                    return self._result('hold', retry_reason)
            if lateral_done and clear and advance >= .03 and progress >= .02 and not rejoin_blocked:
                self.memory['active'] = False
                return self._result('rejoin', 'lateral_clearance_and_measured_goal_progress')
            if (not retry and lateral_done and blocked in valid and readings[blocked] >= thresholds[blocked]
                    and not clear):
                # Wait at this position for real source samples. Continuing to
                # sidestep during sampling overshoots small-goal recoveries.
                return self._result('hold', 'awaiting_distinct_clear_samples')

            perpendicular = [d for d in DIRECTIONS if _dot(VECTORS[d], VECTORS[blocked]) == 0]
            if incident['side_direction']:
                perpendicular = [incident['side_direction']]
            else:
                perpendicular.sort(key=lambda d: (-readings.get(d, -1.),
                    math.dist((pose[0]+.15*_world(VECTORS[d], pose[2])[0],
                               pose[1]+.15*_world(VECTORS[d], pose[2])[1]), goal)))
            retreat = OPPOSITE[blocked]
            retreat_remaining = max(0., INCIDENT_RETREAT_LIMIT_M-incident['retreat_path_m'])
            choices = []
            # Once lateral displacement exists, never undo it by alternating sides.
            if retry:
                choices = [(retry['direction'], retry['remaining_distance_m'], 'retry_side_after_fresh_range_recovery')]
            elif not lateral_done:
                if advance > -.10 and readings.get(blocked, -1.) < .45 and retreat_remaining >= .05-1e-9:
                    choices.append((retreat, min(.15, retreat_remaining), 'retreat_from_original_approach'))
                choices += [(d, .15, 'lateral_probe') for d in perpendicular]
                if ((not choices or choices[0][0] != retreat) and retreat_remaining >= .05-1e-9
                        and readings.get(blocked, -1.) < .45):
                    choices.append((retreat, min(.10, retreat_remaining), 'bounded_retreat_fallback'))
            elif clear:
                # Probe forward in bounded steps before releasing the route. Merely
                # retreating increases a front ray but cannot authorize resumption.
                side_choices = [(d, .15, 'lateral_to_avoid_remembered_obstacle') for d in perpendicular]
                if rejoin_blocked and advance >= .03 and progress >= .02:
                    choices += side_choices
                choices.append((blocked, .15, 'advance_after_lateral_clearance'))
                # A clear narrow forward ray does not erase the original hit.
                # If its body sweep is excluded, a side option can still work.
                if not (rejoin_blocked and advance >= .03 and progress >= .02):
                    choices += side_choices
            else:
                choices += [(d, .15, 'extend_lateral_probe') for d in perpendicular]

            candidates = []
            remaining = POLICY['max_path_m']-self.memory['path_m']
            for direction, requested, reason in choices:
                if direction not in valid:
                    continue  # Missing is not free and is never an executable option.
                step = min(requested, POLICY['max_step_m'], remaining)
                if step < .05-1e-9:
                    continue
                threshold = thresholds[direction]
                if readings[direction] < max(threshold, step+.35):
                    continue
                if any(not item.get('resolved', False) and item['direction'] == direction
                       and math.dist(pose[:2], item['point']) < .20
                       and not (retry and item.get('id') == retry['failure_id'])
                       for item in self.memory['failed_regions']):
                    continue
                world = _world(VECTORS[direction], pose[2])
                target = [pose[0]+step*world[0], pose[1]+step*world[1], pose[2]]
                if remembered_hit(pose, target):
                    continue
                if any(math.dist(pose[:2], point) > .01 and math.dist(target[:2], point) < .055
                       for point in self.memory['visited']):
                    continue
                payload = [self.memory['steps'], list(pose), target, direction, now]
                ident = hashlib.sha256(json.dumps(payload, separators=(',', ':')).encode()).hexdigest()[:20]
                candidate = {'id': ident, 'dx_m': step*VECTORS[direction][0],
                    'dy_m': step*VECTORS[direction][1], 'distance_m': step,
                    'speed_limit_m_s': POLICY['speed_m_s'], 'executable': True,
                    'evidence': EVIDENCE, 'reason': reason, 'direction': direction,
                    'target_pose_xyyaw': target, 'start_pose_xyyaw': list(pose),
                    'space_verified_clear': False, 'swept_clearance_verified': False,
                    'remembered_point_body_sweep_clear': True,
                    'rejoin_segment_clear_of_remembered_points': not remembered_hit(target, goal),
                    'observed_range_m': readings[direction], 'required_range_m': threshold,
                    'unknowns': ['body_corners_and_full_swept_volume_not_observed'],
                    'snapshot_monotonic_s': float(now),
                    'start_path_m': odom.get('path_m')}
                if retry:
                    candidate['retry_of_failure_id'] = retry['failure_id']
                    candidate['retry_clear_source_stamps'] = list(retry['clear_source_stamps'])
                candidates.append(candidate)
                self._candidates[ident] = copy.deepcopy(candidate)
            if candidates:
                return self._result('select', candidates[0]['reason'], candidates)
            reason = ('waiting_for_clear_side_after_retreat_limit'
                      if not lateral_done and retreat_remaining < .05-1e-9
                      else 'awaiting_distinct_clear_samples' if lateral_done and blocked in valid
                      and readings[blocked] >= thresholds[blocked] and not clear
                      else 'no_fresh_clear_untried_direction')
            return self._result('hold', reason)
        except (ValueError, TypeError, KeyError) as error:
            self.memory['fault'] = str(error)
            return self._result('hold', self.memory['fault'])

    observe = plan

    def record_step(self, candidate_id, odom, now=None, succeeded=True, failure_reason=None):
        """Account for a completed/interrupted step using measured displacement.

        Failure consumes a step and actual path too. Unknown/stale candidate IDs
        raise ValueError; only the latest plan's enumerated candidates are legal.
        The executor must independently enforce the live distance/time limits.
        Only an explicit ``failure_reason='transient_range_missing'`` permits
        one extra lateral attempt in this incident, after renewed live samples.
        """
        if candidate_id not in self._candidates:
            raise ValueError('unknown_or_expired_candidate')
        candidate = self._candidates[candidate_id]
        pose = _pose(odom)
        self._clock(odom.get('monotonic_s') if now is None else now)
        identity = [odom.get(k) for k in ('boot_id', 'session_id', 'calibration_id', 'gap_count')]
        if identity != self.memory['identity']:
            self.memory['fault'] = 'odometry_identity_or_gap_changed'
        start = candidate['start_pose_xyyaw']
        distance = math.dist(start[:2], pose[:2])
        path = odom.get('path_m')
        if _finite(path) and _finite(candidate['start_path_m']):
            if path < candidate['start_path_m']-.001:
                self.memory['fault'] = 'odometry_path_regressed'
            else:
                distance = max(distance, path-candidate['start_path_m'])
        self.memory['steps'] += 1
        self.memory['path_m'] += distance
        if distance > candidate['distance_m']+.04 or _angle(pose[2], start[2]) > math.radians(3.):
            self.memory['fault'] = 'measured_step_exceeded_envelope'
            succeeded = False
        reached = math.dist(pose[:2], candidate['target_pose_xyyaw'][:2]) <= .025
        succeeded = succeeded is True and reached and self.memory['fault'] is None
        incident = self.memory['incident']
        self._restore_incident_retreat(incident)
        if candidate['direction'] == OPPOSITE[incident['blocked_direction']]:
            incident['retreat_path_m'] += distance
            if incident['retreat_path_m'] > INCIDENT_RETREAT_LIMIT_M+.005:
                self.memory['fault'] = self.memory['fault'] or 'incident_retreat_limit_exceeded'
                succeeded = False
        if candidate.get('retry_of_failure_id') is not None:
            incident['side_retry_used'] = True
        lateral = _dot(VECTORS[candidate['direction']], VECTORS[incident['blocked_direction']]) == 0
        if lateral and math.dist(start[:2], pose[:2]) >= .03 and incident['side_direction'] is None:
            incident['side_direction'] = candidate['direction']
        if not succeeded:
            failure_id = self.memory['steps']
            self.memory['failed_regions'].append({'id': failure_id, 'direction': candidate['direction'],
                'point': list(start[:2]), 'failure_reason': failure_reason, 'resolved': False})
            self.memory['failed_regions'] = self.memory['failed_regions'][-32:]
            if candidate.get('retry_of_failure_id') is not None:
                incident['side_retry']['state'] = 'exhausted'
                incident['side_retry']['last_failure_reason'] = failure_reason
            elif lateral and failure_reason == 'transient_range_missing' and self.memory['fault'] is None:
                direction = candidate['direction']
                incident['side_direction'] = direction
                moved_vector = (pose[0]-start[0], pose[1]-start[1])
                moved_toward_target = max(0., _dot(moved_vector, _world(VECTORS[direction], start[2])))
                incident['side_retry'] = dict(failure_id=failure_id, direction=direction,
                    failed_monotonic_s=self.memory['last_now'],
                    state='exhausted' if incident['side_retry_used'] else 'waiting_samples',
                    remaining_distance_m=max(.05, candidate['distance_m']-moved_toward_target),
                    last_source_stamp=None, clear_count=0, clear_source_stamps=[])
        elif candidate.get('retry_of_failure_id') is not None:
            for item in self.memory['failed_regions']:
                if item.get('id') == candidate['retry_of_failure_id']:
                    item['resolved'] = True
            incident['last_side_retry'] = dict(incident['side_retry'], state='completed')
            incident['side_retry'] = None
        self.memory['visited'].append(list(pose[:2]))
        self.memory['visited'] = self.memory['visited'][-32:]
        self.memory['history'].append({'candidate_id': candidate_id, 'direction': candidate['direction'],
            'succeeded': succeeded, 'actual_distance_m': distance, 'end_pose': list(pose),
            'failure_reason': failure_reason, 'retry_of_failure_id': candidate.get('retry_of_failure_id')})
        self.memory['history'] = self.memory['history'][-POLICY['max_steps']:]
        self._candidates = {}
        return copy.deepcopy(self.memory)
