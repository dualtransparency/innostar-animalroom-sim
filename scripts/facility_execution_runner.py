"""Deterministic Facility task runner; all I/O is injected by its caller.

Importing or constructing this module does not open devices, ROS, IPC, a model
API or a physical client. Review is read-only; only explicit ``start`` authorizes
dispatch. A caller must inject actual rehearsal and compiled-preview validators.

Adapter protocol (all methods must return promptly):
  prepare(index, operation, observation, binding) -> preparation receipt
  poll(receipt, binding) -> normalized feedback
  execute(prepared_feedback, binding) -> execution receipt
  stop(receipt, binding) -> own-execution stop request (not a stop proof)
  capture(operation, observation, binding) -> {available, ...} (optional)

Receipts and feedback carry fresh monotonic_s and bind task_hash/run_id/operation_id/alignment_hash and
backend session_id/request_id. A prepared program and execution receipt also
bind plan_hash. A physical adapter must obtain those backend identities from
the actual client. It must never label another request's terminal state as ours.
``poll`` phases: preparing, ready, running, paused, blocked, recovering, completed, failed,
cancelled, stopped. Completion requires completed=True and stop_confirmed=True.
Extended turns may set needs_repeat=True; the absolute goal never changes.

The backend owns collision response, steering and geofence enforcement during
each operation. This supervisor neither creates velocity commands nor replaces
that faster control loop. A camera mismatch has no effect on lab navigation.
"""
from __future__ import annotations

import copy
import math
import re
import time
import uuid


KINDS = frozenset(('navigate', 'aim', 'gesture', 'dwell', 'capture', 'door_checkpoint'))
MOTION_KINDS = frozenset(('navigate', 'aim', 'gesture'))
TERMINAL = frozenset(('completed', 'cancelled', 'failed', 'needs_replan', 'requires_intervention'))
BINDING_KEYS = ('task_hash', 'run_id', 'operation_id', 'alignment_hash')
IDENTITY_KEYS = ('boot_id', 'session_id', 'calibration_id')
# A pedestrian pause gets 20 s; an active local detour inherits the backend's
# finite 90 s allowance. The supervisor still caps combined incidents at 120 s
# and the complete operation at 180 s, so neither state can loop indefinitely.
DEFAULT_LIMITS = dict(observation_age_s=.5, prepare_timeout_s=15., action_timeout_s=180.,
                      blocked_timeout_s=20., recovery_timeout_s=90., total_blocked_s=120., max_blocked_events=4,
                      feedback_timeout_s=1.5,
                      stop_timeout_s=10., no_progress_timeout_s=12., max_repeats=4,
                      start_position_m=.01, start_yaw_rad=.02,
                      arrival_position_m=.02, arrival_yaw_rad=math.radians(2.))


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _text(value):
    return isinstance(value, str) and 0 < len(value) <= 256


def _pose(value):
    return isinstance(value, (list, tuple)) and len(value) == 3 and all(_finite(x) for x in value)


def _reason(value):
    value = re.sub(r'\bsk-[A-Za-z0-9_-]{8,}', '[REDACTED]', str(value))
    return re.sub(r'(?i)Bearer\s+[^\s"\']+', 'Bearer [REDACTED]', value)[:500]


class ExecutionRunnerError(ValueError):
    pass


class FacilityExecutionRunner:
    """A single reviewed task, with explicit start and no automatic restart.

    ``review_fn(task, alignment, observation)`` must run the real task rehearsal
    and return passed=True plus exact task_hash/alignment_hash. It is never an
    argument supplied by a UI checkbox or a model.

    ``preview_validator(task, operation, prepared_feedback, binding)`` must
    validate/sample the *actual prepared backend program* and return passed=True,
    its exact plan_hash, and every binding key. Only after it succeeds may the
    adapter mark that same program previewed and execute it. The optional
    observation_validator checks additional deployment facts such as geofences.
    """

    def __init__(self, task, alignment, adapter, *, review_fn, preview_validator,
                 clock=time.monotonic, task_validator=None, observation_validator=None,
                 limits=None):
        if not callable(review_fn) or not callable(preview_validator):
            raise ExecutionRunnerError('Real rehearsal and compiled-preview validators are required')
        if task_validator is None:
            from facility_execution import validate_task
            task_validator = validate_task
        self.task = copy.deepcopy(task_validator(copy.deepcopy(task)))
        if (not isinstance(self.task, dict) or self.task.get('kind') != 'facility_execution_task'
                or not _text(self.task.get('task_hash')) or self.task.get('profile_id') not in ('lab', 'animalroom')):
            raise ExecutionRunnerError('Invalid execution task')
        operations = self.task.get('operations')
        if (not isinstance(operations, list) or not 1 <= len(operations) <= 512
                or any(not isinstance(op, dict) or op.get('kind') not in KINDS or not _text(op.get('id')) for op in operations)
                or len({op['id'] for op in operations}) != len(operations)):
            raise ExecutionRunnerError('Task needs distinct, supported operations')
        self.alignment = copy.deepcopy(alignment)
        if (not isinstance(alignment, dict) or not _text(alignment.get('alignment_hash'))
                or alignment['alignment_hash'] != self.task.get('alignment_hash')
                or alignment.get('profile_id') != self.task['profile_id']
                or alignment.get('profile_hash') != self.task.get('profile', {}).get('profile_hash')
                or not _pose(alignment.get('map_anchor_xyyaw')) or not _pose(alignment.get('odom_anchor_xyyaw'))):
            raise ExecutionRunnerError('Task and confirmed alignment differ')
        self.identity = copy.deepcopy(alignment.get('odometry_identity'))
        if (not isinstance(self.identity, dict) or set(self.identity) != set(IDENTITY_KEYS)
                or any(not _text(self.identity.get(key)) for key in IDENTITY_KEYS)):
            raise ExecutionRunnerError('Alignment needs an odometry identity')
        self.adapter, self.review_fn, self.preview_validator = adapter, review_fn, preview_validator
        self.observation_validator, self.clock = observation_validator or self._default_observation_validator, clock
        self.limits = dict(DEFAULT_LIMITS)
        if limits:
            if set(limits)-set(self.limits):
                raise ExecutionRunnerError('Unknown execution limit')
            self.limits.update(limits)
        for key, value in self.limits.items():
            if not _finite(value) or value <= 0:
                raise ExecutionRunnerError('Execution limits must be finite and positive')
        for key in ('max_repeats', 'max_blocked_events'):
            if type(self.limits[key]) is not int or self.limits[key] > 16:
                raise ExecutionRunnerError('Discrete execution limit is invalid')
        if self.limits['observation_age_s'] > .5:
            raise ExecutionRunnerError('Observation freshness cannot exceed 0.5 s')
        self.state, self.reason = 'draft', 'Review the execution strategy before starting'
        self.run_id = None
        self.index = 0
        self._review = self._review_pose = None
        self._last_now = None
        self._receipt = self._prepared = None
        self._phase_started = self._action_started = None
        self._stop_target = self._stop_reason = None
        self._blocked_started = None
        self._recovery_started = self._obstacle_wait_started = None
        self._total_blocked = 0.
        self._blocked_events = 0
        self._progress = None
        self._progress_at = None
        self._feedback_at = None
        self._repeat_count = 0
        self._dispatch_error = None
        self._started = self._execute_attempted = False
        self._execution_receipt_valid = False
        self._capture_started = False
        self.completed_operations = []
        self.events = []

    @staticmethod
    def _default_observation_validator(task, alignment, observation, now):
        from facility_execution import validate_alignment, odom_to_map, point_clear
        validate_alignment(alignment, observation, now_ns=int(now*1e9))
        if task['profile_id'] == 'lab' and not point_clear(task['geofence'], odom_to_map(alignment, observation['pose_xyyaw'])):
            raise ExecutionRunnerError('Current footprint is outside the confirmed lab boundary')

    def _now(self):
        now = self.clock()
        if not _finite(now) or now < 0 or self._last_now is not None and now < self._last_now:
            raise ExecutionRunnerError('Execution clock regressed or is invalid')
        self._last_now = now
        return now

    def _event(self, name, **values):
        self.events.append(dict(event=name, operation_id=self.operation.get('id') if self.operation else None,
                                monotonic_s=self._last_now, **values))
        self.events = self.events[-256:]

    @property
    def operation(self):
        return copy.deepcopy(self.task['operations'][self.index]) if self.index < len(self.task['operations']) else None

    def _binding(self):
        return dict(task_hash=self.task['task_hash'], run_id=self.run_id,
                    operation_id=self.operation['id'] if self.operation else None,
                    alignment_hash=self.alignment['alignment_hash'], profile_id=self.task['profile_id'])

    def _check_observation(self, observation, now, *, stationary=False, moving=False):
        if not isinstance(observation, dict) or observation.get('valid') is not True or not _pose(observation.get('pose_xyyaw')):
            raise ExecutionRunnerError('Fresh measured odometry is required')
        stamp = observation.get('captured_monotonic_s')
        if not _finite(stamp) or not 0 <= now-stamp <= self.limits['observation_age_s']:
            raise ExecutionRunnerError('Measured odometry is stale or future dated')
        if observation.get('odometry_identity') != self.identity:
            raise ExecutionRunnerError('Odometry session or calibration changed; align again')
        if stationary and observation.get('stationary') is not True:
            raise ExecutionRunnerError('Measured stationary pose is required')
        if (moving and self.task.get('profile', {}).get('range_policy', 'required') == 'required'
                and observation.get('ranges_available') is not True):
            raise ExecutionRunnerError('Navigation range feedback is unavailable')
        if self.observation_validator:
            self.observation_validator(copy.deepcopy(self.task), copy.deepcopy(self.alignment),
                                       copy.deepcopy(observation), now)
        return copy.deepcopy(observation)

    def review(self, observation):
        """Invoke a real read-only rehearsal callback; never prepare or execute."""
        if self._started or self.state not in ('draft', 'ready'):
            raise ExecutionRunnerError('This run has started; create and review a new task')
        now = self._now()
        observation = self._check_observation(observation, now, stationary=True)
        actual, anchor = observation['pose_xyyaw'], self.alignment['odom_anchor_xyyaw']
        if (math.dist(actual[:2], anchor[:2]) > .02
                or abs(math.remainder(actual[2]-anchor[2], 2*math.pi)) > math.radians(2.)):
            raise ExecutionRunnerError('Review requires the robot at the confirmed starting pose')
        report = self.review_fn(copy.deepcopy(self.task), copy.deepcopy(self.alignment), observation)
        if (not isinstance(report, dict) or report.get('passed') is not True
                or report.get('task_hash') != self.task['task_hash']
                or report.get('alignment_hash') != self.alignment['alignment_hash']):
            raise ExecutionRunnerError('Task rehearsal did not validate this exact task and alignment')
        self._review, self._review_pose = copy.deepcopy(report), list(observation['pose_xyyaw'])
        self.state, self.reason = 'ready', 'Reviewed task ready; explicit Start is required'
        self._event('reviewed')
        return self.status()

    def start(self, observation):
        """Explicit operator action; starts one task, never restarts a used run."""
        if self._started or self.state != 'ready' or self._review is None:
            raise ExecutionRunnerError('A newly reviewed task is required')
        if self.task['profile_id'] != 'lab' or self.task.get('physical_execution_supported') is not True:
            raise ExecutionRunnerError('Real animal-room execution is not yet qualified')
        now = self._now()
        observation = self._check_observation(observation, now, stationary=True)
        actual, reviewed = observation['pose_xyyaw'], self._review_pose
        if (math.dist(actual[:2], reviewed[:2]) > self.limits['start_position_m']
                or abs(math.remainder(actual[2]-reviewed[2], 2*math.pi)) > self.limits['start_yaw_rad']):
            raise ExecutionRunnerError('Robot moved after review; repeat alignment review')
        self.run_id = uuid.uuid4().hex
        begin = getattr(self.adapter, 'begin_task', None)
        try:
            if begin:
                begin(self._binding(), copy.deepcopy(observation))
        except Exception:
            self.run_id = None
            raise
        self._started = True
        self.state, self.reason = 'dispatching', 'Task started; preparing the first operation'
        self._phase_started = now
        self._event('started')
        return self.status()

    def _matches(self, value, receipt=None, *, require_plan=False):
        if not isinstance(value, dict):
            return False
        stamp = value.get('monotonic_s')
        if not _finite(stamp) or not 0 <= self._last_now-stamp <= self.limits['observation_age_s']:
            return False
        binding = self._binding()
        if any(value.get(key) != binding[key] for key in BINDING_KEYS):
            return False
        if any(not _text(value.get(key)) for key in ('session_id', 'request_id')):
            return False
        if receipt and any(value.get(key) != receipt.get(key) for key in ('session_id', 'request_id')):
            return False
        if require_plan and (not _text(value.get('plan_hash')) or receipt and value['plan_hash'] != receipt.get('plan_hash')):
            return False
        return True

    def _goal_error(self, observation):
        operation = self.operation
        goal = operation.get('target_pose_map_xyyaw') if operation else None
        anchor = self.alignment.get('map_anchor_xyyaw')
        odom = self.alignment.get('odom_anchor_xyyaw')
        if not _pose(goal) or not _pose(anchor) or not _pose(odom):
            return None
        angle = odom[2]-anchor[2]
        dx, dy = goal[0]-anchor[0], goal[1]-anchor[1]
        target = [odom[0]+math.cos(angle)*dx-math.sin(angle)*dy,
                  odom[1]+math.sin(angle)*dx+math.cos(angle)*dy, goal[2]+angle]
        actual = observation['pose_xyyaw']
        if operation['kind'] == 'aim':
            return abs(math.remainder(target[2]-actual[2], 2*math.pi))
        if operation['kind'] == 'navigate':
            return math.dist(target[:2], actual[:2])
        return None

    def _finish_operation(self, *, outcome='completed', detail=None):
        self.completed_operations.append(dict(operation_id=self.operation['id'], kind=self.operation['kind'],
            outcome=outcome, detail=copy.deepcopy(detail or {})))
        self._event('operation_finished', outcome=outcome)
        self.index += 1
        self._receipt = self._prepared = None
        self._execute_attempted = False
        self._execution_receipt_valid = False
        self._capture_started = False
        self._repeat_count = 0
        self._blocked_started = self._progress = self._progress_at = None
        self._recovery_started = self._obstacle_wait_started = None
        self._phase_started = self._last_now
        if self.index == len(self.task['operations']):
            self.state, self.reason = 'completed', 'All task operations reached terminal outcomes'
        else:
            self.state, self.reason = 'dispatching', 'Preparing the next operation from fresh measured pose'

    def _request_stop(self, target, reason):
        self.reason = _reason(reason)
        if self.state == 'stopping':
            if target == 'cancelled':
                self._stop_target, self._stop_reason = target, self.reason
            return
        self._stop_target, self._stop_reason = target, self.reason
        self._event('stop_requested', result=target, reason=self.reason)
        if not self._execute_attempted:
            self.state = target
            return
        self.state, self._phase_started = 'stopping', self._last_now
        try:
            self.adapter.stop(copy.deepcopy(self._receipt), self._binding())
        except Exception as exc:
            self.reason = 'Stop request uncertain: '+_reason(type(exc).__name__)

    def cancel(self, reason='Operator cancelled the task'):
        """B/Stop never permits automatic resume, including after fresh data returns."""
        self._now()
        if self.state in TERMINAL:
            return self.status()
        self._request_stop('cancelled', reason)
        return self.status()

    def reconcile_stop(self):
        """Read-only reconciliation after the stop watchdog has expired.

        This cannot start, prepare, resume, replan, or send another stop. Only
        the acknowledged execution's exact, fresh terminal proof releases the
        unresolved state. An uncertain request write has no valid receipt and
        remains unresolved for external/operator inspection.
        """
        if self.state != 'requires_intervention' or not self._execution_receipt_valid:
            return self.status()
        try:
            now = self._now()
            feedback = self.adapter.poll(copy.deepcopy(self._receipt), self._binding())
            finished = feedback.get('finished_monotonic_s') if isinstance(feedback, dict) else None
            if (self._matches(feedback, self._receipt, require_plan=True)
                    and feedback.get('phase') in ('completed', 'failed', 'cancelled', 'stopped')
                    and feedback.get('stop_confirmed') is True
                    and _finite(finished) and self._receipt['monotonic_s'] <= finished <= now):
                self.state = self._stop_target or 'cancelled'
                self.reason = self._stop_reason or 'Matching terminal feedback confirmed the robot stopped'
                self._execute_attempted = False
                self._event('late_stop_confirmed', result=self.state)
        except Exception:
            pass  # Uncertain evidence cannot release the physical ownership.
        return self.status()

    def confirm_checkpoint(self, operation_id, observation):
        if self.state != 'waiting_checkpoint' or self.operation['id'] != operation_id:
            raise ExecutionRunnerError('Checkpoint changed or is not awaiting confirmation')
        self._check_observation(observation, self._now(), stationary=True)
        self._finish_operation(outcome='operator_confirmed', detail={'door_actuated': False})
        return self.status()

    def _dispatch(self, observation, now):
        operation = self.operation
        kind = operation['kind']
        self._phase_started = now
        if kind in MOTION_KINDS:
            self._check_observation(observation, now, stationary=True, moving=kind in ('navigate', 'aim'))
            error = self._goal_error(observation)
            threshold = math.radians(2.) if kind == 'aim' else .015
            if kind in ('navigate', 'aim') and error is not None and error < threshold:
                self._finish_operation(outcome='already_reached', detail={'source': 'fresh_measured_pose'})
                return
            receipt = self.adapter.prepare(self.index, operation, copy.deepcopy(observation), self._binding())
            if not self._matches(receipt):
                raise ExecutionRunnerError('Preparation receipt does not bind this task operation')
            self._receipt = copy.deepcopy(receipt)
            self._dispatch_error = self._goal_error(observation)
            self.state, self.reason = 'preparing', 'Waiting for the locally compiled program'
        elif kind == 'door_checkpoint':
            if self.task['profile_id'] == 'lab' and operation.get('virtual') is True:
                self._finish_operation(outcome='virtual_checkpoint', detail={'door_actuated': False})
            else:
                self.state, self.reason = 'waiting_checkpoint', 'Confirm the actual passage is open; no door command is available'
        elif kind == 'dwell':
            duration = operation.get('duration_s', operation.get('dwell_s', 0.))
            if not _finite(duration) or not 0 <= duration <= 300:
                raise ExecutionRunnerError('Invalid observation dwell duration')
            self.state, self.reason = 'dwelling', 'Holding the observation pose'
        elif kind == 'capture':
            self.state, self.reason = 'capturing', 'Recording available measured modalities'

    def _tick_preparing(self, observation, now):
        if now-self._phase_started > self.limits['prepare_timeout_s']:
            self._request_stop('needs_replan', 'Local preparation timed out; no automatic retry')
            return
        feedback = self.adapter.poll(copy.deepcopy(self._receipt), self._binding())
        if not self._matches(feedback, self._receipt):
            if isinstance(feedback, dict) and feedback.get('session_id') not in (None, self._receipt['session_id']):
                self._request_stop('needs_replan', 'Execution backend session changed')
            return
        if feedback.get('phase') in ('failed', 'cancelled'):
            self._request_stop('needs_replan', feedback.get('reason', 'Local preparation failed'))
            return
        if feedback.get('phase') != 'ready':
            return
        if not _text(feedback.get('plan_hash')):
            raise ExecutionRunnerError('Prepared program has no content hash')
        self._check_observation(observation, now, stationary=True,
                                moving=self.operation['kind'] in ('navigate', 'aim'))
        proof = self.preview_validator(copy.deepcopy(self.task), self.operation,
                                       copy.deepcopy(feedback), self._binding())
        if (not isinstance(proof, dict) or proof.get('passed') is not True
                or proof.get('plan_hash') != feedback['plan_hash']
                or any(proof.get(k) != self._binding()[k] for k in BINDING_KEYS)):
            raise ExecutionRunnerError('Actual compiled program has not passed the bound preview validation')
        self._prepared = copy.deepcopy(feedback)
        self._execute_attempted = True  # An adapter exception may follow a successful IPC write.
        self._execution_receipt_valid = False
        self._event('execution_attempted')
        receipt = self.adapter.execute(copy.deepcopy(feedback), self._binding())
        if (not self._matches(receipt, require_plan=True)
                or receipt['session_id'] != feedback['session_id']
                or receipt['plan_hash'] != feedback['plan_hash']):
            raise ExecutionRunnerError('Execution acknowledgement identity is uncertain')
        self._receipt = copy.deepcopy(receipt)
        self._execution_receipt_valid = True
        self.state, self.reason = 'running', 'Following the reviewed operation'
        self._phase_started = self._action_started = now
        self._progress_at = self._feedback_at = now
        self._event('operation_submitted', request_id=receipt['request_id'], plan_hash=receipt['plan_hash'])

    def _tick_running(self, observation, now):
        if now-self._action_started > self.limits['action_timeout_s']:
            self._request_stop('needs_replan', 'Operation exceeded its bounded execution time')
            return
        feedback = self.adapter.poll(copy.deepcopy(self._receipt), self._binding())
        if not self._matches(feedback, self._receipt, require_plan=True):
            if isinstance(feedback, dict) and feedback.get('session_id') not in (None, self._receipt['session_id']):
                self._request_stop('needs_replan', 'Execution backend session changed')
            elif now-self._feedback_at > self.limits['feedback_timeout_s']:
                self._request_stop('needs_replan', 'Matching execution feedback is unavailable')
            return
        self._feedback_at = now
        phase = feedback.get('phase')
        if phase == 'cancelled':
            self._request_stop('cancelled', feedback.get('reason', 'Backend or operator cancelled execution'))
            return
        if phase in ('failed', 'stopped') and feedback.get('completed') is not True:
            self._request_stop('needs_replan', feedback.get('reason', 'Operation ended without completion'))
            return
        if phase == 'completed':
            if feedback.get('completed') is not True or feedback.get('stop_confirmed') is not True:
                return
            finished = feedback.get('finished_monotonic_s')
            if not _finite(finished) or not 0 <= now-finished <= self.limits['action_timeout_s']:
                return
            if observation['captured_monotonic_s'] < finished:
                return  # Wait for an endpoint measurement after terminal feedback.
            if observation.get('stationary') is not True:
                return
            error = self._goal_error(observation)
            tolerance = self.limits['arrival_yaw_rad'] if self.operation['kind'] == 'aim' else self.limits['arrival_position_m']
            repeat = self._prepared.get('needs_repeat') is True and error is not None and error > tolerance
            if repeat:
                if (self._repeat_count >= self.limits['max_repeats']
                        or self._dispatch_error is None or self._dispatch_error-error <= math.radians(.5)):
                    self._execute_attempted = False
                    self._request_stop('needs_replan', 'Bounded aim made insufficient progress')
                    return
                self._repeat_count += 1
                self._execute_attempted = False
                self._receipt = self._prepared = None
                self.state, self.reason = 'dispatching', 'Continue aiming toward the same absolute target'
                return
            if error is not None and error > tolerance:
                self._execute_attempted = False
                self._request_stop('needs_replan', 'Measured endpoint did not reach the planned target')
                return
            self._execute_attempted = False
            self._finish_operation(detail={'request_id': self._receipt['request_id'],
                                            'plan_hash': self._receipt['plan_hash']})
            return
        if phase in ('paused', 'blocked', 'recovering'):
            if self._blocked_started is None:
                self._blocked_started = now
                self._blocked_events += 1
                self._event('obstacle_pause')
            blocked = now-self._blocked_started
            if phase == 'recovering':
                if self._recovery_started is None:
                    self._recovery_started = now
                self._obstacle_wait_started = None
                incident_expired = now-self._recovery_started > self.limits['recovery_timeout_s']
            else:
                if self._obstacle_wait_started is None:
                    self._obstacle_wait_started = now
                incident_expired = now-self._obstacle_wait_started > self.limits['blocked_timeout_s']
            self.state = 'recovering_obstacle' if phase == 'recovering' else 'paused_obstacle'
            self.reason = ('Local controller is avoiding the obstacle; original target and task are retained'
                           if phase == 'recovering' else 'Local controller paused; original target and task are retained')
            if (incident_expired
                    or self._total_blocked+blocked > self.limits['total_blocked_s']
                    or self._blocked_events > self.limits['max_blocked_events']):
                self._request_stop('needs_replan', 'Persistent or repeated obstruction needs a revised route')
            return
        if phase == 'running':
            if self._blocked_started is not None:
                self._total_blocked += now-self._blocked_started
                self._blocked_started = None
                self._recovery_started = self._obstacle_wait_started = None
                self._progress_at = now
                self._event('local_controller_resumed_same_request')
            self.state, self.reason = 'running', 'Following the reviewed operation'
            progress = feedback.get('progress')
            # Some backends report phase/pose but no normalized progress.
            # Use measured goal error rather than allowing a running-but-stuck
            # operation to wait for the much longer action deadline.
            if not _finite(progress):
                error = self._goal_error(observation)
                if error is not None:
                    progress = -error
            if _finite(progress):
                if self._progress is None or progress > self._progress+.001:
                    self._progress, self._progress_at = progress, now
                elif now-self._progress_at > self.limits['no_progress_timeout_s']:
                    self._request_stop('needs_replan', 'No measured progress; request a revised route')
                    return

    def _tick_stopping(self, now):
        try:
            feedback = self.adapter.poll(copy.deepcopy(self._receipt), self._binding())
            if (self._execution_receipt_valid and self._matches(feedback, self._receipt, require_plan=True)
                    and feedback.get('stop_confirmed') is True):
                self.state, self.reason = self._stop_target, self._stop_reason
                self._execute_attempted = False
                self._event('stop_confirmed', result=self.state)
                return
        except Exception:
            pass
        if now-self._phase_started > self.limits['stop_timeout_s']:
            self.state, self.reason = 'requires_intervention', 'Stop confirmation unavailable; no further task will be dispatched'

    def tick(self, observation):
        """One nonblocking transition. No callbacks run for draft/ready/terminal tasks."""
        try:
            now = self._now()
            if self.state in TERMINAL or self.state in ('draft', 'ready'):
                return self.status()
            if self.state == 'stopping':
                self._tick_stopping(now)
                return self.status()
            if isinstance(observation, dict) and observation.get('cancel_requested') is True:
                self._request_stop('cancelled', 'Operator B/Stop cancelled the task')
                return self.status()
            manual_cancel = getattr(self.adapter, 'manual_cancel_requested', None)
            if manual_cancel and manual_cancel():
                self._request_stop('cancelled', getattr(self.adapter, 'cancel_reason', 'Operator cancelled the task'))
                return self.status()
            operation = self.operation
            observation = self._check_observation(observation, now,
                moving=operation['kind'] in ('navigate', 'aim') and self.state in ('dispatching', 'preparing', 'running', 'paused_obstacle', 'recovering_obstacle'))
            if self.state == 'dispatching':
                self._dispatch(observation, now)
            elif self.state == 'preparing':
                self._tick_preparing(observation, now)
            elif self.state in ('running', 'paused_obstacle', 'recovering_obstacle'):
                self._tick_running(observation, now)
            elif self.state == 'dwelling':
                self._check_observation(observation, now, stationary=True)
                if now-self._phase_started >= operation.get('duration_s', operation.get('dwell_s', 0.)):
                    self._finish_operation()
            elif self.state == 'capturing':
                self._check_observation(observation, now, stationary=True)
                capture = getattr(self.adapter, 'capture', None)
                result = capture(operation, observation, self._binding()) if capture else {'available': False, 'reason': 'capture_adapter_unavailable'}
                if not isinstance(result, dict):
                    raise ExecutionRunnerError('Capture adapter returned an invalid record')
                if result.get('pending') is True:
                    if now-self._phase_started > self.limits['prepare_timeout_s']:
                        raise ExecutionRunnerError('Capture timed out')
                elif result.get('available') is True:
                    self._finish_operation(detail=result)
                elif operation.get('capture_required') is True:
                    self._request_stop('needs_replan', 'Required measured capture is unavailable')
                else:
                    self._finish_operation(outcome='unavailable', detail=result)
            # waiting_checkpoint only exits through explicit confirm_checkpoint.
        except Exception as exc:
            self._request_stop('needs_replan', _reason(exc))
        return self.status()

    def status(self):
        return dict(state=self.state, reason=self.reason, task_hash=self.task['task_hash'],
                    run_id=self.run_id, profile_id=self.task['profile_id'], index=self.index,
                    operation=copy.deepcopy(self.operation), alignment_hash=self.alignment['alignment_hash'],
                    completed_operations=copy.deepcopy(self.completed_operations),
                    remaining_operation_ids=[op['id'] for op in self.task['operations'][self.index:]],
                    current_receipt=copy.deepcopy(self._receipt), blocked_events=self._blocked_events,
                    can_start=self.state == 'ready' and not self._started and self.task['profile_id'] == 'lab'
                        and self.task.get('physical_execution_supported') is True,
                    can_confirm_checkpoint=self.state == 'waiting_checkpoint',
                    stop_confirmed=not self._execute_attempted and self.state != 'requires_intervention',
                    physical_dispatch_attempted=any(e['event'] == 'execution_attempted' for e in self.events),
                    events=copy.deepcopy(self.events))

    def replan_context(self):
        """Bounded semantics for a future harness proposal; no new dispatch authority."""
        return dict(task_hash=self.task['task_hash'], run_id=self.run_id, profile_id=self.task['profile_id'],
                    alignment_hash=self.alignment['alignment_hash'], reason=self.reason,
                    state=self.state, remaining_operations=copy.deepcopy(self.task['operations'][self.index:]),
                    completed_operations=copy.deepcopy(self.completed_operations),
                    preserve_absolute_targets=True, automatic_execution_allowed=False,
                    measured_visual_semantics='observation_only' if self.task['profile_id'] == 'lab' else 'requires_qualified_perception')

