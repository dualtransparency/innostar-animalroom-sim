"""Facility runner adapter for an explicitly supplied MotionPlanClient.

This module never constructs a client, opens a device, starts a service or uses
a model API. Constructor/review/capability are read-only. Runtime dispatch is
reachable only through the operator-started runner. The injected client retains
all existing prepare/preview/ticket/manual-control arbitration checks.
"""
from __future__ import annotations
import copy
import math
import time

from facility_execution import (validate_task, validate_alignment, observation_from_snapshot,
                                proposal_for_operation, rehearsal)
from motion_environment import validate_context, require_program
from motion_program import validate_program, program_hash, preview_program
from twin_dashboard import inspect_compiled_preview


BINDING_KEYS = ('task_hash', 'run_id', 'operation_id', 'alignment_hash')


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _dict(value):
    return value if isinstance(value, dict) else {}


class FacilityExecutionAdapter:
    """One immutable task/alignment, one explicitly injected client owner.

    ``snapshot_reader`` returns a cached/measured snapshot for observation
    capture. Captures record source availability and numeric summaries; this
    implementation does not pretend that image files were saved or animals
    were assessed. It never requests a fresh camera acquisition itself.
    """

    def __init__(self, client, task, alignment, *, snapshot_reader=None, clock=time.monotonic):
        self.client, self.clock, self.snapshot_reader = client, clock, snapshot_reader
        self.task = validate_task(task)
        self.alignment = copy.deepcopy(alignment)
        if (not isinstance(alignment, dict) or self.task['alignment_hash'] != alignment.get('alignment_hash')
                or self.task['odometry_identity'] != alignment.get('odometry_identity')):
            raise ValueError('Task is not bound to the supplied manual alignment')
        self.environment = self._environment()
        self._run_id = self._session_id = self._stop_baseline = self._generation = None
        self._view = None
        self._view_at = -float('inf')
        self._prepared_request = self._execution_request = None
        self._operation_info = None
        self._binding_value = None
        self._approved = set()
        self.cancel_reason = ''

    def _environment(self):
        profile, fence = self.task['profile'], self.task['geofence']
        return validate_context(dict(schema_version=1, kind='facility_execution_environment',
            profile_id=self.task['profile_id'], task_hash=self.task['task_hash'],
            alignment_hash=self.alignment['alignment_hash'], odometry_identity=self.alignment['odometry_identity'],
            origin_odom_xyyaw=self.alignment['odom_anchor_xyyaw'], boundary_xy_m=fence['boundary_xy_m'],
            exclusion_aabbs_xy_m=fence['exclusion_aabbs_xy_m'], footprint_radius_m=fence['footprint_radius_m'],
            gesture_radius_m=profile['gesture_radius_m'], clearance_m=fence['clearance_m'],
            speed_limit_m_s=profile['speed_m_s'], range_policy=profile['range_policy']),
            identity=self.task['odometry_identity'])

    def _poll(self, *, force=False):
        if self.client is None:
            return {}
        now = self.clock()
        if not force and self._view is not None and 0 <= now-self._view_at < .025:
            return copy.deepcopy(self._view)
        self._view = self.client.poll()
        if not isinstance(self._view, dict):
            raise ValueError('Motion client did not return a state object')
        self._view_at = self.clock()
        return copy.deepcopy(self._view)

    def capability(self):
        """Read backend capability only: no heartbeat, prepare, enable or execute."""
        if self.client is None:
            return dict(available=False, message='Physical client is disconnected in this viewer', protocol=None)
        try:
            view = self._poll(force=True)
            state, inputs = _dict(view.get('state')), _dict(view.get('inputs'))
            protocol = state.get('facility_environment_protocol')
            if view.get('connected') is not True or view.get('input_connected') is not True:
                return dict(available=False, message='Fresh backend and gamepad arbitration feedback are required', protocol=protocol)
            if type(protocol) is not int or protocol != 1:
                return dict(available=False, message='Backend laboratory-boundary protocol has not been loaded', protocol=protocol)
            if 'operator_stop_monotonic_s' not in inputs:
                return dict(available=False, message='Gamepad stop feedback for between-operation B presses has not been loaded', protocol=protocol)
            return dict(available=True, message='Laboratory boundary and task-stop protocol available',
                        protocol=protocol, session_id=state.get('session_id'),
                        stopped=view.get('stop_confirmed') is True)
        except Exception as exc:
            return dict(available=False, message='Backend capability unavailable: '+type(exc).__name__, protocol=None)

    def _require_capability(self):
        capability = self.capability()
        if not capability['available']:
            raise ValueError(capability['message'])
        return copy.deepcopy(self._view)

    def _check_binding(self, binding, operation=None):
        if (not isinstance(binding, dict) or binding.get('task_hash') != self.task['task_hash']
                or binding.get('alignment_hash') != self.alignment['alignment_hash']
                or binding.get('profile_id') != self.task['profile_id']
                or not isinstance(binding.get('run_id'), str) or not binding['run_id']
                or self._run_id is not None and binding['run_id'] != self._run_id):
            raise ValueError('Execution task binding changed')
        if operation is not None and binding.get('operation_id') != operation['id']:
            raise ValueError('Operation binding changed')

    def begin_task(self, binding, observation):
        """Explicit-start hook: bind the stop epoch and backend session, no motion."""
        self._check_binding(binding)
        if self._run_id is not None:
            raise ValueError('This adapter already belongs to a started task')
        validate_alignment(self.alignment, observation, now_ns=int(self.clock()*1e9), require_at_start=True)
        view = self._require_capability()
        inputs, state = view['inputs'], view['state']
        if (view.get('stop_confirmed') is not True or inputs.get('ready') is not True
                or inputs.get('neutral') is not True or inputs.get('manual_armed') is not False):
            raise ValueError('Release manual control and confirm stationary feedback before starting the task')
        stop = inputs.get('operator_stop_monotonic_s')
        if stop is not None and (not _finite(stop) or not 0 <= stop <= self.clock()):
            raise ValueError('Invalid operator stop epoch')
        self._run_id, self._session_id = binding['run_id'], state['session_id']
        self._stop_baseline = stop
        self._generation = inputs.get('joystick_generation')

    def manual_cancel_requested(self):
        """B or a manual override cancels even during local dwell/capture stages."""
        if self._run_id is None:
            return False
        view = self._poll()
        inputs, state = _dict(view.get('inputs')), _dict(view.get('state'))
        reason = None
        if view.get('connected') is not True or view.get('input_connected') is not True:
            reason = 'Execution or gamepad arbitration feedback disconnected'
        elif state.get('session_id') != self._session_id:
            reason = 'Execution backend restarted; task alignment must be reviewed'
        elif 'operator_stop_monotonic_s' not in inputs:
            reason = 'Gamepad stop-event feedback is unavailable'
        else:
            stop = inputs.get('operator_stop_monotonic_s')
            if stop is not None and (not _finite(stop) or not 0 <= stop <= self.clock()):
                reason = 'Gamepad stop-event feedback is invalid'
            elif stop is not None and (self._stop_baseline is None or stop > self._stop_baseline):
                reason = 'Operator B cancelled the complete task'
            elif inputs.get('manual_armed') is True or inputs.get('neutral') is not True:
                reason = 'Manual input cancelled the complete task'
            elif inputs.get('ready') is not True or inputs.get('joystick_generation') != self._generation:
                reason = 'Gamepad connection changed during the task'
            # The descriptive reason may still refer to a previous cancelled
            # request. The persisted B epoch and current input state above are
            # the authoritative between-operation signals. An active request's
            # GUI cancellation is identified in its matching terminal record.
        self.cancel_reason = reason or ''
        return reason is not None

    def review_fn(self, task, alignment, observation):
        if validate_task(task)['task_hash'] != self.task['task_hash'] or alignment != self.alignment:
            raise ValueError('Review task or alignment changed')
        validate_alignment(alignment, observation, now_ns=int(self.clock()*1e9), require_at_start=True)
        return rehearsal(task)

    def _envelope(self, raw, binding, **fields):
        return dict({key: binding[key] for key in BINDING_KEYS},
                    session_id=raw.get('session_id'), request_id=raw.get('request_id'),
                    monotonic_s=raw.get('monotonic_s'), **fields)

    def prepare(self, index, operation, observation, binding):
        self._check_binding(binding, operation)
        if self._run_id is None:
            raise ValueError('Explicit task start is required before preparation')
        if type(index) is not int or not 0 <= index < len(self.task['operations']) or operation != self.task['operations'][index]:
            raise ValueError('Operation differs from the reviewed task')
        view = self._require_capability()
        if view['state'].get('session_id') != self._session_id or self.manual_cancel_requested():
            raise ValueError(self.cancel_reason or 'Backend session changed')
        info = proposal_for_operation(self.task, index, observation, self.alignment, now_ns=int(self.clock()*1e9))
        if info['complete'] or not isinstance(info['proposal'], dict):
            raise ValueError('Operation already reached or does not need a physical program')
        proposal = copy.deepcopy(info['proposal'])
        proposal['environment_context'] = copy.deepcopy(self.environment)
        if self.client.heartbeat(force=True) is not True:
            raise ValueError('Task heartbeat could not be established')
        self.client.select(proposal)
        raw = self.client.prepare()
        if raw.get('session_id') != self._session_id or raw.get('action') != 'prepare':
            raise ValueError('Backend preparation receipt differs')
        self._prepared_request = copy.deepcopy(raw)
        self._execution_request = None
        self._operation_info = copy.deepcopy(info)
        self._binding_value = copy.deepcopy(binding)
        self._approved.clear()
        self._view = None
        return self._envelope(raw, binding)

    def poll(self, receipt, binding):
        self._check_binding(binding)
        view = self._poll(force=True)
        state, inputs = _dict(view.get('state')), _dict(view.get('inputs'))
        # Unknown/stale envelopes retain their real identities/timestamp. The
        # runner's watchdog may stop, but cannot mistake this for our completion.
        raw = dict(state)
        base = self._envelope(raw, binding, phase='unknown', stop_confirmed=False)
        if (view.get('connected') is not True or view.get('input_connected') is not True
                or state.get('facility_environment_protocol') != 1 or not isinstance(receipt, dict)):
            return base
        if state.get('session_id') != receipt.get('session_id'):
            return base
        prepared = _dict(view.get('prepared'))
        if self._prepared_request and receipt['request_id'] == self._prepared_request['request_id']:
            # MotionPlanClient exposes a human-readable prepare_error string;
            # the identity-bearing error lives in its actual backend state.
            error = _dict(state.get('prepare_error'))
            if (error.get('prepare_request_id') == receipt['request_id']
                    and error.get('ui_owner_id') == getattr(self.client, 'owner_id', None)):
                raw['request_id'] = receipt['request_id']
                return self._envelope(raw, binding, phase='failed', reason=error.get('message', 'Preparation rejected'))
            if (prepared.get('prepare_request_id') == receipt['request_id']
                    and prepared.get('ui_owner_id') == getattr(self.client, 'owner_id', None)):
                raw['request_id'] = receipt['request_id']
                if prepared.get('eligible') is not True:
                    return self._envelope(raw, binding, phase='failed', reason=view.get('reason', 'Backend preparation was rejected'))
                program = view.get('program')
                if not isinstance(program, dict):
                    return self._envelope(raw, binding, phase='preparing')
                return self._envelope(raw, binding, phase='ready', plan_hash=prepared['plan_hash'],
                    ticket_id=prepared['ticket_id'], program=copy.deepcopy(program),
                    needs_repeat=self._operation_info['needs_repeat'],
                    target_pose_odom_xyyaw=copy.deepcopy(self._operation_info['target_pose_odom_xyyaw']))
            raw['request_id'] = receipt['request_id']
            return self._envelope(raw, binding, phase='preparing')
        if not self._execution_request or receipt['request_id'] != self._execution_request['request_id']:
            return base
        expected = self._execution_request
        history = _dict(state.get('last_execution'))
        if all(history.get(key) == expected.get(key) for key in ('session_id', 'request_id', 'plan_hash', 'ticket_id')):
            result = _dict(history.get('result'))
            finished = history.get('finished_monotonic_s')
            # The timestamp belongs to the actual terminal record. Repeated
            # polls must never invent a later finish time.
            if history.get('phase') in ('finished', 'aborted') and _finite(finished):
                raw['request_id'] = expected['request_id']
                completed = result.get('completed') is True and history['phase'] == 'finished'
                reason = str(result.get('error') or state.get('reason') or '')
                cancelled = any(token in reason for token in ('button_b', 'manual_input_override', 'gui_stop', 'joystick_disconnected'))
                return self._envelope(raw, binding, phase='completed' if completed else 'cancelled' if cancelled else 'failed',
                    plan_hash=expected['plan_hash'], completed=completed, reason=reason,
                    stop_confirmed=history.get('stop_confirmed') is True and view.get('stop_confirmed') is True,
                    finished_monotonic_s=finished)
        if all(state.get(key) == expected.get(key) for key in ('session_id', 'request_id', 'plan_hash', 'ticket_id')):
            phase, stage = state.get('phase'), state.get('stage')
            local = _dict(state.get('local_recovery'))
            if local or str(stage).startswith('local_recovery'):
                normalized = 'recovering'
            elif stage in ('obstacle_stop', 'obstacle_paused', 'obstacle_held', 'range_wait'):
                normalized = 'blocked' if stage == 'obstacle_held' else 'paused'
            elif phase in ('preparing', 'running'):
                normalized = phase
            else:
                normalized = 'unknown'
            return self._envelope(raw, binding, phase=normalized, plan_hash=expected['plan_hash'],
                                  reason=state.get('reason', ''), stop_confirmed=False)
        return base

    def preview_validator(self, task, operation, prepared, binding):
        self._check_binding(binding, operation)
        if task != self.task or self._binding_value != binding:
            raise ValueError('Preview is not bound to the prepared task operation')
        self._require_capability()
        program = validate_program(prepared.get('program'))
        digest = program_hash(program)
        if digest != prepared.get('plan_hash') or program['reference'].get('environment_context') != self.environment:
            raise ValueError('Compiled program/environment differs from the reviewed task')
        expected_source = self._operation_info['proposal']['source']
        if program['source'] != expected_source:
            raise ValueError('Compiled operation source differs from its task')
        require_program(self.environment, program['segments'])
        known = set(program['reference']['model_joint_positions'])
        inspected = inspect_compiled_preview(program, preview_program, known)
        key = (prepared['session_id'], prepared['ticket_id'], digest)
        self.client.mark_preview_checked(digest, expected_key=key)
        self._approved.add(key)
        self._view = None
        return dict({name: binding[name] for name in BINDING_KEYS}, passed=True, plan_hash=digest,
                    sample_count=inspected['samples'], dynamics_validated=False)

    def execute(self, prepared, binding):
        self._check_binding(binding)
        key = (prepared.get('session_id'), prepared.get('ticket_id'), prepared.get('plan_hash'))
        if key not in self._approved or self._binding_value != binding:
            raise ValueError('The actual compiled program has not passed preview validation')
        view = self._require_capability()
        if view['state'].get('session_id') != self._session_id or self.manual_cancel_requested():
            raise ValueError(self.cancel_reason or 'Backend session changed')
        if view.get('can_execute') is not True or view.get('preview_checked') is not True:
            raise ValueError(view.get('reason') or 'Backend execution admission is not ready')
        actual = _dict(view.get('prepared'))
        if key != (view['state']['session_id'], actual.get('ticket_id'), actual.get('plan_hash')):
            raise ValueError('Backend ticket changed after local preview')
        self._approved.remove(key)  # A failed request write must never be retried automatically.
        raw = self.client.execute()
        if (raw.get('action') != 'execute' or raw.get('plan_hash') != prepared['plan_hash']
                or raw.get('session_id') != prepared['session_id'] or raw.get('ticket_id') != prepared['ticket_id']):
            raise ValueError('Execution receipt differs from the prepared program')
        self._execution_request = copy.deepcopy(raw)
        self._view = None
        return self._envelope(raw, binding, plan_hash=raw['plan_hash'])

    def stop(self, receipt, binding):
        self._check_binding(binding)
        if self.client is None:
            return None
        # The client's last-owned identity also covers an uncertain IPC write.
        # Never use a UI row or arbitrary backend request as the stop target.
        return self.client.stop(own_only=True)

    def capture(self, operation, observation, binding):
        self._check_binding(binding, operation)
        snapshot = self.snapshot_reader() if self.snapshot_reader else {}
        modalities = _dict(_dict(snapshot).get('modalities'))
        now = self.clock()
        sources = {}
        for name, source_name in (('rgb', 'zed'), ('thermal', 'thermal'), ('depth', 'zed_depth')):
            source = _dict(modalities.get(source_name))
            stamp = source.get('source_stamp_ns')
            valid = (source.get('valid') is True and source.get('fresh') is True
                     and _finite(stamp) and 0 <= now-stamp/1e9 <= .5)
            row = dict(available=valid, source='measured_'+source_name)
            if name == 'thermal' and valid:
                temp = _dict(_dict(source.get('data')).get('temperature'))
                row['temperature_available'] = temp.get('available') is True
                row['temperature_deg_c'] = {key: temp.get(key) if row['temperature_available'] and _finite(temp.get(key)) else None
                                             for key in ('min_c', 'max_c', 'center_c')}
                row['calibration_verified'] = temp.get('calibration_verified') is True
            if name == 'depth':
                data = _dict(source.get('data'))
                row['available'] = valid and data.get('available') is True and data.get('unit') == 'm'
            sources[name] = row
        normalized = observation_from_snapshot(observation, now_ns=int(now*1e9))
        sources['four_way_range'] = dict(available=normalized.get('ranges_available') is True,
                                        channels=copy.deepcopy(normalized.get('range_channels', {})))
        return dict(available=any(row['available'] for row in sources.values()),
                    kind='measured_capture_summary', sources=sources, captured_monotonic_s=now,
                    image_frames_saved=False, animal_assessment_performed=False,
                    evaluation='availability_only' if self.task['profile_id'] == 'lab' else 'unqualified_semantics',
                    provenance='measured_telemetry')

