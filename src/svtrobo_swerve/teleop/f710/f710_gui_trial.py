"""Pure, explicit GUI authorization for one fixed forward base trial.

Never simulates an A press or modifies the manual arming gate. Only the F710
node uses the selected output. Cancellation keeps exclusive zero ownership
until the matching backend confirms stop; stale intents cannot resume a run.
"""
from collections import deque
import math
import uuid

KIND = 'gui_base_trial_v1'
HEARTBEAT_KIND = 'gui_base_trial_heartbeat_v1'
INPUT_KIND = 'gui_base_trial_input_v1'
STATE_TIMEOUT = .25
REQUEST_TIMEOUT = 1.
GUI_TIMEOUT = .5
PREPARE_TIMEOUT = 20.
TOTAL_TIMEOUT = 35.
TERMINAL = ('finished', 'aborted')
PHASES = ('preparing', 'running', *TERMINAL)


def finite(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def text(value):
    return isinstance(value, str) and bool(value)


def identifier(value):
    try:
        return isinstance(value, str) and str(uuid.UUID(value)) == value
    except (ValueError, AttributeError):
        return False


class GuiTrialGate:
    def __init__(self, boot_id, started_s):
        if not text(boot_id) or not finite(started_s):
            raise ValueError('A boot identity and finite startup time are required')
        self.boot_id, self.started_s = boot_id, started_s
        self.session_id = self.request_id = self.ui_owner_id = None
        self.active = self.waiting = False
        self.reason, self.prepare_heading = 'idle', None
        self.generation = self.last_now = self.last_state_stamp = None
        self.started = None
        self.reached_running = False
        self._seen = deque(maxlen=128)
        self._used_sessions = deque(maxlen=128)
        self._click_high_water = started_s

    @property
    def busy(self):
        return self.waiting

    def cancel(self, reason):
        self.prepare_heading = None
        if self.waiting:
            if self.active:
                self.reason = reason
            self.active = False

    def restore_pending(self, record, old_request=None):
        if not isinstance(record, dict) or record.get('boot_id') != self.boot_id:
            return
        request_id = record.get('request_id')
        session_id = record.get('session_id')
        if identifier(request_id) and text(session_id):
            self._seen.append((session_id, request_id))
            self._used_sessions.append(session_id)
        if (record.get('kind') == INPUT_KIND
                and any(record.get(key) is True for key in ('awaiting_terminal', 'active', 'execution_enabled'))
                and identifier(request_id) and text(session_id)):
            self.session_id, self.request_id = session_id, request_id
            self.ui_owner_id = record.get('ui_owner_id')
            self.waiting, self.active = True, False
            self.reason = 'teleop_restarted_pending_gui_stop'

    def _fresh(self, record, now, limit, kind):
        return (isinstance(record, dict) and type(record.get('schema_version')) is int
                and record['schema_version'] == 1 and record.get('kind') == kind
                and record.get('boot_id') == self.boot_id and finite(record.get('monotonic_s'))
                and 0 <= now-record['monotonic_s'] <= limit)

    def _state(self, state, now):
        return (self._fresh(state, now, STATE_TIMEOUT, KIND)
                and text(state.get('session_id')) and state.get('phase') in PHASES)

    @staticmethod
    def _fault(state):
        nested = state.get('result')
        flags = ('fault', 'fault_latched', 'recovery', 'recovery_required')
        return any(state.get(key) or isinstance(nested, dict) and nested.get(key) for key in flags)

    @classmethod
    def _stop_proof(cls, state):
        return state.get('stop_confirmed') is True and not cls._fault(state)

    def _heartbeat(self, heartbeat, owner, now):
        return (self._fresh(heartbeat, now, GUI_TIMEOUT, HEARTBEAT_KIND)
                and text(owner) and heartbeat.get('ui_owner_id') == owner)

    def _new_click(self, request, now):
        if (not isinstance(request, dict) or not identifier(request.get('request_id'))
                or not text(request.get('session_id')) or not finite(request.get('monotonic_s'))):
            return False
        key = (request['session_id'], request['request_id'])
        if key in self._seen:
            return False
        self._seen.append(key)
        stamp = request['monotonic_s']
        if not self._fresh(request, now, REQUEST_TIMEOUT, KIND):
            return False
        new = stamp > self._click_high_water
        self._click_high_water = max(self._click_high_water, stamp)
        return new

    def step(self, *, now, ready, generation, manual_armed, neutral, a=False, b=False,
             social_busy=False, resident_owner=None, request=None, heartbeat=None, state=None):
        """Return (exclusive, [vx,vy,wz]); exclusive cancellation is always zero."""
        zero = [0., 0., 0.]
        self.prepare_heading = None
        if not finite(now) or (self.last_now is not None and now < self.last_now):
            self.cancel('invalid_or_reversed_clock')
            return self.waiting, zero
        self.last_now = now
        changed = self.generation is not None and generation != self.generation
        self.generation = generation
        valid_state = self._state(state, now)
        click = self._new_click(request, now)
        request_fresh = self._fresh(request, now, REQUEST_TIMEOUT, KIND)
        if self.waiting:
            if b:
                self.cancel('button_b')
            elif changed or not ready:
                self.cancel('joystick_disconnected_or_generation_changed')
            elif a or manual_armed or not neutral:
                self.cancel('manual_input_override')
            elif social_busy or resident_owner:
                self.cancel('other_control_owner')
            elif not self._heartbeat(heartbeat, self.ui_owner_id, now):
                self.cancel('gui_heartbeat_stale_or_owner_changed')
            if (click and request_fresh and request.get('action') == 'stop'
                    and request.get('session_id') == self.session_id
                    and request.get('target_request_id') == self.request_id):
                self.cancel('gui_stop')
            matching = (valid_state and state.get('session_id') == self.session_id
                        and state.get('request_id') == self.request_id
                        and (self.last_state_stamp is None or state['monotonic_s'] >= self.last_state_stamp))
            if not matching:
                if (self.active and self.last_state_stamp is None and self.started is not None
                        and now-self.started <= STATE_TIMEOUT and valid_state
                        and state.get('session_id') == self.session_id
                        and state.get('can_execute') is True and state['phase'] in TERMINAL
                        and state.get('stage') == 'ready' and state.get('request_id') is None
                        and self._stop_proof(state)):
                    return True, zero  # Bounded first-lease handoff, never movement.
                self.cancel('backend_state_invalid_stale_or_identity_changed')
                return True, zero
            self.last_state_stamp = state['monotonic_s']
            phase = state['phase']
            if phase in TERMINAL:
                if self._stop_proof(state):
                    self.active = self.waiting = False
                    self.reason = 'terminal_stop_confirmed'
                else:
                    self.cancel('terminal_stop_unconfirmed')
                return True, zero  # Terminal edge cannot also select manual output.
            if self._fault(state):
                self.cancel('backend_fault')
            if self.reached_running and phase != 'running':
                self.cancel('backend_phase_regression')
            if self.started is not None and (now-self.started > TOTAL_TIMEOUT
                    or not self.reached_running and now-self.started > PREPARE_TIMEOUT):
                self.cancel('gui_trial_deadline')
            self.reached_running = self.reached_running or phase == 'running'
            values = state.get('base_velocity')
            if (not isinstance(values, list) or len(values) != 3 or not all(finite(v) for v in values)
                    or not 0 <= values[0] <= .05 or values[1] != 0 or values[2] != 0
                    or phase != 'running' and any(values)):
                self.cancel('invalid_fixed_forward_velocity')
            heading = state.get('steering_prepare_heading')
            if heading is not None and (not finite(heading) or heading != 0 or phase != 'preparing'):
                self.cancel('invalid_fixed_forward_steering')
            if self.active:
                self.prepare_heading = float(heading) if heading is not None else None
                return True, list(values) if phase == 'running' else zero
            return True, zero

        # An idle observer follows a new backend nonce without authorizing it.
        if valid_state:
            if state['session_id'] != self.session_id:
                self.session_id, self.request_id, self.ui_owner_id = state['session_id'], None, None
                self.last_state_stamp = None
            self.reason = 'idle'
        if not click:
            return False, zero
        eligible = (request_fresh and request.get('action') == 'execute_once'
            and request.get('monotonic_s') > self.started_s and valid_state
            and request.get('session_id') == state['session_id'] and state.get('can_execute') is True
            and state['session_id'] not in self._used_sessions
            and state['phase'] in TERMINAL and self._stop_proof(state)
            and state.get('stage') == 'ready' and state.get('request_id') is None
            and finite(state.get('ready_expires_monotonic_s'))
            and now <= state['ready_expires_monotonic_s']
            and self._heartbeat(heartbeat, request.get('ui_owner_id'), now)
            and ready and not changed and neutral and not a and not b and not manual_armed
            and not social_busy and not resident_owner)
        if not eligible:
            self.reason = 'gui_request_rejected_not_ready'
            return False, zero
        self.session_id, self.request_id = state['session_id'], request['request_id']
        self.ui_owner_id = request['ui_owner_id']
        self._used_sessions.append(self.session_id)
        self.active = self.waiting = True
        self.started, self.last_state_stamp = now, None
        self.reached_running = False
        self.reason = 'gui_execute_authorized'
        return True, zero  # Only a subsequent matching backend lease can move.

    def input_record(self, now, *, manual_armed, neutral, ready, sent_twist,
                     steering_feedback=None, arm_resident_owner=None):
        return dict(schema_version=1, kind=INPUT_KIND, boot_id=self.boot_id,
            session_id=self.session_id, monotonic_s=now, request_id=self.request_id,
            ui_owner_id=self.ui_owner_id, active=self.active, awaiting_terminal=self.waiting,
            execution_enabled=self.active and self.waiting, manual_armed=bool(manual_armed),
            neutral=bool(neutral), ready=bool(ready), reason=self.reason,
            sent_twist=list(sent_twist), steering_feedback=dict(steering_feedback) if steering_feedback else None,
            arm_resident_owner=arm_resident_owner, joystick_generation=self.generation)
