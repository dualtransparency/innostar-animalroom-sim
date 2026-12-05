"""F710/social-action arbitration and file IPC; no ROS or device access.

The coordinator writes state only. F710 remains the sole chassis command writer.
Cancellation is latched until a matching fresh terminal acknowledgement arrives.
"""
import json
import math
import os
from pathlib import Path
import tempfile
import uuid


STATE_TIMEOUT = .25
# 2 s wheel/query checks + 11 s steering + .3 s handoff + 13 s limbs.
# Heartbeat and actual-feedback deadlines remain independent and much shorter.
PREPARE_TIMEOUT = 30.
LINEAR_LIMIT = .15
ANGULAR_LIMIT = .25
PHASES = {'preparing', 'ready', 'running', 'finished', 'aborted'}
TERMINAL = {'finished', 'aborted'}
RESIDENT_PHASES = {'starting', 'initializing', 'ready', 'running', 'motion_complete',
                   'holding', 'stopping', 'disabled', 'fault'}


def read_json(path):
    try:
        value = json.loads(Path(path).read_text())
        return value if isinstance(value, dict) else None
    except (OSError, ValueError, TypeError):
        return None


def atomic_write_json(path, record):
    path = Path(path)
    # Runtime directory must already exist; do not create a substitute /run tree.
    fd, temporary = tempfile.mkstemp(prefix=path.name+'.', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as output:
            json.dump(record, output, allow_nan=False, separators=(',', ':'))
            output.write('\n')
        os.replace(temporary, path)
    finally:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass


def direction_from_hat(x, y):
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in (x, y)):
        return 'invalid'
    horizontal, vertical = abs(x) > .5, abs(y) > .5
    if horizontal and vertical:
        return 'invalid'
    if horizontal:
        return 'right' if x > 0 else 'left'
    if vertical:
        return 'down' if y > 0 else 'up'
    return None


def bounded_velocity(values):
    if (not isinstance(values, (list, tuple)) or len(values) != 3 or
            not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                    for v in values)):
        raise ValueError('invalid_base_velocity')
    vx, vy, wz = map(float, values)
    norm = math.hypot(vx, vy)
    if norm > LINEAR_LIMIT:
        vx, vy = vx*LINEAR_LIMIT/norm, vy*LINEAR_LIMIT/norm
    return [vx, vy, min(ANGULAR_LIMIT, max(-ANGULAR_LIMIT, wz))]


class SocialArbiter:
    def __init__(self, boot_id, request_factory=lambda: str(uuid.uuid4())):
        self.boot_id = boot_id
        self.request_factory = request_factory
        self.request_id = self.direction = self.cancel_reason = None
        self.active = self.waiting = self.seen_state = False
        self.started = self.last_state_stamp = None
        self.generation = None
        self.hat_center_seen = False
        self.reached_running = False
        self.prepare_heading = None
        self.resident_owner = self.resident_stop_token = self.resident_stop_reason = None
        self.resident_first_seen = self.resident_last_feedback = None
        self.resident_seen_feedback = False
        self.resident_phase = None
        self.released_resident_owner = None

    @property
    def busy(self):
        return self.waiting or self.resident_stop_token is not None

    def cancel(self, reason):
        self.prepare_heading = None
        if self.resident_owner and not self.resident_stop_token:
            self.resident_stop_token = str(uuid.uuid4())
            self.resident_stop_reason = reason
            self.hat_center_seen = False
        if self.waiting:
            self.active = False
            self.cancel_reason = self.cancel_reason or reason
            self.hat_center_seen = False

    def restore_pending(self, record, now):
        """A restarted teleop may cancel an old session, but never resume it."""
        resident = record.get('arm_resident') if isinstance(record, dict) else None
        if (isinstance(record, dict) and record.get('boot_id') == self.boot_id
                and isinstance(resident, dict) and isinstance(resident.get('owner_id'), str)
                and resident['owner_id']):
            self.resident_owner = resident['owner_id']
            self.resident_first_seen = now
            token = resident.get('stop_token')
            self.resident_stop_token = token if isinstance(token, str) and token else None
            self.resident_stop_reason = resident.get('stop_reason') if self.resident_stop_token else None
            self.cancel('teleop_restarted')
        if (isinstance(record, dict) and record.get('boot_id') == self.boot_id
                and isinstance(record.get('request_id'), str) and record['request_id']
                and record.get('direction') in ('up', 'down', 'left', 'right')
                and record.get('awaiting_terminal',
                               record.get('active') is True or bool(record.get('cancel_reason')))):
            self.request_id, self.direction = record['request_id'], record['direction']
            self.started, self.waiting = now, True
            self.cancel('teleop_restarted')

    @staticmethod
    def _fresh_stamp(stamp, now):
        return (isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                and math.isfinite(stamp) and 0 <= now-stamp <= STATE_TIMEOUT)

    def _fresh_output(self, state, now):
        return (isinstance(state, dict) and state.get('boot_id') == self.boot_id
                and self._fresh_stamp(state.get('monotonic_s'), now))

    @staticmethod
    def _stop_confirmed(state):
        result = state.get('result')
        return (state.get('stop_confirmed') is True and not state.get('fault_latched')
                and not state.get('recovery_required')
                and not (isinstance(result, dict) and
                         (result.get('fault_latched') or result.get('recovery_required'))))

    def _resident_gate(self, state, now, *, ready, armed, b, changed, neutral):
        """Keep resident ownership across terminal macros and require an exact stop ACK."""
        fresh = self._fresh_output(state, now)
        resident = state.get('arm_resident') if fresh else None
        owner = resident.get('owner_id') if isinstance(resident, dict) else None
        if not self.resident_owner and isinstance(owner, str) and owner:
            if owner == self.released_resident_owner and resident.get('phase') == 'disabled':
                return True  # Repeated acknowledgement cannot recreate an owner.
            self.resident_owner, self.resident_first_seen = owner, now
            self.resident_seen_feedback = False
            self.resident_last_feedback = None
        if not self.resident_owner:
            return True  # Preserve ordinary manual use before resident activation.
        if not fresh or not isinstance(resident, dict):
            self.cancel('resident_state_invalid_or_stale')
            return False
        if owner != self.resident_owner:
            self.cancel('resident_owner_changed')
            return False
        phase = resident.get('phase')
        self.resident_phase = phase
        if self.resident_stop_token:
            if (phase == 'disabled' and resident.get('disabled_confirmed') is True
                    and resident.get('stop_token_ack') == self.resident_stop_token
                    and self._fresh_stamp(resident.get('feedback_monotonic_s'), now)
                    and self._stop_confirmed(state)):
                self.released_resident_owner = self.resident_owner
                self.resident_owner = self.resident_stop_token = self.resident_stop_reason = None
                self.resident_seen_feedback = False
                self.resident_last_feedback = self.resident_first_seen = None
                self.hat_center_seen = False
            return False  # The acknowledgement edge is always stopped.
        if b:
            self.cancel('button_b')
        elif changed or not ready:
            self.cancel('joystick_disconnected')
        elif not armed:
            self.cancel('teleop_not_armed')
        elif self.waiting and not neutral:
            self.cancel('manual_override')
        elif (phase not in RESIDENT_PHASES or phase in ('stopping', 'disabled', 'fault')
                or state.get('phase') not in PHASES
                or resident.get('disabled_confirmed') is not False
                or state.get('fault_latched') or state.get('recovery_required')
                or state.get('reason') == 'coordinator_stopped'
                or (isinstance(state.get('result'), dict) and
                    (state['result'].get('fault_latched') or state['result'].get('recovery_required')))):
            self.cancel('resident_not_holding_or_running')
        else:
            stamp = resident.get('feedback_monotonic_s')
            valid = (self._fresh_stamp(stamp, now) and
                     (self.resident_last_feedback is None or stamp >= self.resident_last_feedback))
            if valid:
                self.resident_seen_feedback = True
                self.resident_last_feedback = stamp
            elif not (self.waiting and self.active and phase in ('starting', 'initializing')
                      and not self.resident_seen_feedback and
                      0 <= now-self.resident_first_seen <= 2.):
                self.cancel('resident_feedback_invalid_or_stale')
        return self.resident_stop_token is None

    def _valid_state(self, state, now):
        if not isinstance(state, dict):
            return False
        stamp = state.get('monotonic_s')
        return (state.get('boot_id') == self.boot_id and state.get('request_id') == self.request_id
                and isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                and math.isfinite(stamp) and 0 <= now-stamp <= STATE_TIMEOUT
                and (self.last_state_stamp is None or stamp >= self.last_state_stamp)
                and state.get('phase') in PHASES)

    def _coordinator_available(self, state, now):
        """Only a fresh verified idle acknowledgement can accept a new edge.

        Its request ID may name the prior action (or be None at startup). This
        check never acknowledges an already pending request, whose identity and
        ongoing lease remain governed by _valid_state instead.
        """
        if not isinstance(state, dict):
            return False
        stamp = state.get('monotonic_s')
        result = state.get('result')
        nested_fault = isinstance(result, dict) and (
            result.get('fault_latched') or result.get('recovery_required'))
        return (state.get('boot_id') == self.boot_id
                and isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                and math.isfinite(stamp) and 0 <= now-stamp <= STATE_TIMEOUT
                and state.get('phase') in TERMINAL and state.get('stop_confirmed') is True
                and not state.get('fault_latched') and not state.get('recovery_required')
                and not nested_fault and state.get('reason') != 'coordinator_stopped'
                and (not self.resident_owner or self.resident_phase == 'holding')
                and self.resident_stop_token is None)

    def step(self, *, now, ready, generation, armed, neutral, hat, b=False, state=None):
        """Return (manual_allowed, macro_velocity). No output survives cancellation."""
        self.prepare_heading = None
        if not math.isfinite(now):
            self.cancel('invalid_clock')
            return False, [0., 0., 0.]
        prior_generation = self.generation
        changed = generation != prior_generation
        self.generation = generation
        resident_safe = self._resident_gate(state, now, ready=ready, armed=armed, b=b,
                                           changed=changed and prior_generation is not None,
                                           neutral=neutral)
        direction = direction_from_hat(*hat)
        if changed or not ready or not armed:
            self.hat_center_seen = False
        if self.waiting:
            # Consume all D-pad activity while busy; no queued or repeated actions.
            self.hat_center_seen = False
            if b:
                self.cancel('button_b')
            elif changed or not ready:
                self.cancel('joystick_disconnected')
            elif not armed:
                self.cancel('teleop_not_armed')
            elif not neutral:
                self.cancel('manual_override')
            if not self.reached_running and now-self.started > PREPARE_TIMEOUT:
                self.cancel('coordinator_prepare_timeout')
            valid = self._valid_state(state, now)
            if valid:
                self.seen_state = True
                self.last_state_stamp = state['monotonic_s']
                phase = state['phase']
                if phase in TERMINAL:
                    if (self._stop_confirmed(state) and self.resident_stop_token is None
                            and (not self.resident_owner or
                                 (resident_safe and self.resident_phase == 'holding'))):
                        self.active = self.waiting = False
                    else:
                        self.cancel('terminal_stop_unconfirmed')
                    return False, [0., 0., 0.]  # Terminal edge itself remains stopped.
                if self.reached_running and phase != 'running':
                    self.cancel('coordinator_phase_regression')
                self.reached_running = self.reached_running or phase == 'running'
            elif self.seen_state:
                self.cancel('coordinator_state_invalid_or_stale')
            if valid and self.active and resident_safe:
                heading = state.get('steering_prepare_heading')
                if heading is not None:
                    if (not isinstance(heading, (int, float)) or isinstance(heading, bool)
                            or not math.isfinite(heading) or not -math.pi <= heading <= math.pi):
                        self.cancel('invalid_steering_prepare_heading')
                    elif state['phase'] != 'preparing':
                        self.cancel('steering_prepare_outside_preparing')
                    else:
                        self.prepare_heading = float(heading)
            if valid and self.active and resident_safe and state['phase'] == 'running':
                try:
                    return False, bounded_velocity(state.get('base_velocity'))
                except ValueError as error:
                    self.cancel(str(error))
            return False, [0., 0., 0.]
        if not ready or not armed or b:
            return False, [0., 0., 0.]
        if not resident_safe or self.resident_stop_token is not None:
            self.hat_center_seen = False
            return False, [0., 0., 0.]
        if self.resident_owner and self.resident_phase != 'holding':
            self.cancel('resident_idle_phase_invalid')
            return False, [0., 0., 0.]
        if not self._coordinator_available(state, now):
            if self.resident_owner:
                self.cancel('resident_idle_coordinator_not_ready')
                return False, [0., 0., 0.]
            # An offline/recovering coordinator cannot accumulate D-pad work.
            # Manual control remains available. Reconnect requires center then
            # a new physical direction edge; a held direction cannot replay.
            self.hat_center_seen = False
            return True, [0., 0., 0.]
        if direction is None:
            self.hat_center_seen = bool(neutral)
        else:
            edge = self.hat_center_seen
            self.hat_center_seen = False
            if direction != 'invalid' and edge and neutral:
                self.request_id, self.direction = self.request_factory(), direction
                self.active = self.waiting = True
                self.cancel_reason = None
                self.started, self.last_state_stamp = now, None
                self.seen_state = self.reached_running = False
                return False, [0., 0., 0.]
        return True, [0., 0., 0.]

    def input_record(self, now, *, armed, neutral, sent_twist, steering_feedback=None):
        return {'boot_id': self.boot_id, 'monotonic_s': now, 'armed': bool(armed),
                'request_id': self.request_id, 'direction': self.direction,
                'active': self.active, 'cancel_reason': self.cancel_reason,
                'awaiting_terminal': self.waiting,
                'neutral': bool(neutral), 'sent_twist': list(sent_twist),
                'arm_resident': {'owner_id': self.resident_owner,
                                 'stop_token': self.resident_stop_token,
                                 'stop_reason': self.resident_stop_reason},
                'steering_feedback': dict(steering_feedback) if steering_feedback is not None else None}
