"""Pure GUI plan authorization; the existing F710 publisher owns all output.

Prepared plans alone never authorize motion. One fresh click consumes one
ticket, including across F710 restarts; cancellation owns zero until a matching
terminal confirms chassis stop, arm cleanup and hand freeze together.
"""
from collections import deque
import hashlib
import json
import math

from f710_gui_trial import finite, text, identifier, GuiTrialGate

KIND = 'gui_motion_plan_v1'
HEARTBEAT_KIND = 'gui_motion_plan_heartbeat_v1'
INPUT_KIND = 'gui_motion_plan_input_v1'
STATE_TIMEOUT, REQUEST_TIMEOUT, GUI_TIMEOUT = .25, 1., .5
PREPARE_TIMEOUT, TOTAL_TIMEOUT = 30., 7200.
MAX_TICKETS, MAX_SEGMENTS = 256, 256
TERMINAL = ('finished', 'aborted')
PHASES = ('preparing', 'running', *TERMINAL)
LOCAL_RECOVERY_POLICY = dict(version=1, max_step_m=.20, max_path_m=1.0,
    max_steps=8, speed_m_s=.05, max_time_s=90.0)
RECOVERY_KEYS = {'id', 'origin_segment_index', 'segment', 'phase', 'monotonic_s'}
RECOVERY_SEGMENT_KEYS = {'dx_m', 'dy_m', 'distance_m', 'speed_limit_m_s'}


def digest(value):
    return isinstance(value, str) and len(value) == 64 and all(c in '0123456789abcdef' for c in value)


class MotionPlanGate:
    _fault = staticmethod(GuiTrialGate._fault)

    @classmethod
    def _stop_proof(cls, state):
        return state.get('stop_confirmed') is True and not cls._fault(state)

    def __init__(self, boot_id, started_s):
        if not text(boot_id) or not finite(started_s):
            raise ValueError('Boot identity and finite startup time required')
        self.boot_id, self.started_s = boot_id, started_s
        self.session_id = self.ticket_id = self.plan_hash = self.request_id = self.ui_owner_id = None
        self.active = self.waiting = False
        self.reason = 'idle'
        self.operator_stop_monotonic_s = None
        self.prepare_heading = self.prepare_headings = None
        self.generation = self.last_now = self.last_state_stamp = self.started = None
        self.segment_index = self.segment_started = self.last_phase = None
        self.segment_kinds = ()
        self.segment_speed_limits = ()
        self.rotation_limit = 0.
        self._seen = deque(maxlen=128)
        self._used_tickets = set()
        self._history_full = False
        self._click_high_water = started_s
        self._reset_local_recovery()

    def _reset_local_recovery(self, policy=None):
        self.local_recovery_policy = dict(policy) if policy else None
        self.recovery_id = 0
        self.recovery_path_m = self.recovery_time_s = 0.
        self.recovery_step = self.recovery_phase = self.recovery_origin = None
        self.recovery_last_tick = self.recovery_last_stamp = None
        self.recovery_alignment_time_s = 0.
        self.recovery_alignment_last_tick = None

    @property
    def busy(self): return self.waiting

    def cancel(self, reason):
        self.prepare_heading = self.prepare_headings = None
        if self.waiting:
            if self.active: self.reason = reason
            self.active = False

    def restore_pending(self, record):
        if (not isinstance(record, dict) or record.get('boot_id') != self.boot_id
                or record.get('kind') != INPUT_KIND or record.get('schema_version') != 1):
            return
        history = record.get('consumed_tickets', [])
        if not isinstance(history, list) or len(history) > MAX_TICKETS:
            self._history_full = True
        else:
            for pair in history:
                if (isinstance(pair, list) and len(pair) == 2 and text(pair[0]) and identifier(pair[1])):
                    self._used_tickets.add(tuple(pair))
                else:
                    self._history_full = True
        session, ticket, rid, plan_hash = (record.get(key) for key in
                                          ('session_id', 'ticket_id', 'request_id', 'plan_hash'))
        if text(session) and identifier(ticket) and identifier(rid):
            self._used_tickets.add((session, ticket))
            self._seen.append((session, rid))
        pending = any(record.get(key) is True for key in ('active', 'awaiting_terminal', 'execution_enabled'))
        if pending:
            # Even a malformed pending identity must never fall back to manual.
            self.session_id, self.ticket_id, self.request_id, self.plan_hash = session, ticket, rid, plan_hash
            self.ui_owner_id = record.get('ui_owner_id')
            self.active, self.waiting = False, True
            self.reason = 'teleop_restarted_pending_plan_stop'

    def _fresh(self, record, now, limit, kind):
        return (isinstance(record, dict) and type(record.get('schema_version')) is int
                and record['schema_version'] == 1 and record.get('kind') == kind
                and record.get('boot_id') == self.boot_id and finite(record.get('monotonic_s'))
                and 0 <= now-record['monotonic_s'] <= limit)

    def _state(self, state, now):
        return (self._fresh(state, now, STATE_TIMEOUT, KIND)
                and text(state.get('session_id')) and state.get('phase') in PHASES)

    def _heartbeat(self, record, owner, now):
        return (self._fresh(record, now, GUI_TIMEOUT, HEARTBEAT_KIND)
                and text(owner) and record.get('ui_owner_id') == owner)

    def _new_click(self, request, now):
        if (not isinstance(request, dict) or not identifier(request.get('request_id'))
                or not text(request.get('session_id')) or not finite(request.get('monotonic_s'))):
            return False
        key = (request['session_id'], request['request_id'])
        if key in self._seen: return False
        self._seen.append(key)
        if not self._fresh(request, now, REQUEST_TIMEOUT, KIND): return False
        stamp = request['monotonic_s']
        result = stamp > self._click_high_water
        self._click_high_water = max(self._click_high_water, stamp)
        return result

    @staticmethod
    def _ticket(prepared):
        return (isinstance(prepared, dict) and identifier(prepared.get('ticket_id'))
                and digest(prepared.get('plan_hash')) and text(prepared.get('ui_owner_id')))

    def _ready(self, state, now):
        prepared = state.get('prepared') if isinstance(state, dict) else None
        return (self._state(state, now) and state['phase'] in TERMINAL
                and state.get('stage') == 'ready' and state.get('can_execute') is True
                and state.get('request_id') is None and self._stop_proof(state)
                and self._ticket(prepared) and prepared.get('eligible') is True
                and not prepared.get('blockers') and not self._fault(prepared)
                and finite(prepared.get('expires_monotonic_s'))
                and now < prepared['expires_monotonic_s'])

    @staticmethod
    def _program_limits(prepared):
        program = prepared.get('program')
        if not isinstance(program, dict): return None
        segments = program.get('segments')
        if not isinstance(segments, list) or not 1 <= len(segments) <= MAX_SEGMENTS: return None
        kinds, speeds = [], []
        for index, segment in enumerate(segments):
            if (not isinstance(segment, dict) or type(segment.get('index')) is not int
                    or segment['index'] != index or segment.get('base_type') not in ('translate', 'rotate', 'hold')):
                return None
            kinds.append(segment['base_type'])
            if program.get('compiler_version') in ('3','4') and 'speed_limit_m_s' not in segment:return None
            cap=segment.get('speed_limit_m_s',0. if segment['base_type']=='hold' else .05)
            if (not finite(cap) or not ((segment['base_type']=='translate' and .02<=cap<=.5)
                    or (segment['base_type']=='rotate' and cap==.05)
                    or (segment['base_type']=='hold' and cap==0.))):return None
            speeds.append(cap)
        reference = program.get('reference')
        config = reference.get('odometry_config') if isinstance(reference, dict) else None
        radius = config.get('driver_chassis_radius_m') if isinstance(config, dict) else None
        if not finite(radius) or radius <= 0: return None
        return tuple(kinds), min(.6, .05/radius), tuple(speeds)

    @staticmethod
    def _recovery_policy(prepared):
        """Only a hash-bound, exact route policy grants extra base primitives.

        Legacy plans retain their existing admission protocol. A malformed new
        policy is rejected, rather than silently granting a weaker permission.
        """
        program = prepared.get('program')
        reference = program.get('reference') if isinstance(program, dict) else None
        if not isinstance(reference, dict) or 'local_recovery_policy' not in reference:
            return None
        policy, source = reference['local_recovery_policy'], program.get('source')
        if (not isinstance(policy, dict) or policy != LOCAL_RECOVERY_POLICY
                or not all(finite(v) for v in policy.values())
                or type(policy.get('version')) is not int or type(policy.get('max_steps')) is not int
                or not isinstance(source, dict) or source.get('type') not in ('route', 'waypoints')
                or program.get('plan_hash') != prepared.get('plan_hash')):
            return False
        try:
            encoded = json.dumps({k: v for k, v in program.items() if k != 'plan_hash'},
                sort_keys=True, separators=(',', ':'), ensure_ascii=False, allow_nan=False).encode('utf-8')
        except (ValueError, TypeError, OverflowError):
            return False
        if hashlib.sha256(encoded).hexdigest() != prepared.get('plan_hash'):
            return False
        return dict(policy)

    def _local_recovery(self, state, now, index, phase, values, heading, headings):
        """Validate one immutable recovery translation under the original ticket.

        This is command authorization only. Independent encoder/range checks,
        stopped-wheel proof and actual path accounting remain in the backend.
        The parent timeline never regresses while a child prepares its wheels.
        """
        record = state.get('local_recovery')
        if self.recovery_last_tick is not None and self.recovery_phase in ('preparing', 'running'):
            self.recovery_time_s += now-self.recovery_last_tick
        if self.recovery_alignment_last_tick is not None:
            self.recovery_alignment_time_s += now-self.recovery_alignment_last_tick
        self.recovery_alignment_last_tick = None
        if self.recovery_alignment_time_s > 12.:
            self.cancel('local_recovery_rejoin_steering_deadline'); return False
        if self.local_recovery_policy and self.recovery_time_s > self.local_recovery_policy['max_time_s']:
            self.cancel('local_recovery_time_budget'); return False
        if record is None:
            self.recovery_last_tick = None
            if self.recovery_step is not None and self.recovery_phase not in ('finished', 'cancelled'):
                self.cancel('local_recovery_disappeared_before_finish')
            self.recovery_step = self.recovery_phase = self.recovery_origin = None
            return False
        self.recovery_last_tick = now
        policy = self.local_recovery_policy
        if policy is None:
            self.cancel('local_recovery_not_authorized'); return False
        if (not isinstance(record, dict) or set(record) != RECOVERY_KEYS
                or phase != 'running' or type(record.get('id')) is not int
                or type(record.get('origin_segment_index')) is not int
                or record['origin_segment_index'] != index
                or record.get('phase') not in ('preparing', 'running', 'finished', 'cancelled')
                or not finite(record.get('monotonic_s'))
                or not 0 <= now-record['monotonic_s'] <= STATE_TIMEOUT
                or record['monotonic_s'] > state['monotonic_s']
                or self.recovery_last_stamp is not None and record['monotonic_s'] < self.recovery_last_stamp):
            self.cancel('invalid_local_recovery_identity_or_clock'); return False
        step = record.get('segment')
        if (not isinstance(step, dict) or set(step) != RECOVERY_SEGMENT_KEYS
                or not all(finite(v) for v in step.values())
                or not 0. < step['distance_m'] <= policy['max_step_m']
                or abs(math.hypot(step['dx_m'], step['dy_m'])-step['distance_m']) > 1e-9
                or step['speed_limit_m_s'] != policy['speed_m_s']):
            self.cancel('invalid_local_recovery_geometry'); return False
        child_phase = record['phase']
        if self.recovery_step is not None and record['id'] == self.recovery_id:
            if step != self.recovery_step or index != self.recovery_origin:
                self.cancel('local_recovery_geometry_changed'); return False
            allowed = {'preparing': ('preparing', 'running', 'cancelled'),
                       'running': ('running', 'finished'), 'finished': ('finished',),
                       'cancelled': ('cancelled',)}
            if child_phase not in allowed[self.recovery_phase]:
                self.cancel('local_recovery_phase_regression_or_skip'); return False
        else:
            if (record['id'] != self.recovery_id+1 or child_phase != 'preparing'
                    or self.recovery_step is not None and self.recovery_phase not in ('finished', 'cancelled')):
                self.cancel('local_recovery_step_replay_or_skip'); return False
            if (record['id'] > policy['max_steps']
                    or self.recovery_path_m+step['distance_m'] > policy['max_path_m']+1e-9):
                self.cancel('local_recovery_path_or_step_budget'); return False
            self.recovery_id = record['id']
            self.recovery_path_m += step['distance_m']
            self.recovery_step, self.recovery_origin = dict(step), index
            self.recovery_alignment_time_s = 0.
        if child_phase == 'cancelled':
            # A preparation that never entered motion may be retired only
            # after the backend independently confirms this exact step stopped.
            # It consumes its original ID/path budget and grants no rejoin turn.
            proof = state.get('local_recovery_status')
            if (not isinstance(proof, dict) or proof.get('stop_confirmed') is not True
                    or type(proof.get('cancelled_step_id')) is not int
                    or proof['cancelled_step_id'] != record['id']):
                self.cancel('invalid_local_recovery_cancel_proof'); return False
        if not (isinstance(values, list) and len(values) == 3 and all(finite(v) for v in values)):
            self.cancel('invalid_local_recovery_velocity'); return False
        vx, vy, wz = values
        dx, dy, distance = step['dx_m'], step['dy_m'], step['distance_m']
        same_direction = (vx*dx+vy*dy >= 0. and abs(vx*dy-vy*dx) <= 1e-9*distance)
        if (wz != 0. or math.hypot(vx, vy) > policy['speed_m_s']
                or not same_direction or child_phase != 'running' and any(values)):
            self.cancel('invalid_local_recovery_velocity'); return False
        if heading is not None:
            self.cancel('invalid_local_recovery_common_steering'); return False
        if headings is not None:
            expected = math.atan2(dy, dx)
            if (not isinstance(headings, list) or len(headings) != 4
                    or not all(finite(v) and abs(v) <= math.pi for v in headings)
                    or child_phase not in ('preparing', 'finished') or any(values)
                    or child_phase == 'preparing' and not all(
                        abs(math.remainder(v-expected, 2*math.pi)) <= 1e-6 for v in headings)):
                self.cancel('invalid_local_recovery_steering'); return False
            if child_phase == 'finished':
                self.recovery_alignment_last_tick = now
        self.recovery_phase, self.recovery_last_stamp = child_phase, record['monotonic_s']
        return True

    def step(self, *, now, ready, generation, manual_armed, neutral, a=False, b=False,
             trial_busy=False, social_busy=False, resident_owner=None,
             request=None, heartbeat=None, state=None):
        zero = [0., 0., 0.]
        self.prepare_heading = self.prepare_headings = None
        if not finite(now) or self.last_now is not None and now < self.last_now:
            self.cancel('invalid_or_reversed_clock'); return self.waiting, zero
        self.last_now = now
        # Preserve B across the gaps between separately acknowledged task
        # operations (dwell/capture have no active motor request).
        if b:
            self.operator_stop_monotonic_s = now
        changed = self.generation is not None and generation != self.generation
        self.generation = generation
        valid_state, click = self._state(state, now), self._new_click(request, now)
        if self.waiting:
            if b: self.cancel('button_b')
            elif changed or not ready: self.cancel('joystick_disconnected_or_generation_changed')
            elif a or manual_armed or not neutral: self.cancel('manual_input_override')
            elif trial_busy or social_busy or resident_owner: self.cancel('other_control_owner')
            elif not self._heartbeat(heartbeat, self.ui_owner_id, now): self.cancel('gui_heartbeat_stale_or_owner_changed')
            if (click and request.get('action') == 'stop' and request.get('session_id') == self.session_id
                    and request.get('target_request_id') == self.request_id):
                self.cancel('gui_stop')
            matching = (valid_state and state.get('session_id') == self.session_id
                and state.get('request_id') == self.request_id and state.get('ticket_id') == self.ticket_id
                and state.get('plan_hash') == self.plan_hash
                and (self.last_state_stamp is None or state['monotonic_s'] >= self.last_state_stamp))
            if not matching:
                prepared = state.get('prepared') if isinstance(state, dict) else None
                if (self.active and self.last_state_stamp is None and self.started is not None
                        and now-self.started <= STATE_TIMEOUT and self._ready(state, now)
                        and state['session_id'] == self.session_id and prepared['ticket_id'] == self.ticket_id
                        and prepared['plan_hash'] == self.plan_hash and prepared['ui_owner_id'] == self.ui_owner_id):
                    return True, zero
                self.cancel('backend_state_invalid_stale_or_identity_changed'); return True, zero
            self.last_state_stamp = state['monotonic_s']
            phase = state['phase']
            if phase in TERMINAL:
                if self._stop_proof(state):
                    self.active = self.waiting = False
                    self.reason = 'terminal_stop_confirmed'
                else: self.cancel('terminal_stop_unconfirmed')
                return True, zero
            if self._fault(state): self.cancel('backend_fault')
            prepared = state.get('prepared')
            if isinstance(prepared, dict) and (prepared.get('ticket_id') != self.ticket_id
                    or prepared.get('plan_hash') != self.plan_hash or prepared.get('ui_owner_id') != self.ui_owner_id):
                self.cancel('prepared_identity_changed')
            if (self.local_recovery_policy is not None and isinstance(prepared, dict)
                    and self._recovery_policy(prepared) != self.local_recovery_policy):
                self.cancel('local_recovery_program_changed')
            index, kind = state.get('active_segment_index'), state.get('active_segment_kind')
            valid_index = (type(index) is int and 0 <= index < len(self.segment_kinds)
                           and kind == self.segment_kinds[index])
            if not valid_index:
                self.cancel('invalid_segment_identity')
            elif self.segment_index is None:
                if index != 0 or phase != 'preparing': self.cancel('initial_segment_must_prepare')
                self.segment_index, self.segment_started, self.last_phase = index, now, phase
            elif index == self.segment_index:
                if self.last_phase == 'running' and phase != 'running': self.cancel('segment_phase_regression')
                self.last_phase = phase
            elif index == self.segment_index+1 and phase == 'preparing' and self.last_phase == 'running':
                self.segment_index, self.segment_started, self.last_phase = index, now, phase
            else:
                self.cancel('segment_skip_or_regression')
            if (self.started is not None and now-self.started > TOTAL_TIMEOUT
                    or phase == 'preparing' and self.segment_started is not None
                    and now-self.segment_started > PREPARE_TIMEOUT):
                self.cancel('motion_plan_deadline')
            values = state.get('base_velocity')
            heading, headings = state.get('steering_prepare_heading'), state.get('steering_prepare_headings')
            recovering = self._local_recovery(state, now, index, phase, values, heading, headings)
            valid_velocity = (isinstance(values, list) and len(values) == 3 and all(finite(v) for v in values)
                              and type(index) is int and 0 <= index < len(self.segment_speed_limits))
            if valid_velocity and not recovering:
                vx, vy, wz = values
                valid_velocity = ((kind == 'translate' and math.hypot(vx, vy) <= self.segment_speed_limits[index] and wz == 0)
                    or (kind == 'rotate' and vx == 0 and vy == 0 and abs(wz) <= self.rotation_limit)
                    or (kind == 'hold' and not any(values))) and (phase == 'running' or not any(values))
            if not valid_velocity: self.cancel('invalid_segment_velocity')
            if not recovering and heading is not None and (not finite(heading) or abs(heading) > math.pi
                    or phase != 'preparing' or kind != 'translate' or headings is not None):
                self.cancel('invalid_common_steering')
            if not recovering and headings is not None and (not isinstance(headings, list) or len(headings) != 4
                    or not all(finite(v) and abs(v) <= math.pi for v in headings)
                    or phase != 'preparing' or kind not in ('translate', 'rotate') or heading is not None):
                self.cancel('invalid_independent_steering')
            if self.active:
                self.prepare_heading = float(heading) if heading is not None else None
                self.prepare_headings = list(headings) if headings is not None else None
                return True, list(values) if phase == 'running' else zero
            return True, zero

        if valid_state:
            prepared = state.get('prepared')
            session_changed = state['session_id'] != self.session_id
            ticket_changed = self._ticket(prepared) and (session_changed or prepared['ticket_id'] != self.ticket_id)
            if session_changed or ticket_changed:
                self.session_id, self.request_id = state['session_id'], None
                self.ticket_id = prepared['ticket_id'] if self._ticket(prepared) else None
                self.plan_hash = prepared['plan_hash'] if self._ticket(prepared) else None
                self.ui_owner_id = None
                self.last_state_stamp = None
            self.reason = 'idle'
        if not click or request.get('action') not in ('execute', 'stop'): return False, zero
        prepared = state.get('prepared') if isinstance(state, dict) else None
        eligible = (request.get('action') == 'execute' and request.get('preview_checked') is True
            and request['monotonic_s'] > self.started_s and self._ready(state, now)
            and request['session_id'] == state['session_id']
            and request.get('ticket_id') == prepared['ticket_id'] and request.get('plan_hash') == prepared['plan_hash']
            and request.get('ui_owner_id') == prepared['ui_owner_id']
            and (state['session_id'], prepared['ticket_id']) not in self._used_tickets
            and not self._history_full and len(self._used_tickets) < MAX_TICKETS
            and self._heartbeat(heartbeat, request.get('ui_owner_id'), now)
            and ready and not changed and neutral and not a and not b and not manual_armed
            and not trial_busy and not social_busy and not resident_owner)
        limits = self._program_limits(prepared) if eligible else None
        recovery_policy = self._recovery_policy(prepared) if limits else False
        if not limits or recovery_policy is False:
            self.reason = 'plan_request_rejected_not_ready'; return False, zero
        self.segment_kinds, self.rotation_limit, self.segment_speed_limits = limits
        self._reset_local_recovery(recovery_policy)
        self.session_id, self.request_id = state['session_id'], request['request_id']
        self.ticket_id, self.plan_hash, self.ui_owner_id = prepared['ticket_id'], prepared['plan_hash'], prepared['ui_owner_id']
        self._used_tickets.add((self.session_id, self.ticket_id))
        self.active = self.waiting = True
        self.started, self.last_state_stamp = now, None
        self.segment_index = self.segment_started = self.last_phase = None
        self.reason = 'gui_plan_execute_authorized'
        return True, zero

    def input_record(self, now, *, manual_armed, neutral, ready, sent_twist,
                     steering_feedback=None, arm_resident_owner=None, other_control_busy=False):
        return dict(schema_version=1, kind=INPUT_KIND, boot_id=self.boot_id,
            session_id=self.session_id, ticket_id=self.ticket_id, plan_hash=self.plan_hash,
            request_id=self.request_id, ui_owner_id=self.ui_owner_id, monotonic_s=now,
            active=self.active, awaiting_terminal=self.waiting, execution_enabled=self.active and self.waiting,
            manual_armed=bool(manual_armed), neutral=bool(neutral), ready=bool(ready), reason=self.reason,
            operator_stop_monotonic_s=self.operator_stop_monotonic_s,
            sent_twist=list(sent_twist), steering_feedback=dict(steering_feedback) if steering_feedback else None,
            arm_resident_owner=arm_resident_owner, joystick_generation=self.generation,
            other_control_busy=bool(other_control_busy), consumed_tickets=[list(pair) for pair in sorted(self._used_tickets)])
