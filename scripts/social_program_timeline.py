#!/usr/bin/env python3
"""Validated native program timeline and explicit worker lease binding.

No device access or command output. Native deltas come only from the shared
motion_program compiler/sampler, never from MuJoCo qpos or display mappings.
"""
import math

import social_session as ipc
from arm_semantic_trial import ELBOW_NATIVE_LIMITS

ELBOW_SIDES = {'can0:4': 'left', 'can1:4': 'right'}
HAND_SIDES = {'can0': 'left', 'can1': 'right'}
RIGHT_FOREARM_CAPTURE = {
    'joint': 'can1:5', 'alternate_interval_rad': [-.80, -.50],
    'observation': '2026-11-01 user confirmed right arm naturally hanging and not manually rotated',
    'behavior': 'capture fresh measured position and hold; no zero correction or motion on this joint',
}
RIGHT_FOREARM_RECONFIRMED_CAPTURE = {
    'joint': 'can1:5',
    'alternate_interval_rad': [-0.9317540245670255-math.radians(1),
                               -0.9317540245670255+math.radians(1)],
    'observed_center_rad': -0.9317540245670255,
    'observation': '2026-11-03 user confirmed right arm vertically hanging and cables normal; '
                   '12 consecutive disabled feedback samples had the same J5 position',
    'behavior': 'capture fresh measured position and hold; no zero correction or motion on this joint',
}
RIGHT_FOREARM_CAPTURE_REGIONS = (RIGHT_FOREARM_CAPTURE, RIGHT_FOREARM_RECONFIRMED_CAPTURE)
# The inherited J5 commissioning preflight uses strict absolute windows for
# J1--J4. Allow J4 capture up to its existing native upper limit here; the exact
# signed start and the planned relative excursion remain separately checked.
CAPTURE_POSE_WINDOWS = {'can0:3': .50, 'can1:5': .96,
                       'can0:4': math.nextafter(ELBOW_NATIVE_LIMITS[1], math.inf),
                       'can1:4': math.nextafter(ELBOW_NATIVE_LIMITS[1], math.inf)}


def finite(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def baseline_region_valid(baseline):
    """Shared coordinated-action capture window; this does not authorize movement."""
    return not baseline_region_errors(baseline)


def _elbow_capture_valid(key, value):
    # Preserve the previously accepted near-zero capture region for an elbow
    # that only holds. Actual moving elbows still require signed native start
    # and target checks in both reference admission and the motor writer.
    return finite(value) and (abs(value) < .20
        or ELBOW_NATIVE_LIMITS[0] <= value <= ELBOW_NATIVE_LIMITS[1])


def baseline_region_warnings(baseline):
    """Historical near-zero elbow starts are advisory, not mechanical limits.

    A warning never authorizes the target excursion or an uncalibrated shoulder
    or wrist pose. Those retain their independent admission/trajectory checks.
    """
    if not isinstance(baseline, dict):
        return []
    warnings = []
    for key, side in (('can0:4', '左臂'), ('can1:4', '右臂')):
        value = baseline.get(key)
        if _elbow_capture_valid(key, value) and abs(value) >= .20:
            warnings.append(f'{side} J4 ({key}) 当前 {math.degrees(value):.1f}°，超出早期近零调试窗口；'
                            '将从当前实测角度开始，相对屈肘目标仍须在原生范围内')
    return warnings


def baseline_region_errors(baseline):
    """Native elbow starts plus retained shoulder/wrist capture admission."""
    expected = {f'{bus}:{motor}' for bus in ('can0', 'can1') for motor in range(1, 8)}
    if not isinstance(baseline, dict) or set(baseline) != expected:
        return ['需要全部14个关节的新鲜原生位置']
    errors = []
    for key, value in baseline.items():
        if not finite(value):
            errors.append(key+': 位置数值无效')
            continue
        if key in ELBOW_SIDES:
            if not _elbow_capture_valid(key, value):
                side = '左臂' if key.startswith('can0:') else '右臂'
                errors.append(f'{side} J4 ({key}) 当前 {math.degrees(value):.1f}°，超出已有原生肘关节起始范围')
            continue
        normal_limit = 1.05 if key == 'can0:5' else .50 if key == 'can0:3' else .20 if int(key[-1]) <= 4 else .35
        if abs(value) < normal_limit:
            continue
        if key == 'can1:5' and any(region['alternate_interval_rad'][0] <= value <=
                                   region['alternate_interval_rad'][1]
                                   for region in RIGHT_FOREARM_CAPTURE_REGIONS):
            continue
        side = '左臂' if key.startswith('can0:') else '右臂'
        normal = math.degrees(normal_limit)
        allowed = f'−{normal:.1f}°～{normal:.1f}°以内'
        if key == 'can1:5':
            for region in RIGHT_FOREARM_CAPTURE_REGIONS:
                low, high = map(math.degrees, region['alternate_interval_rad'])
                allowed += f'，或 {low:.1f}°～{high:.1f}°'
        errors.append(f'{side} J{key[-1]} ({key}) 当前 {math.degrees(value):.1f}°，已验证起始范围：{allowed}')
    return errors


def capture_evidence(baseline):
    value = baseline['can1:5']
    matched = next((region for region in RIGHT_FOREARM_CAPTURE_REGIONS
                    if region['alternate_interval_rad'][0] <= value <= region['alternate_interval_rad'][1]), None)
    return {**(matched or RIGHT_FOREARM_CAPTURE),
            'measured_position_rad': baseline['can1:5'],
            'alternate_interval_used': matched is not None,
            'start_pose_warnings': baseline_region_warnings(baseline)}


class ProgramContext:
    def __init__(self, program, session_id, ticket_id, plan_hash, *, endpoint=None):
        from motion_program import validate_program, program_hash, sample_segment, active_joints
        self.program = validate_program(program)
        ipc.require(program_hash(self.program) == plan_hash and self.program['plan_hash'] == plan_hash,
                    'Program hash mismatch')
        self.endpoint = endpoint if endpoint is not None else ipc.MotionPlanEndpoint(session_id, ticket_id, plan_hash)
        self.sample_segment = sample_segment
        self.active_joints = tuple(active_joints(self.program))
        ipc.require(set(self.active_joints) <= set(ELBOW_SIDES), 'Unsupported native program joints')
        self.session_id, self.ticket_id, self.plan_hash = session_id, ticket_id, plan_hash
        self.request_id = None
        self.index, self.elapsed, self.phase = 0, 0., 'preparing'
        self.segment_done, self.started = False, False
        self.last_stamp = None
        self.settled_since = self.return_started = None
        self.amplitudes_deg = {key: max((s['elbow_delta_deg'] for s in self.program['segments']
            if s['arm_cue'] in (side, 'both')), default=0.) for key, side in ELBOW_SIDES.items()}
        self.hand_excursions = {bus: max((-s['finger_raw_delta'] for s in self.program['segments']
            if s['hand_cue'] in (side, 'both')), default=0.) for bus, side in HAND_SIDES.items()}

    @property
    def segment(self):
        return self.program['segments'][self.index]

    @property
    def complete(self):
        return self.segment_done and self.index == len(self.program['segments'])-1

    def metadata(self):
        return dict(session_id=self.session_id, request_id=self.request_id, ticket_id=self.ticket_id,
                    plan_hash=self.plan_hash, segment_index=self.index, segment_done=self.segment_done)

    def lease(self, folder, request_id):
        lease = self.endpoint.check_lease(folder, request_id)
        expected = dict(boot_id=ipc.BOOT, session_id=self.session_id, request_id=request_id,
                        ticket_id=self.ticket_id, plan_hash=self.plan_hash)
        ipc.require(isinstance(lease, dict) and all(lease.get(k) == v for k, v in expected.items())
                    and ipc.fresh(lease) and lease.get('continue') is True,
                    'Program lease identity/freshness mismatch')
        self.request_id = request_id
        stamp = lease['monotonic_s']
        ipc.require(self.last_stamp is None or stamp >= self.last_stamp, 'Program lease clock regressed')
        self.last_stamp = stamp
        phase = lease.get('phase')
        ipc.require(phase in ('preparing', 'running', 'settling', 'finishing'), 'Invalid program lease phase')
        if phase == 'finishing':
            ipc.require(self.complete and lease.get('stationary') is True, 'Premature program finish')
            self.phase = phase
            return lease
        index, elapsed = lease.get('segment_index'), lease.get('segment_elapsed_s')
        ipc.require(type(index) is int and 0 <= index < len(self.program['segments'])
                    and finite(elapsed) and elapsed >= 0., 'Invalid program segment index/time')
        if index != self.index:
            ipc.require(index == self.index+1 and self.segment_done and phase == 'preparing' and elapsed == 0.,
                        'Program segment replay/skip or unconfirmed previous return')
            self.index, self.elapsed, self.segment_done, self.started = index, 0., False, False
            self.settled_since = self.return_started = None
        if phase == 'preparing':
            ipc.require((not self.started or self.segment_done) and elapsed == 0.
                        and lease.get('stationary') is True, 'Unsafe preparation reset during active segment')
        else:
            ipc.require(elapsed >= self.elapsed, 'Program segment time regressed')
            if phase == 'settling':
                ipc.require(elapsed >= self.segment['duration_s'], 'Settling before segment trajectory ends')
            ipc.require(not self.segment_done or elapsed >= self.segment['duration_s'], 'Completed segment replay')
            self.elapsed, self.started = elapsed, True
        self.phase = phase
        return lease

    def point(self):
        elapsed = 0. if self.phase == 'preparing' else self.elapsed
        if self.phase in ('settling', 'finishing'):
            elapsed = max(elapsed, self.segment['duration_s'])
        return self.sample_segment(self.program, self.index, elapsed)

    def update_settled(self, point_done, okay, now):
        if not point_done:
            self.settled_since = self.return_started = None
            return False
        if self.return_started is None:
            self.return_started = now
        if self.segment_done:
            ipc.require(okay, 'Completed program segment drifted from baseline')
            return True
        self.settled_since = (self.settled_since if self.settled_since is not None else now) if okay else None
        if okay and now-self.settled_since >= .15:
            self.segment_done = True
        ipc.require(self.segment_done or now-self.return_started <= 2., 'Program return settle timed out')
        return self.segment_done

    def current_active_joints(self):
        return tuple(key for key, side in ELBOW_SIDES.items()
                     if self.segment['arm_cue'] in (side, 'both') and self.segment['elbow_delta_deg'] > 0.)

    def check_inactive_arms(self, states, baseline):
        selected = self.current_active_joints() if self.phase in ('running', 'settling') else ()
        for key, state in states.items():
            if key not in selected:
                ipc.require(abs(state['position_rad']-baseline[key]) <= math.radians(2)
                            and abs(state['velocity_rad_s']) <= .20, 'Inactive program joint drift/speed: '+key)

    def check_arm_targets(self, desired, baseline):
        selected = self.current_active_joints() if self.phase in ('running', 'settling') else ()
        ipc.require(set(desired) == set(baseline), 'Program changed arm destination set')
        for key, value in desired.items():
            amplitude = math.radians(self.segment['elbow_delta_deg']) if key in selected else 0.
            ipc.require(finite(value) and baseline[key]-1e-12 <= value <= baseline[key]+amplitude+1e-12,
                        'Program target outside current native segment envelope: '+key)

    def check_arm_reference(self, baseline):
        reference = self.program['reference']['native_arm_positions']
        ipc.require(isinstance(reference, dict) and set(reference) == set(baseline)
                    and all(finite(reference[k]) and abs(v-reference[k]) <= math.radians(2)
                            for k, v in baseline.items()), 'Arm start differs from compiled preview reference')

    def check_hand_reference(self, origins):
        reference = self.program['reference']['hands_raw']
        ipc.require(isinstance(reference, dict) and set(reference) == set(origins), 'Missing compiled hand reference')
        for bus, actual in origins.items():
            values = reference[bus]
            ipc.require(isinstance(values, list) and len(values) == 6 and
                        all(finite(v) and 0 <= v <= 255 and abs(a-v) <= 2 for a, v in zip(actual, values)),
                        'Hand start differs from compiled preview reference')

    def check_hand_targets(self, bus, desired, origin):
        side = HAND_SIDES[bus]
        delta = self.segment['finger_raw_delta'] if self.phase in ('running', 'settling') and self.segment['hand_cue'] in (side, 'both') else 0.
        ipc.require(len(desired) == 6 and desired[:2] == origin[:2]
                    and all(finite(value) and 0 <= value <= 255 and start+delta-.5 <= value <= start+.5
                            for value,start in zip(desired[2:],origin[2:])),
                    'Program hand target outside current native segment envelope: '+bus)
