#!/usr/bin/env python3
"""Pure evidence checks for stopping optional expression and retaining navigation.

This module does not send commands, sleep, open devices or relax arm guards.
Only a bounded, isolated speed-protection event may enter the recovery path.
Fresh direct telemetry must prove disabled/stationary arms and frozen hands
before, and throughout, any subsequent base-only movement.
"""
import math
import re

ARM_KEYS = {f'can{bus}:{joint}' for bus in (0, 1) for joint in range(1, 8)}
SIDES = {'can0': 'left', 'can1': 'right'}
HAND_IDS = {'can0': 0x28, 'can1': 0x27}
RECOVERY_TIMEOUT_S = 6.
STABLE_S = .5
STOP_ERRORS = frozenset((None, 'Operator/process stop',
    'Motion coordinator lease stopped/stale/changed',
    'Program lease identity/freshness mismatch',
    'Program arm feedback identity/phase unavailable',
    'All fourteen arms must remain enabled during finger motion'))


class UpperProofPending(RuntimeError):
    """New samples or the initial continuous stopped interval are pending."""


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def require(value, reason):
    if not value:
        raise RuntimeError('Upper-body recovery: '+reason)


def speed_joint(error):
    match = re.fullmatch(r'Speed: (can[01]:[1-7])', str(error))
    return match[1] if match else None


def match_identity(record, identity):
    return isinstance(record, dict) and all(record.get(k) == v for k, v in identity.items())


def validate_speed_abort(result, before, program, identity, detected_s, last_state):
    """Reject concurrent health/position faults, gross overspeed or wrong results."""
    require(match_identity(result, identity), 'arm result identity changed')
    joint = speed_joint(result.get('error'))
    require(joint is not None and not result.get('cleanup_error'), 'not an isolated arm speed event')
    states = result.get('abort_feedback')
    baseline = before.get('baseline_rad', {})
    require(isinstance(states, dict) and set(states) == set(baseline) == ARM_KEYS,
            'complete abort feedback/baseline required')
    reference = program['reference']['native_arm_positions']
    require(set(reference) == ARM_KEYS and all(finite(v) and abs(v-reference[k]) <= math.radians(2)
            for k, v in baseline.items()), 'captured reference changed')
    require(match_identity(last_state, identity) and last_state.get('boot_id') == program['reference']['boot_id']
            and finite(last_state.get('monotonic_s')) and 0 <= detected_s-last_state['monotonic_s'] <= .25,
            'last checked arm state identity/freshness invalid')
    desired = last_state.get('targets_rad', {})
    require(set(desired) == ARM_KEYS and all(finite(v) for v in desired.values()),
            'last checked arm targets unavailable')
    from motion_program import active_joints
    active = set(active_joints(program))
    segment = program['segments'][identity['segment_index']]
    selected = {key for key in active if segment['arm_cue'] in (SIDES[key.split(':')[0]], 'both')
                and segment['elbow_delta_deg'] > 0}
    require(all(baseline[k]-1e-12 <= value <= baseline[k]+
                (math.radians(segment['elbow_delta_deg']) if k in selected else 0.)+1e-12
                for k,value in desired.items()), 'checked targets outside current segment envelope')
    for key, state in states.items():
        fields = ('position_rad', 'velocity_rad_s', 'reported_torque_Nm',
                  'mos_temperature_C', 'rotor_temperature_C', 'time')
        require(isinstance(state, dict) and all(finite(state.get(k)) for k in fields),
                'nonfinite/missing abort sample '+key)
        require(0 <= detected_s-state['time'] <= .25, 'abort sample stale/future '+key)
        require(type(state.get('status_nibble')) is int and state['status_nibble'] == 1,
                'hardware state fault '+key)
        require(max(state['mos_temperature_C'], state['rotor_temperature_C']) < 50,
                'temperature fault '+key)
        motor = int(key[-1])
        torque = 3. if key in active else 2.5 if motor == 4 else 2. if motor in (1, 2) else .60
        require(abs(state['reported_torque_Nm']) <= torque, 'torque fault '+key)
        # The arm worker already stopped. This is a classification ceiling,
        # not a new permitted operating speed or a bypass of its .20 limit.
        require(abs(state['velocity_rad_s']) <= .50, 'gross arm overspeed '+key)
        require(key == joint or abs(state['velocity_rad_s']) <= (.50 if key in selected else .20),
                'concurrent joint overspeed '+key)
        if key in active:
            lower = baseline[key] if key == 'can0:4' and -math.radians(1) < baseline[key] < 0 else 0.
            tolerance = 25/65535 if lower < 0. else 0.
            require(lower-tolerance <= state['position_rad'] <= 2.443461, 'native elbow limit '+key)
        if key not in selected:
            require(abs(state['position_rad']-baseline[key]) <= math.radians(2), 'hold drift '+key)
        else:
            side = SIDES[key.split(':')[0]]
            amplitude = max(s['elbow_delta_deg'] for s in program['segments'] if s['arm_cue'] in (side, 'both'))
            delta = state['position_rad']-baseline[key]
            require(-math.radians(3) <= delta <= math.radians(amplitude+3), 'elbow excursion '+key)
            require(abs(state['position_rad']-desired[key]) <= math.radians(5), 'elbow tracking '+key)
    require(abs(states[joint]['velocity_rad_s']) > (.50 if joint in active else .20),
            'speed error disagrees with abort sample')
    return joint


def stopped_worker_targets(results, before, identity, worker_parts):
    """Extract the measured freeze target only from this execution's final files."""
    for part in worker_parts:
        require(match_identity(results.get(part), identity), part+' result identity changed')
        require(not results[part].get('cleanup_error'), part+' cleanup failed')
    if 'hands' not in worker_parts:
        return {}
    hands = results['hands']
    require(hands.get('error') in STOP_ERRORS, 'hand fault is not a requested stop')
    if hands.get('no_write') is True:
        targets = before.get('origins_raw')
    else:
        freeze = hands.get('freeze', {})
        require(isinstance(freeze, dict) and freeze.get('confirmed') is True,
                'hand freeze unconfirmed')
        targets = freeze.get('targets')
    require(isinstance(targets, dict) and set(targets) == set(SIDES), 'two hand stop targets missing')
    require(all(isinstance(v, list) and len(v) == 6 and all(type(x) is int and 0 <= x <= 255 for x in v)
                for v in targets.values()), 'invalid hand stop targets')
    return {bus: list(values) for bus, values in targets.items()}


class UpperStoppedProof:
    """Read-only proof with no stale/invalid grace once navigation resumes."""
    def __init__(self, boot_id, released_s, hand_targets):
        self.boot_id, self.released_s, self.hand_targets = boot_id, released_s, hand_targets
        self.since = None
        self.arm_origin = None
        self.ready = False
        self.last_observed_s = None

    def data(self, value, reason):
        if not value and not self.ready:
            self.since = None
            self.arm_origin = None
            raise UpperProofPending(reason)
        require(value, reason)

    def observe(self, upper, now, *, wheels_stopped):
        require(finite(now) and now >= self.released_s and
                (self.last_observed_s is None or now >= self.last_observed_s), 'proof clock regressed/invalid')
        if self.last_observed_s is not None and now-self.last_observed_s > .25:
            require(not self.ready, 'upper observation gap after recovery')
            self.since = None
            self.arm_origin = None
        self.last_observed_s = now
        self.data(isinstance(upper, dict) and upper.get('kind') == 'upper_body'
                and type(upper.get('schema_version')) is int and upper['schema_version'] == 1
                and upper.get('boot_id') == self.boot_id and upper.get('online') is True
                and upper.get('timestamp_source') == 'host_receive'
                and upper.get('physical_mapping') == SIDES
                and not upper.get('paused_for_controller'), 'direct upper telemetry missing/invalid')
        header = upper.get('monotonic_ns')
        self.data(finite(header) and 0 <= now-header/1e9 <= .25, 'upper publication stale/future')
        positions = {}
        stationary = True
        unsettled_torque = []
        for bus, side in SIDES.items():
            arms = upper.get('arms', {}).get(side, {})
            self.data(isinstance(arms, dict) and set(arms) == {str(i) for i in range(1, 8)},
                    'fourteen native arm samples required')
            for motor, item in arms.items():
                key = bus+':'+motor
                fields = ('position_rad', 'velocity_rad_s', 'reported_torque_Nm',
                          'mos_temperature_C', 'rotor_temperature_C', 'monotonic_ns')
                self.data(isinstance(item, dict) and item.get('valid') is True and item.get('bus') == bus
                        and all(finite(item.get(k)) for k in fields), 'arm feedback invalid '+key)
                stamp = item['monotonic_ns']/1e9
                self.data(self.released_s < stamp <= header/1e9 and 0 <= now-stamp <= .25,
                        'arm sample not fresh after release '+key)
                require(type(item.get('status_nibble')) is int and item['status_nibble'] == 0,
                        'arm not disabled/healthy '+key)
                require(max(item['mos_temperature_C'], item['rotor_temperature_C']) < 50,
                        'arm overtemperature '+key)
                if abs(item['reported_torque_Nm']) > .60:
                    require(not self.ready, 'disabled arm torque '+key)
                    unsettled_torque.append(key)
                positions[key] = item['position_rad']
                stationary = stationary and abs(item['velocity_rad_s']) <= (.20 if self.ready else .05)
            if bus not in self.hand_targets:
                continue
            hand = upper.get('hands', {}).get(side, {})
            self.data(isinstance(hand, dict) and hand.get('valid') is True and hand.get('bus') == bus
                    and hand.get('can_id') == HAND_IDS[bus], 'O6 feedback invalid '+bus)
            values = {}
            for field in ('position_raw', 'temperature_raw', 'fault_raw'):
                item = hand.get('fields', {}).get(field, {})
                value, stamp = item.get('values'), item.get('monotonic_ns')
                self.data(isinstance(value, list) and len(value) == 6
                        and all(type(v) is int and 0 <= v <= 255 for v in value)
                        and finite(stamp) and self.released_s < stamp/1e9 <= header/1e9
                        and 0 <= now-stamp/1e9 <= (.25 if field == 'position_raw' else 1.25),
                        'O6 field stale/invalid '+bus+'/'+field)
                values[field] = value
            require(not any(values['fault_raw']) and max(values['temperature_raw']) < 45,
                    'O6 hardware health fault '+bus)
            require(max(abs(a-b) for a,b in zip(values['position_raw'], self.hand_targets[bus])) <= 2,
                    'O6 moved from frozen target '+bus)
        if self.arm_origin is not None:
            require(all(abs(v-self.arm_origin[k]) <= math.radians(2) for k,v in positions.items()),
                    'disabled arm moved outside stopped envelope')
        if self.ready:
            require(stationary, 'disabled arm started moving')
            return True
        # Healthy disabled motors may still unload immediately after shutdown.
        # Check every arm/hand fault above before waiting; the caller retains the
        # original total deadline and no base movement is permitted while pending.
        self.data(not unsettled_torque, 'disabled arm torque settling '+','.join(unsettled_torque))
        if not stationary or not wheels_stopped:
            self.since = None
            self.arm_origin = None
            return False
        if self.since is None:
            self.since, self.arm_origin = now, positions
        self.ready = now-self.since >= STABLE_S
        return self.ready
