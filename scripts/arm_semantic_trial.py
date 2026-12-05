#!/usr/bin/env python3
"""One attended low forward-reach gesture, followed by continuous pose hold.

Right elbow J4 moves in native encoder convention, pauses, returns (or retracts).
All other arm joints stay at their start angles. No Cartesian calibration claim.
Default is offline plan only. B/STOP/service stop disables all fourteen joints.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import struct
import time

import arm_pose_hold as hold

common = hold.common
TARGET = 'can1:4'
LEFT_TARGET = 'can0:4'
ACTIVE_TARGETS = (TARGET,)
PROFILE = 'reach'
AMPLITUDE = math.radians(20)
ELBOW_NATIVE_LIMITS = (0., 2.443461)  # Original V10 description, not CAD's placeholder +/-pi.
RAMP_END, OUT_END, PAUSE_END, RETURN_END, ACCEPT_AT = 5., 13., 16., 24., 26.
# Right proximal joints must hold the load displaced by elbow flexion.
# These are host monitoring thresholds, not firmware torque/current limits.
GAINS = {f'{b}:{m}': ((30., 2.5) if b == 'can1' and m in (1, 2, 4) else (15., 1.5))
         for b, m in hold.JOINTS}
TORQUES = {f'{b}:{m}': (2. if b == 'can1' and m in (1, 2, 4) else .60) for b, m in hold.JOINTS}
SPEEDS = {f'{b}:{m}': .20 for b, m in hold.JOINTS}
DUET_STAGE_TIMES = ((5., 13., 15., 23.), (23., 31., 33., 41.), (41., 49., 51., 59.))


def configure_profile(name):
    global PROFILE, AMPLITUDE, ACTIVE_TARGETS, DUET_STAGE_TIMES
    global RAMP_END, OUT_END, PAUSE_END, RETURN_END, ACCEPT_AT
    common.require(name in ('reach', 'retract', 'wave20', 'duet', 'duet_fast'),
                   'Unknown fixed gesture profile')
    PROFILE = name
    ACTIVE_TARGETS = (LEFT_TARGET, TARGET) if is_duet() else (TARGET,)
    DUET_STAGE_TIMES = ((5., 13., 15., 23.), (23., 31., 33., 41.), (41., 49., 51., 59.))
    AMPLITUDE = math.radians(-10 if name == 'retract' else 20)
    RAMP_END, OUT_END, PAUSE_END, RETURN_END, ACCEPT_AT = 5., 13., 16., 24., 26.
    for b, m in hold.JOINTS:
        key = f'{b}:{m}'
        GAINS[key] = (30., 2.5) if b == 'can1' and m in (1, 2, 4) else (15., 1.5)
        TORQUES[key] = 2. if b == 'can1' and m in (1, 2, 4) else .60
        SPEEDS[key] = .20
    if name == 'retract':
        ACCEPT_AT = 15.
    elif name == 'wave20':
        RAMP_END, OUT_END, PAUSE_END, RETURN_END, ACCEPT_AT = 5., 13., 15., 23., 25.
        # Attended elbow-only adjustment after gesture_01 reached +14.58deg
        # at 2.003Nm with no drive fault, and retract_01 returned normally.
        # Keep all other guards and the 2deg tracking acceptance unchanged.
        TORQUES[TARGET] = 2.5
    elif is_duet():
        RAMP_END, OUT_END, PAUSE_END, RETURN_END, ACCEPT_AT = 5., 13., 15., 59., 61.
        for m in (1, 2, 4):
            GAINS[f'can0:{m}'] = (30., 2.5)
            TORQUES[f'can0:{m}'] = 2.5 if m == 4 else 2.
        TORQUES[TARGET] = 2.5
        if name == 'duet_fast':
            DUET_STAGE_TIMES = ((5., 9., 10., 14.), (14., 18., 19., 23.), (23., 27., 28., 32.))
            RAMP_END, OUT_END, PAUSE_END, RETURN_END, ACCEPT_AT = 5., 9., 10., 32., 34.
            for key in ACTIVE_TARGETS:
                SPEEDS[key] = .35


def is_duet():
    return PROFILE in ('duet', 'duet_fast')


def planned_peak_speed():
    return abs(AMPLITUDE)*1.875/(OUT_END-RAMP_END)


def gesture_name():
    return {'reach': 'right_low_forward_reach_pause_return',
            'retract': 'right_slow_retract',
            'wave20': 'right_forearm_lift20_pause_return',
            'duet': 'left_then_right_then_both_elbows20_return',
            'duet_fast': 'left_then_right_then_both_elbows20_return_fast'}[PROFILE]


def smooth(x):
    x = min(max(x, 0.), 1.)
    return 10*x**3-15*x**4+6*x**5


def progress(t):
    if PROFILE == 'retract':
        return smooth((t-RAMP_END)/(OUT_END-RAMP_END))
    if t <= RAMP_END:
        return 0.
    if t < OUT_END:
        return smooth((t-RAMP_END)/(OUT_END-RAMP_END))
    if t <= PAUSE_END:
        return 1.
    if t < RETURN_END:
        return smooth((RETURN_END-t)/(RETURN_END-PAUSE_END))
    return 0.


def goals(t, baseline):
    q = dict(baseline)
    for key in ACTIVE_TARGETS:
        value = progress(t)
        if is_duet():
            value = 0.
            for index in ((0, 2) if key == LEFT_TARGET else (1, 2)):
                start, outward, pause, returned = DUET_STAGE_TIMES[index]
                if start < t < outward:
                    value = smooth((t-start)/(outward-start))
                elif outward <= t <= pause:
                    value = 1.
                elif pause < t < returned:
                    value = smooth((returned-t)/(returned-pause))
        q[key] += AMPLITUDE*value
    return q


def native_lower_bound(key, baseline):
    """Temporary captured-start allowance, never a stored encoder zero change."""
    if is_duet() and key == LEFT_TARGET and baseline[key] < 0.:
        common.require(abs(baseline[key]) < math.radians(1),
                       'Left elbow start outside temporary measured-start region')
        return baseline[key]
    return ELBOW_NATIVE_LIMITS[0]


class GestureWire(hold.HoldWire):
    def send(self, bus, cid, data, *, kind):
        if kind != 'mit':
            return super().send(bus, cid, data, kind=kind)
        key = f'{bus}:{cid}'
        common.require(self.allow_commands and (bus, cid) in hold.JOINTS and len(data) == 8
                       and key in self.origins, 'Invalid gesture destination/origin')
        pm, vm, tm = self.limits[key]
        end = self.origins[key]+(AMPLITUDE if key in ACTIVE_TARGETS else 0.)
        low, high = sorted((self.origins[key], end))
        if key in ACTIVE_TARGETS:
            common.require(native_lower_bound(key, self.origins) <= low <= high <= ELBOW_NATIVE_LIMITS[1],
                           'Native elbow limit violation')
        p = (data[0] << 8) | data[1]
        v = (data[2] << 4) | (data[3] >> 4)
        k = ((data[3] & 15) << 8) | data[4]
        d = (data[5] << 4) | (data[6] >> 4)
        tau = ((data[6] & 15) << 8) | data[7]
        kp, kd = GAINS[key]
        common.require(common.uint(low, -pm, pm, 16) <= p <= common.uint(high, -pm, pm, 16)
                       and v == common.uint(0, -vm, vm, 12)
                       and 0 <= k <= common.uint(kp, 0, 500, 12)
                       and d == common.uint(kd, 0, 5, 12)
                       and tau == common.uint(0, -tm, tm, 12), 'Gesture outside fixed wire envelope')
        common.require(self.sockets[bus].send(struct.pack('=IBB2x64s', cid, 8, 1, data)) == 72,
                       'Short CAN send')

    def command(self, desired, gain_fraction):
        for bus, m in hold.JOINTS:
            key = f'{bus}:{m}'
            kp, kd = GAINS[key]
            self.send(bus, m, common.mit(desired[key], kp*gain_fraction, kd, self.limits[key]), kind='mit')


def check(wire, baseline, desired, statuses):
    now = time.monotonic()
    common.require(set(wire.states) == set(baseline) == set(desired) and len(baseline) == 14,
                   'Missing arm feedback/targets')
    for key, s in wire.states.items():
        common.require(0 <= now-s['time'] <= .15, f'Stale feedback: {key}')
        common.require(s['status_nibble'] in statuses, f'Unexpected state: {key}')
        common.require(all(math.isfinite(s[k]) for k in ('position_rad', 'velocity_rad_s',
                       'reported_torque_Nm', 'mos_temperature_C', 'rotor_temperature_C')),
                       f'Nonfinite feedback: {key}')
        common.require(max(s['mos_temperature_C'], s['rotor_temperature_C']) < 50,
                       f'Temperature: {key}')
        delta = s['position_rad']-baseline[key]
        if key in ACTIVE_TARGETS:
            common.require(min(0., AMPLITUDE)-math.radians(3) <= delta <=
                           max(0., AMPLITUDE)+math.radians(3), 'Elbow excursion')
            lower = native_lower_bound(key, baseline)
            # One native position LSB only around the captured negative left start.
            tolerance = 2*wire.limits[key][0]/65535 if lower < 0. else 0.
            common.require(lower-tolerance <= s['position_rad'] <= ELBOW_NATIVE_LIMITS[1],
                           'Native elbow limit violation')
            common.require(abs(s['position_rad']-desired[key]) <= math.radians(5), 'Elbow tracking error')
        else:
            common.require(abs(delta) <= math.radians(2), f'Hold drift: {key}')
        common.require(abs(s['velocity_rad_s']) <= SPEEDS[key], f'Speed: {key}')
        common.require(abs(s['reported_torque_Nm']) <= TORQUES[key], f'Torque: {key}')


def analyze(rows, baseline):
    q0 = baseline[TARGET]
    endpoints = []
    points = (((OUT_END+PAUSE_END)/2., q0+AMPLITUDE), (ACCEPT_AT, q0))
    if PROFILE == 'reach':
        points = ((15., q0+AMPLITUDE), (26., q0))
    elif PROFILE == 'retract':
        points = ((14.9, q0+AMPLITUDE),)
    requested = [(TARGET, t, goal) for t, goal in points]
    if is_duet():
        requested = []
        _, both_out, both_pause, _ = DUET_STAGE_TIMES[2]
        for key, stage in zip(ACTIVE_TARGETS, DUET_STAGE_TIMES[:2]):
            _, first_out, first_pause, first_return = stage
            requested.extend((key, t, baseline[key]+delta) for t, delta in
                             (((first_out+first_pause)/2., AMPLITUDE), (first_return-.1, 0.),
                              ((both_out+both_pause)/2., AMPLITUDE), (ACCEPT_AT, 0.)))
    for key, t, goal in requested:
        row = min(rows, key=lambda r: abs(r['elapsed_s']-t))
        error = abs(row['states'][key]['position_rad']-goal)
        endpoints.append({'joint': key, 'requested_t': t, 'sample_t': row['elapsed_s'],
                          'error_deg': math.degrees(error),
                          'accepted': abs(row['elapsed_s']-t) < .1 and error <= math.radians(2)})
    deltas = [math.degrees(r['states'][TARGET]['position_rad']-q0) for r in rows]
    summary = {'profile': gesture_name(),
            'planned_peak_speed_rad_s': planned_peak_speed(),
            'host_speed_thresholds_rad_s': dict(SPEEDS),
            'stream_completed': rows[-1]['elapsed_s'] >= ACCEPT_AT,
            'tracking_accepted': all(e['accepted'] for e in endpoints),
            'elbow_range_deg': [min(deltas), max(deltas)], 'endpoints': endpoints,
            'peak_elbow_torque_Nm': max(abs(r['states'][TARGET]['reported_torque_Nm']) for r in rows),
            'peak_elbow_speed_rad_s': max(abs(r['states'][TARGET]['velocity_rad_s']) for r in rows),
            'output_encoder_delta_range_deg': [min(r['output_delta_deg'] for r in rows if r['output_delta_deg'] is not None),
                                                max(r['output_delta_deg'] for r in rows if r['output_delta_deg'] is not None)],
            'largest_held_joint_drift_deg': max(math.degrees(abs(s['position_rad']-baseline[k]))
                  for r in rows for k, s in r['states'].items() if k not in ACTIVE_TARGETS),
            'physical_direction_verified': False, 'operator_observation': None}
    if is_duet():
        summary['elbows'] = {}
        for key in ACTIVE_TARGETS:
            angles = [math.degrees(r['states'][key]['position_rad']-baseline[key]) for r in rows]
            outputs = [r['output_delta_deg_by_joint'][key] for r in rows
                       if r['output_delta_deg_by_joint'][key] is not None]
            selected = [e for e in endpoints if e['joint'] == key]
            summary['elbows'][key] = {'range_deg': [min(angles), max(angles)],
                'output_range_deg': [min(outputs), max(outputs)], 'endpoints': selected,
                'peak_torque_Nm': max(abs(r['states'][key]['reported_torque_Nm']) for r in rows),
                'peak_speed_rad_s': max(abs(r['states'][key]['velocity_rad_s']) for r in rows),
                'tracking_accepted': all(e['accepted'] for e in selected)}
        summary['left_start_exception'] = {'captured_raw_rad': baseline[LEFT_TARGET],
            'command_floor_rad': native_lower_bound(LEFT_TARGET, baseline),
            'temporary_measured_start_only': True, 'zero_calibrated': False}
    return summary


def worker(baseline, limits, folder, heartbeat):
    result = {'stop_reason': None, 'enabled_confirmed': False, 'gesture_completed': False}
    wire = joystick = None
    log = None
    parent, stopped = os.getppid(), False
    history = deque(maxlen=1000)
    trajectory = []  # At most the fixed profile duration; separate from indefinite hold.
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        for key in ACTIVE_TARGETS:
            low, high = sorted((baseline[key], baseline[key]+AMPLITUDE))
            common.require(native_lower_bound(key, baseline) <= low <= high <= ELBOW_NATIVE_LIMITS[1],
                           'Elbow start outside native motion window')
        wire = GestureWire()
        wire.limits, wire.origins, wire.allow_commands = limits, baseline, True
        joystick = common.StopInput()
        start = last = next_report = time.monotonic()
        next_output, output_origins = 0., {}
        log = (folder/'trajectory.jsonl').open('w', buffering=1)
        phase = 'preload'
        while True:
            now = time.monotonic()
            heartbeat.send_bytes(struct.pack('d', now))
            common.require(not stopped and os.getppid() == parent and not (folder/'STOP').exists(),
                           'Operator/process stop')
            joystick.poll()
            common.require(now-last < .12, 'Control scheduling gap')
            last = now
            elapsed = now-start
            desired = goals(elapsed, baseline)
            wire.refresh()
            if now >= next_output:
                for key in ACTIVE_TARGETS:
                    bus, motor = key.split(':')
                    wire.query(bus, int(motor), 81)
                next_output = now+.1
            wire.receive(.003)
            output_values, output_deltas = {}, {}
            for key in ACTIVE_TARGETS:
                bus, motor = key.split(':')
                value, stamp = wire.params.get((bus, int(motor), 81), (math.nan, -1.))
                output_values[key] = (value, stamp)
                if phase == 'preload' and key not in output_origins and math.isfinite(value):
                    output_origins[key] = value
                output_deltas[key] = None if key not in output_origins else value-output_origins[key]
            if phase == 'preload':
                if len(wire.states) < 14:
                    common.require(elapsed < .12, 'Initial feedback missing')
                    time.sleep(.01)
                    continue
                check(wire, baseline, baseline, {0})
                wire.command(baseline, 0.)
                if elapsed > .2:
                    common.require(all(k in output_origins and math.isfinite(value)
                                       and 0 <= time.monotonic()-stamp < .3
                                       for k, (value, stamp) in output_values.items()),
                                   'Initial output encoder missing/stale')
                    for bus, m in hold.JOINTS:
                        wire.special(bus, m, 0xfc)
                        key = f'{bus}:{m}'
                        wire.send(bus, m, common.mit(baseline[key], 0., GAINS[key][1], limits[key]), kind='mit')
                    phase, enabled_at = 'enable', now
            elif phase == 'enable':
                check(wire, baseline, baseline, {0, 1})
                common.require(now-enabled_at < .25, 'Enable acknowledgement timeout')
                wire.command(baseline, 0.)
                if all(s['status_nibble'] == 1 and s['time'] >= enabled_at for s in wire.states.values()):
                    phase = 'run'
                    result['enabled_confirmed'] = True
                    print('GESTURE_ENABLED: 14 motors holding; elbow reach begins after gain ramp', flush=True)
            else:
                check(wire, baseline, desired, {1})
                for key, (value, stamp) in output_values.items():
                    common.require(math.isfinite(value) and 0 <= time.monotonic()-stamp < .3,
                                   'Elbow output encoder stale/missing')
                    output_delta = output_deltas[key]
                    feedback_delta = wire.states[key]['position_rad']-baseline[key]
                    common.require(output_delta is not None and
                                   abs(output_delta-feedback_delta) <= math.radians(2),
                                   'Elbow output encoder mismatch')
                    common.require(min(0., AMPLITUDE)-math.radians(3) <= output_delta <=
                                   max(0., AMPLITUDE)+math.radians(3),
                                   'Elbow output encoder excursion')
                wire.command(desired, min(max((elapsed-.4)/4., 0.), 1.))
            output_delta = output_deltas[TARGET]
            row = {'online': True, 'boot_id': boot, 'host_timestamp_ns': time.time_ns(),
                   'elapsed_s': elapsed, 'phase': phase,
                   'gesture': gesture_name(),
                   'fixed_targets_rad': baseline, 'commands_rad': desired,
                   'output_delta_deg': None if output_delta is None else math.degrees(output_delta),
                   'output_delta_deg_by_joint': {k: None if d is None else math.degrees(d)
                                                 for k, d in output_deltas.items()},
                   'states': dict(wire.states), 'gesture_completed': result['gesture_completed']}
            history.append(row)
            if not result['gesture_completed']:
                trajectory.append(row)
                log.write(json.dumps(row, allow_nan=False)+'\n')
                if elapsed >= ACCEPT_AT:
                    summary = analyze(trajectory, baseline)
                    result.update(gesture_completed=True, tracking=summary)
                    # Store once; subsequent iterations hold the profile's final pose.
                    (folder/'tracking.json').write_text(json.dumps(summary, indent=2)+'\n')
                    print('GESTURE_FINISHED: '+json.dumps(summary), flush=True)
                    trajectory.clear()
                    phase = 'hold_after_gesture'
            if now >= next_report:
                hold.write_live(row)
                next_report = now+.2
            remaining = .02-(time.monotonic()-now)
            if remaining > 0:
                time.sleep(remaining)
    except BaseException as e:
        result['stop_reason'] = str(e)
        if wire:
            result['abort_feedback'] = dict(wire.states)
    finally:
        if wire:
            try:
                result['disabled_states'] = hold.disable_all(wire)
            except BaseException as e:
                result['disable_error'] = str(e)
            wire.close()
        if joystick:
            joystick.close()
        if log:
            log.close()
        (folder/'tail_samples.json').write_text(json.dumps(list(history))+'\n')
        (folder/'worker_result.json').write_text(json.dumps(result, indent=2)+'\n')
        heartbeat.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--profile', choices=('reach', 'retract', 'wave20', 'duet', 'duet_fast'), default='reach')
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    configure_profile(a.profile)
    if a.execute:
        common.require(a.output is not None, 'Execution requires a new output directory')
        return hold.execute(a.output, wire_factory=GestureWire, worker_function=worker,
                            profile=gesture_name()+'_then_hold',
                            pose_windows={TARGET: math.radians(20)} if PROFILE == 'retract' else {})
    print(json.dumps({'read_only': True, 'semantic_action': gesture_name(),
                     'relative_elbow_goal_deg': math.degrees(AMPLITUDE),
                     'native_elbow_limits_rad': ELBOW_NATIVE_LIMITS,
                     'candidate_model_elbow_delta_deg': -math.degrees(AMPLITUDE),
                     'candidate_model_delta_by_joint_deg': {
                         k: math.degrees(AMPLITUDE)*(1 if k == LEFT_TARGET else -1)
                         for k in ACTIVE_TARGETS},
                     'timing_s': {'gain_ramp_end': RAMP_END, 'first_move_end': OUT_END,
                                  'pause_end': PAUSE_END if PROFILE != 'retract' else None,
                                  'return_end': RETURN_END if PROFILE != 'retract' else None,
                                  'accept_at': ACCEPT_AT},
                     'active_joints': list(ACTIVE_TARGETS),
                     'other_13_joint_goals': ('fixed measured start positions'
                                             if not is_duet() else None),
                     'other_joint_goals': 'fixed measured start positions',
                     'duet_stages_s': ([list(stage)+[side] for stage, side in
                                       zip(DUET_STAGE_TIMES, ('left', 'right', 'both'))]
                                      if is_duet() else None),
                     'left_start_exception': ('only captured negative start within 1 degree; '
                         'no lower commands; feedback tolerance one native LSB; not zero calibration'
                         if is_duet() else None),
                     'after_action': 'continue enabled hold; no automatic repeat',
                     'gains': GAINS, 'host_torque_thresholds_Nm': TORQUES,
                     'planned_peak_speed_rad_s': planned_peak_speed(),
                     'host_speed_thresholds_rad_s': SPEEDS,
                     'physical_mapping_calibrated': False}, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
