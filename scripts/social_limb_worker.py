#!/usr/bin/env python3
"""Session-bound arm or O6 worker; no device access without --execute.

This is a fixed elbow/four-finger controller, not arbitrary Cartesian motion.
The coordinator owns arm/hand/query locks and supplies a continuously renewed
lease. Loss of either F710 or coordinator heartbeat stops the worker.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import time

import arm_semantic_trial as arm
import hand_flex_trial as hand
import social_session as ipc
from social_program_timeline import CAPTURE_POSE_WINDOWS, ProgramContext, baseline_region_valid, capture_evidence
from motion_feedback_mirror import capture_hand_fields
from social_motion_profile import (sample, PROFILES as ACTIONS, active_joints,
                                   ARM_GAIN_RAMP_S, ARM_GAIN_SETTLE_S, PREPARE_S)

common, hold = arm.common, arm.hold
STOPPED = False
SOCIAL_HAND_LIMITS = hand.HandMotionLimits(max_step=3, max_lead=6)
HAND_TRACKING_ERROR_RAW = 8.


def stop(*_):
    global STOPPED
    STOPPED = True


def alive(folder, request_id, *, context=None):
    ipc.require(not STOPPED and not (folder/'STOP').exists(), 'Operator/process stop')
    ipc.require(os.getppid() != 1, 'Coordinator process lost')
    return ipc.check_lease(folder, request_id) if context is None else context.lease(folder, request_id)


def state(folder, part, **fields):
    ipc.write(folder/f'{part}_state.json', ipc.stamped(**fields))


def configure_arm(direction, context=None):
    arm.configure_profile('duet_fast')
    arm.AMPLITUDE = math.radians(max(context.amplitudes_deg.values(), default=0.) if context else
        max(pulse[4] for pulses in ACTIONS[direction]['arm_pulses'].values() for pulse in pulses))
    arm.ACTIVE_TARGETS = context.active_joints if context else active_joints(direction)
    # Both single elbows qualified25deg/3s at<2.5Nm. The next attended
    # dual-elbow25deg/2s trial keeps gains and torque/position guards.
    for key in arm.ACTIVE_TARGETS:
        arm.GAINS[key] = (45., 3.)
        arm.TORQUES[key] = 3.
    for key in arm.SPEEDS:
        arm.SPEEDS[key] = .50 if key in arm.ACTIVE_TARGETS else .20


def arms(folder, request_id, direction=None, *, context=None):
    configure_arm(direction, context)
    if context:
        context.request_id = request_id
    get_lease = (lambda: alive(folder, request_id)) if context is None else (
        lambda: alive(folder, request_id, context=context))
    def publish(**fields):
        state(folder, 'arms', **({**fields, **context.metadata()} if context else fields))
    result = {'completed': False, 'disabled_confirmed': False, 'error': None, 'no_write': True}
    if context:
        result.update(context.metadata())
    result['elbows'] = {k: {'planned_delta_deg': context.amplitudes_deg[k] if context else math.degrees(arm.AMPLITUDE),
                           'actual_max_delta_deg': 0., 'peak_speed_rad_s': 0., 'peak_torque_Nm': 0.}
                        for k in arm.ACTIVE_TARGETS}
    wire, originals = None, {}
    try:
        if context:
            ipc.require(context.program['needs_arms'], 'Program has no arm or hand work')
        publish(phase='preparing')
        wire = arm.GestureWire()

        def preflight_check():
            lease = get_lease()
            ipc.require(lease.get('stationary') is True and lease.get('phase') == 'preparing',
                        'Coordinated preflight requires stationary chassis')
            publish(phase='preparing')

        # Capture the observed pose without zero correction. J4's old near-zero
        # commissioning window is advisory; native start/target limits still gate
        # execution. Shoulder/wrist capture regions remain unchanged.
        baseline = common.preflight(wire, pose_windows=dict(CAPTURE_POSE_WINDOWS),
                                    coordinated_check=preflight_check)
        ipc.require(baseline_region_valid(baseline), 'Outside verified captured pose region')
        result['capture_evidence'] = capture_evidence(baseline)
        if context:
            context.check_arm_reference(baseline)
        for key in arm.ACTIVE_TARGETS:
            ipc.require(arm.native_lower_bound(key, baseline) <= baseline[key]
                        and baseline[key]+arm.AMPLITUDE <= arm.ELBOW_NATIVE_LIMITS[1],
                        'Elbow native envelope')
        for bus, m in hold.JOINTS:
            preflight_check()
            count = wire.parameter(bus, m, 9)
            ipc.require(count in (0, common.MOTOR_TIMEOUT_COUNTS), 'Unexpected arm watchdog')
            originals[f'{bus}:{m}'] = count
        wire.origins, wire.allow_commands = baseline, True
        ipc.write(folder/'arms_before.json', dict(baseline_rad=baseline, limits=wire.limits,
                  original_watchdogs=originals, gains=arm.GAINS, torques=arm.TORQUES,
                  capture_evidence=result['capture_evidence'],
                  **({'boot_id': ipc.BOOT,
                      **context.metadata()} if context else {})))
        for bus, m in hold.JOINTS:
            preflight_check()
            result['no_write'] = False
            wire.timeout(bus, m, common.MOTOR_TIMEOUT_COUNTS)
        start = last = time.monotonic()
        phase, enabled_at, ramp_started, next_output = 'preload', None, None, 0.
        output_origins = {}
        with (folder/'arms_samples.jsonl').open('w', buffering=1) as log:
            while True:
                now = time.monotonic()
                lease = get_lease()
                if lease.get('phase') == 'finishing' and result['completed']:
                    break
                ipc.require(now-last < .12, 'Arm scheduling gap')
                last = now
                wire.refresh()
                if now >= next_output:
                    for key in arm.ACTIVE_TARGETS:
                        bus, m = key.split(':')
                        wire.query(bus, int(m), 81)
                    # At the .409rad/s trajectory peak, a 100ms-old output
                    # angle can differ by >2deg from current MIT feedback.
                    # Query at25Hz; preserve the existing2deg disagreement guard.
                    next_output = now+.04
                wire.receive(.003)
                elapsed = now-start
                desired = dict(baseline)
                profile_t = context.elapsed if context else (
                    max(0., now-lease['run_start']) if lease.get('phase') == 'running' else 0.)
                point = context.point() if context else sample(direction, profile_t)
                for key, delta in point['arm_delta_rad'].items():
                    desired[key] += delta
                if context:
                    context.check_arm_targets(desired, baseline)
                outputs = {}
                for key in arm.ACTIVE_TARGETS:
                    bus, m = key.split(':')
                    value, stamp = wire.params.get((bus, int(m), 81), (math.nan, -1.))
                    if phase == 'preload' and math.isfinite(value):
                        output_origins.setdefault(key, value)
                    if key in output_origins:
                        outputs[key] = value-output_origins[key]
                if phase == 'preload':
                    if len(wire.states) < 14:
                        ipc.require(elapsed < .12, 'Initial arm feedback missing')
                        time.sleep(.01)
                        continue
                    arm.check(wire, baseline, baseline, {0})
                    wire.command(baseline, 0.)
                    if elapsed > .2:
                        ipc.require(len(outputs) == len(arm.ACTIVE_TARGETS), 'Output encoders missing')
                        ipc.require(all(0 <= time.monotonic()-wire.params[(k.split(':')[0], int(k[-1]), 81)][1] < .3
                                        for k in arm.ACTIVE_TARGETS), 'Initial output encoders stale')
                        for bus, m in hold.JOINTS:
                            wire.special(bus, m, 0xfc)
                            key = f'{bus}:{m}'
                            wire.send(bus, m, common.mit(baseline[key], 0., arm.GAINS[key][1],
                                                       wire.limits[key]), kind='mit')
                        phase, enabled_at = 'enable', now
                elif phase == 'enable':
                    arm.check(wire, baseline, baseline, {0, 1})
                    ipc.require(now-enabled_at < .25, 'Enable acknowledgement timeout')
                    wire.command(baseline, 0.)
                    if all(s['status_nibble'] == 1 and s['time'] >= enabled_at for s in wire.states.values()):
                        phase, ramp_started = 'ramp', now
                else:
                    arm.check(wire, baseline, desired, {1})
                    if context:
                        context.check_inactive_arms(wire.states, baseline)
                    for key in arm.ACTIVE_TARGETS:
                        bus, m = key.split(':')
                        value, stamp = wire.params.get((bus, int(m), 81), (math.nan, -1.))
                        ipc.require(math.isfinite(value) and 0 <= time.monotonic()-stamp < .3,
                                    'Output encoder stale')
                        ipc.require(abs(outputs[key]-(wire.states[key]['position_rad']-baseline[key]))
                                    < math.radians(2), 'Output encoder disagreement')
                    gain_fraction = min(max((now-ramp_started)/ARM_GAIN_RAMP_S, 0.), 1.)
                    wire.command(desired, gain_fraction)
                    if (elapsed >= PREPARE_S and now-ramp_started >= ARM_GAIN_RAMP_S+ARM_GAIN_SETTLE_S
                            and lease.get('phase') != 'running'):
                        phase = 'ready'
                    if lease.get('phase') == 'running' or context and lease.get('phase') == 'settling':
                        phase = 'running'
                if context and lease.get('phase') in ('running', 'settling'):
                    errors = {k: math.degrees(abs(s['position_rad']-baseline[k])) for k,s in wire.states.items()}
                    returned = max(errors.values()) <= 2. and all(abs(s['velocity_rad_s']) <= .05
                                                                 for s in wire.states.values())
                    if context.update_settled(point['done'], returned, time.monotonic()):
                        phase = 'motion_complete' if context.complete else 'segment_complete'
                        result['return_error_deg'] = errors
                    result['completed'] = context.complete
                elif lease.get('phase') == 'running' and point['done']:
                    result['return_error_deg'] = {k: math.degrees(abs(s['position_rad']-baseline[k]))
                                                  for k, s in wire.states.items()}
                    ipc.require(max(result['return_error_deg'].values()) <= 2., 'Arm return not reached')
                    result['completed'] = True
                    phase = 'motion_complete'
                row = dict(phase=phase, profile_t=profile_t, baseline_rad=baseline,
                           targets_rad=desired, states=wire.states, output_delta_rad=outputs)
                for key, item in result['elbows'].items():
                    s = wire.states[key]
                    item['actual_max_delta_deg'] = max(item['actual_max_delta_deg'],
                                                       math.degrees(s['position_rad']-baseline[key]))
                    item['peak_speed_rad_s'] = max(item['peak_speed_rad_s'], abs(s['velocity_rad_s']))
                    item['peak_torque_Nm'] = max(item['peak_torque_Nm'], abs(s['reported_torque_Nm']))
                if context:
                    row.update(context.metadata())
                publish(**row)
                log.write(json.dumps(ipc.stamped(**row), allow_nan=False)+'\n')
                time.sleep(max(0., .02-(time.monotonic()-now)))
    except BaseException as exc:
        result['error'] = str(exc)
        if context:
            result['completed'] = False
        if wire:
            result['abort_feedback'] = dict(wire.states)
        publish(phase='stopping', error=str(exc))
    finally:
        if wire:
            if originals and wire.allow_commands:
                try:
                    result['disabled_states'] = hold.disable_all(wire)
                    result['no_write'] = False
                    result['disabled_confirmed'] = True
                    for key, count in originals.items():
                        bus, m = key.split(':')
                        wire.timeout(bus, int(m), count)
                    result['restored_watchdogs'] = originals
                except BaseException as exc:
                    result['cleanup_error'] = str(exc)
            wire.close()
        result['tracking_accepted_2deg'] = (result['completed'] and all(
            abs(s['planned_delta_deg']-s['actual_max_delta_deg']) <= 2.
            for s in result['elbows'].values()))
        if context:
            result.update(context.metadata())
        ipc.write(folder/'arms_result.json', result)
        publish(phase='finished' if result['completed'] and result['disabled_confirmed']
              and 'cleanup_error' not in result else 'aborted', result=result)


def hands(folder, request_id, direction=None, *, context=None):
    if context:
        context.request_id = request_id
    get_lease = (lambda: alive(folder, request_id)) if context is None else (
        lambda: alive(folder, request_id, context=context))
    def publish(**fields):
        state(folder, 'hands', **({**fields, **context.metadata()} if context else fields))
    result = {'completed': False, 'error': None, 'no_write': True}
    wire = None
    try:
        if context:
            ipc.require(context.program['needs_hands'], 'Program has no hand work')
        publish(phase='preparing')
        wire = hand.HandWire(motion_limits=SOCIAL_HAND_LIMITS)
        start = time.monotonic()
        while True:
            get_lease()
            wire.poll()
            if all((b, c) in wire.samples for b in hand.HANDS for c in hand.CODES):
                break
            ipc.require(time.monotonic()-start < 1., 'Hand initial reply timeout')
            publish(phase='preparing')
            time.sleep(hand.PERIOD)
        for bus in hand.HANDS:
            actual = wire.health(bus)
            excursion = context.hand_excursions[bus] if context else hand.MAX_DELTA
            ipc.require(all(v >= excursion for v in actual[2:]), 'Hand range insufficient')
            wire.origins[bus], wire.previous[bus] = list(actual), list(actual)
        if context:
            context.check_hand_reference(wire.origins)
        ipc.write(folder/'hands_before.json', dict(origins_raw=wire.origins))
        last = time.monotonic()
        with (folder/'hands_samples.jsonl').open('w', buffering=1) as log:
            while True:
                now = time.monotonic()
                lease = get_lease()
                if lease.get('phase') == 'finishing' and result['completed']:
                    break
                ipc.require(now-last < .2, 'Hand scheduling gap')
                last = now
                wire.poll()
                running = lease.get('phase') == 'running' or bool(context and lease.get('phase') == 'settling')
                profile_t = context.elapsed if context else (max(0., time.monotonic()-lease['run_start']) if running else 0.)
                point = context.point() if context else sample(direction, profile_t)
                actuals = {b: wire.health(b) for b in hand.HANDS}
                measured_fields = capture_hand_fields(wire.samples) if context else None
                if running:
                    arms_state = ipc.read(folder/'arms_state.json')
                    if context:
                        ipc.require(ipc.fresh(arms_state, .15) and all(arms_state.get(k) == v for k,v in
                            context.metadata().items() if k != 'segment_done') and
                            (arms_state.get('phase') in ('running','motion_complete','segment_complete')
                             or profile_t == 0 and arms_state.get('phase') == 'ready'),
                            'Program arm feedback identity/phase unavailable')
                    else:
                        ipc.require(ipc.fresh(arms_state, .15) and (arms_state.get('phase') in ('running', 'motion_complete')
                                or (time.monotonic() < lease['run_start']
                                    and arms_state.get('phase') == 'ready')),
                                'Arm motion feedback unavailable')
                    states = arms_state.get('states', {})
                    ipc.require(len(states) == 14 and all(s.get('status_nibble') == 1 for s in states.values()),
                                'All fourteen arms must remain enabled during finger motion')
                delay = max(wire.last_write.values(), default=-math.inf)+hand.PERIOD-time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                # Polling and rate limiting can wait. Recheck cancellation after
                # that wait and again before each hand's hardware command.
                get_lease()
                for bus, origin in wire.origins.items():
                    actual = actuals[bus]
                    ipc.require(all(abs(a-b) <= 2 for a, b in zip(actual[:2], origin[:2])), 'Thumb drift')
                    desired = [round(v+d) for v, d in zip(origin, point['hand_delta_raw'][bus])]
                    if context:
                        context.check_hand_targets(bus, desired, origin)
                    ipc.require(max(abs(a-d) for a, d in zip(actual, desired)) <= HAND_TRACKING_ERROR_RAW,
                                'Finger tracking error')
                    if running:
                        target = hand.limited_target(desired, wire.previous[bus], actual, wire.motion_limits)
                        target[:2] = origin[:2]
                        get_lease()
                        # Set before attempting I/O: a partial/failed send is not
                        # evidence that no physical command reached the device.
                        result['no_write'] = False
                        wire.send(bus, bytes([1]+target))
                if context and running:
                    returned = all(max(abs(a-o) for a,o in zip(actuals[b], origin)) <= 2
                                   for b,origin in wire.origins.items())
                    context.update_settled(point['done'], returned, time.monotonic())
                    result['completed'] = context.complete
                elif running and point['done']:
                    ipc.require(all(max(abs(a-o) for a, o in zip(actuals[b], origin)) <= 2
                                    for b, origin in wire.origins.items()), 'Hand return not reached')
                    result['completed'] = True
                row = dict(phase='running' if running else 'ready', profile_t=profile_t,
                           actual_raw=actuals, target_raw=wire.previous)
                if context:
                    row['measured_fields'] = measured_fields
                if result['completed']:
                    row['phase'] = 'motion_complete'
                elif context and context.segment_done:
                    row['phase'] = 'segment_complete'
                if context:
                    row.update(context.metadata())
                publish(**row)
                log.write(json.dumps(ipc.stamped(**row))+'\n')
                time.sleep(max(0., hand.PERIOD+.001-(time.monotonic()-now)))
    except BaseException as exc:
        result['error'] = str(exc)
        if context:
            result['completed'] = False
        publish(phase='stopping', error=str(exc))
    finally:
        if wire:
            if wire.origins and not result['no_write']:
                result['freeze'] = wire.freeze()
            wire.close()
        if context:
            result.update(context.metadata())
        ipc.write(folder/'hands_result.json', result)
        publish(phase='finished' if result['completed'] and
              result.get('freeze', {}).get('confirmed') else 'aborted', result=result)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--part', choices=('arms', 'hands'), required=True)
    p.add_argument('--folder', type=Path, required=True)
    p.add_argument('--request-id', required=True)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--direction', choices=tuple(ACTIONS))
    source.add_argument('--program', type=Path)
    p.add_argument('--plan-hash')
    p.add_argument('--gui-session')
    p.add_argument('--ticket-id')
    a = p.parse_args()
    context = None
    if a.program:
        if not all((a.plan_hash, a.gui_session, a.ticket_id)):
            p.error('--program requires --plan-hash, --gui-session and --ticket-id')
        ipc.require(a.program.stat().st_size <= 1024*1024, 'Compiled program too large')
        context = ProgramContext(json.loads(a.program.read_text()), a.gui_session, a.ticket_id, a.plan_hash)
    elif any((a.plan_hash, a.gui_session, a.ticket_id)):
        p.error('Program identities require --program')
    if not a.execute:
        print('Offline: no worker started. Execution requires a live F710/coordinator lease.')
        return
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    if context:
        alive(a.folder, a.request_id, context=context)
        (arms if a.part == 'arms' else hands)(a.folder, a.request_id, context=context)
    else:
        alive(a.folder, a.request_id)
        (arms if a.part == 'arms' else hands)(a.folder, a.request_id, a.direction)


if __name__ == '__main__':
    main()
