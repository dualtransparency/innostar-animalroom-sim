#!/usr/bin/env python3
"""Boot-ready D-pad coordinator. Idle startup never enables arms or moves.

F710 is the sole base publisher. This process provides leased velocity samples
and supervises separate fixed-envelope limb workers; it never publishes Twist.
"""
import argparse
from contextlib import ExitStack
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import social_session as ipc
from social_base_monitor import BaseMotionMonitor, BaseMonitorError
from social_motion_profile import PROFILES, duration, sample, summary
from social_resident_client import ResidentArmClient
from social_distance_control import DistanceController, DistanceControlError
from wheel_odometry import load_config as load_odometry_config
from steering_preparation import PreparationRollPending, PreparationRecovery

ROOT = Path(__file__).resolve().parents[1]
STOPPED = False
FAULT_OWNERS = []  # Retain session locks until an explicitly recovered process exits.
RESIDENT = None  # Enabled only by the deployed --resident-arms service.
WHEEL_ODOMETRY = Path('/run/svtrobo-telemetry/wheel_odometry.json')


def read_distance_odometry():
    """Only measured wheel feedback may close the distance loop."""
    record = ipc.read(WHEEL_ODOMETRY)
    ipc.require(isinstance(record, dict), 'Wheel odometry is not an object')
    return record


def make_distance_controller(direction):
    config = load_odometry_config()
    return DistanceController(direction, boot_id=ipc.BOOT,
                              config={'wheel_perimeter_m': config['wheel_perimeter_m']})


def check_distance_source(odometry):
    # A changed file must not silently run against an old telemetry service.
    ipc.require(odometry.get('config') == load_odometry_config(),
                'Wheel odometry configuration differs from current robot configuration')


def stop(*_):
    global STOPPED
    STOPPED = True


def lock(stack, path):
    handle = stack.enter_context(open(path, 'a'))
    fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    return handle


def output(request_id, phase, *, session=ipc, **fields):
    if session is ipc and RESIDENT is not None:
        RESIDENT.tick()
        fields['arm_resident'] = RESIDENT.public()
    session.write(session.OUTPUT, session.stamped(request_id=request_id, phase=phase,
                  base_velocity=fields.pop('base_velocity', [0., 0., 0.]), **fields))


def result_phase(result):
    if result.get('stop_confirmed') is not True:
        return 'preparing'
    return 'finished' if result.get('completed') else 'aborted'


def startup_status(initial):
    """A same-boot unfinished request requires recovery, never an idle ACK."""
    pending = (initial.get('boot_id') == ipc.BOOT and (
               (initial.get('request_id') and (initial.get('active') is True
                or initial.get('awaiting_terminal', bool(initial.get('cancel_reason')))))
               or (initial.get('arm_resident') or {}).get('owner_id')))
    if pending:
        return 'preparing', {'fault_latched': True, 'stop_confirmed': False,
                             'reason': 'coordinator_restarted_with_unverified_session',
                             'recovery_required': True}
    return 'aborted', {'reason': 'coordinator_started_idle', 'stop_confirmed': True}


def recover_arm(folder):
    """Guardian path after a dead/killed writer; never runs concurrently with it."""
    before = ipc.read(folder/'arms_before.json')
    import arm_pose_hold as hold
    wire = hold.HoldWire()
    result = {}
    try:
        wire.limits, wire.allow_commands = before['limits'], True
        result['disabled_states'] = hold.disable_all(wire)
        result['disabled_confirmed'] = True
        for key, count in before['original_watchdogs'].items():
            bus, motor = key.split(':')
            wire.timeout(bus, int(motor), count)
        result['restored_watchdogs'] = before['original_watchdogs']
    finally:
        wire.close()
    ipc.write(folder/'guardian_arm_cleanup.json', result)
    return result


def cleanup_confirmed(folder, workers):
    """No terminal acknowledgement without evidence that every owner stopped."""
    result = {'workers_dead': all(p.poll() is not None for p in workers.values())}
    if not result['workers_dead']:
        return dict(result, stop_confirmed=False, reason='Limb worker still alive')
    before_path = folder/'arms_before.json'
    if before_path.exists():
        before = ipc.read(before_path)
        expected = before['original_watchdogs']
        result['arms_confirmed'] = False
        for filename in ('arms_result.json', 'guardian_arm_cleanup.json'):
            path = folder/filename
            if not path.exists():
                continue
            arm_result = ipc.read(path)
            states = arm_result.get('disabled_states', {})
            expected_keys = {f'{bus}:{m}' for bus in ('can0', 'can1') for m in range(1, 8)}
            disabled = (set(states) == expected_keys and
                        all(s.get('status_nibble') == 0 for s in states.values()))
            if (arm_result.get('disabled_confirmed') is True and disabled
                    and arm_result.get('restored_watchdogs') == expected
                    and not arm_result.get('cleanup_error')):
                result['arms_confirmed'] = True
                break
    else:
        # The worker commits arms_before before its first watchdog/enable write.
        result['arms_confirmed'] = True
        result['arms_no_write'] = True
    hand_path = folder/'hands_result.json'
    hands = ipc.read(hand_path) if hand_path.exists() else {}
    result['hands_confirmed'] = (hands.get('freeze', {}).get('confirmed') is True
                                 or hands.get('no_write') is True
                                 or not (folder/'hands_before.json').exists())
    result['stop_confirmed'] = result['arms_confirmed'] and result['hands_confirmed']
    return result


def resident_cleanup(folder, workers, resident, result, request_id):
    """An action can stop safely while the single arm owner remains enabled."""
    hand_path = folder/'hands_result.json'
    hands = ipc.read(hand_path) if hand_path.exists() else {}
    cleanup = dict(hand_worker_dead=all(p.poll() is not None for p in workers.values()),
                   hands_confirmed=(hands.get('freeze', {}).get('confirmed') is True
                                    or hands.get('no_write') is True
                                    or not (folder/'hands_before.json').exists()))
    holding = False
    if result['completed'] and cleanup['hand_worker_dead'] and cleanup['hands_confirmed']:
        try:
            holding = resident.holding()
        except RuntimeError as exc:
            result['error'] = result.get('error') or str(exc)
    if holding:
        cleanup.update(arms_holding_confirmed=True, arms_disabled_confirmed=False,
                       stop_confirmed=True)
    else:
        result['completed'] = False
        stopped = resident.stop(lambda: output(request_id, 'preparing', stage='resident_stopping',
                                              stop_confirmed=False))
        result['resident_stop'] = stopped
        cleanup.update(arms_holding_confirmed=False,
                       arms_disabled_confirmed=stopped.get('disabled_confirmed') is True,
                       stop_confirmed=(cleanup['hand_worker_dead'] and cleanup['hands_confirmed']
                                       and stopped.get('disabled_confirmed') is True
                                       and not stopped.get('cleanup_error')))
    return cleanup


def stop_resident(request_id, resident, reason):
    """End an idle holding session with actual disable and stationary evidence."""
    result = dict(completed=False, error=reason, stop_confirmed=False)
    def heartbeat():
        try:
            output(request_id, 'preparing', stage='resident_stopping', stop_confirmed=False, reason=reason)
        except (OSError, ValueError, RuntimeError) as exc:
            result['output_error'] = str(exc)
    heartbeat()
    try:
        result['resident_stop'] = resident.stop(heartbeat)
        result['base_stop'] = verify_base_stopped(request_id, result)
        result['stop_confirmed'] = (result['resident_stop'].get('disabled_confirmed') is True
                                    and not result['resident_stop'].get('cleanup_error')
                                    and result['base_stop'].get('confirmed') is True
                                    and not result.get('output_error'))
    except BaseException as exc:
        result['error'] = str(exc)
    result['fault_latched'] = not result['stop_confirmed']
    if result['fault_latched']:
        result['recovery_required'] = True
    if resident.folder is not None:
        try:
            ipc.write(resident.folder/'coordinator_stop.json', ipc.stamped(**result))
        except (OSError, ValueError) as exc:
            result.update(log_error=str(exc), stop_confirmed=False,
                          fault_latched=True, recovery_required=True)
    return result


def verify_base_stopped(request_id, result, timeout_s=2., *, session=ipc):
    """A fresh independent receive window can verify stop after a latched fault."""
    with BaseMotionMonitor() as stopped_monitor:
        deadline = time.monotonic()+timeout_s
        while time.monotonic() < deadline:
            fields = dict(stage='verifying_stopped', error=result.get('error'))
            if session is not ipc:
                fields['session'] = session
            output(request_id, 'running' if result.get('completed') else 'preparing', **fields)
            stopped_monitor.poll()
            try:
                state = stopped_monitor.health(stationary=True)
                return dict(confirmed=True, feedback=state)
            except BaseMonitorError as exc:
                if stopped_monitor.error:
                    return dict(confirmed=False, error=str(exc), feedback=stopped_monitor.snapshot())
            time.sleep(.02)
        return dict(confirmed=False, error='Stationary wheel feedback not confirmed',
                    feedback=stopped_monitor.snapshot())


def steering_ready(record, heading, now=None):
    """Require actual driver alignment plus both receive and hardware freshness."""
    now = time.monotonic() if now is None else now
    s = record.get('steering_feedback')
    if not isinstance(s, dict):
        return False
    if s.get('mode', 1) != 1:
        return False  # A four-wheel vector is not a common-heading alignment.
    fields = ('heading', 'max_error', 'feedback_age', 'received_monotonic_s', 'source_monotonic_s')
    if not all(isinstance(s.get(k), (int, float)) and not isinstance(s[k], bool)
               and math.isfinite(s[k]) for k in fields):
        return False
    age = now-s['received_monotonic_s']
    source_age = now-s['source_monotonic_s']
    difference = math.atan2(math.sin(s['heading']-heading), math.cos(s['heading']-heading))
    return (s.get('active') is True and s.get('ready') is True and abs(difference) < 1e-6
            and 0 <= age <= .15 and 0 <= source_age <= .15
            and s['source_monotonic_s'] <= s['received_monotonic_s']
            and 0 <= s['feedback_age'] and source_age+s['feedback_age'] <= .15
            and 0 <= s['max_error'] <= .08)


def validate_preparation_wheels(snapshot):
    """Bound contact-induced wheel roll while steering under zero drive command.

    This is not stationary acceptance. All four wheels must subsequently meet
    the ordinary .3 RPM / .5 s stationary check before limb preparation.
    """
    hubs = snapshot.get('hubs', {})
    ipc.require(set(hubs) == {'front', 'rear'}, 'Preparation wheel feedback missing')
    rpm = []
    for hub in hubs.values():
        values = hub.get('wheel_rpm_vendor_sign')
        ipc.require(isinstance(values, list) and len(values) == 2
                    and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                            and math.isfinite(v) for v in values), 'Preparation wheel RPM invalid')
        rpm.extend(abs(v) for v in values)
    travel = snapshot.get('observed_wheel_travel_m')
    ipc.require(isinstance(travel, (int, float)) and not isinstance(travel, bool)
                and math.isfinite(travel) and travel >= 0., 'Preparation wheel travel invalid')
    ipc.require(travel <= .015, 'Preparation wheel travel exceeds 0.015m')
    if max(rpm) > 1.:
        raise PreparationRollPending(max(rpm), travel)
    return max(rpm), travel


def prepare_steering(request_id, direction, monitor, *, session=ipc):
    """Zero drive command during bounded steering, then strict stationary handoff."""
    vx, vy, _ = PROFILES[direction]['base_target_m']
    heading = math.atan2(vy, vx)
    started = time.monotonic()
    recovery = PreparationRecovery(started, timeout_s=11., aligned_hold_s=0.)
    output_fields = {} if session is ipc else {'session': session}
    while True:
        ipc.require(not STOPPED, 'Coordinator stopped')
        if session is ipc and RESIDENT is not None:
            RESIDENT.require_healthy()
        record = session.check_request(request_id)
        monitor.poll()
        ipc.require(record.get('sent_twist') == [0., 0., 0.], 'Nonzero drive during preparation')
        rolling = False
        try:rpm, travel = validate_preparation_wheels(monitor.health(stationary=False))
        except PreparationRollPending as exc:
            rpm, travel, rolling = exc.rpm, exc.travel_m, True
        stationary = False
        try:monitor.health(stationary=True);stationary=True
        except BaseMonitorError as exc:
            ipc.require(not monitor.error and str(exc).startswith('NOT_STATIONARY'), str(exc))
        state = recovery.observe(time.monotonic(), rpm=rpm, travel_m=travel, rolling=rolling,
            ready=steering_ready(record, heading), stationary=stationary)
        stage = ('steering_alignment' if state['send_headings'] else
                 'steering_settling' if state['phase'] in ('settling','held') else 'steering_release')
        output(request_id, 'preparing', stage=stage,
               steering_prepare_heading=heading if state['send_headings'] else None,
               max_prepare_rpm=rpm, observed_prepare_travel_m=travel, steering_preparation=state, **output_fields)
        if state['done']:return heading
        ipc.require(not state['exhausted'], 'Steering actual alignment timeout'
                    if state['reason']=='steering_preparation_timeout' else 'Steering preparation retries exhausted')
        time.sleep(.02)


def execute_request(request, log_root, resident=None):
    request_id, direction = request['request_id'], request['direction']
    folder = log_root/(time.strftime('%Y%m%d_%H%M%S')+'_'+direction+'_'+request_id[:8])
    folder.mkdir(parents=True, exist_ok=False)
    ipc.write(folder/'request.json', request)
    ipc.write(folder/'plan.json', dict(summary(direction),
              base_control_mode='wheel_distance_feedback',
              ground_distance_verified=False))
    result = {'request_id': request_id, 'direction': direction, 'completed': False,
              'error': None, 'base_distance_calibrated': False}
    workers, handles, monitor = {}, [], None
    distance_control, distance_state = None, None
    phase, run_start, finishing_started = 'preparing', None, None
    started = time.monotonic()
    with ExitStack() as locks:
        try:
            # Fail before steering or enabling limbs if the independent source
            # is missing, stale or incompatible. Preparation does not move the
            # drive wheels; the actual origin is captured when workers are ready.
            preflight_odometry = read_distance_odometry()
            check_distance_source(preflight_odometry)
            preflight_control = make_distance_controller(direction)
            preflight_control.anchor(preflight_odometry, time.monotonic())
            ipc.write(folder/'distance_config.json', preflight_control.config)
            lock(locks, '/tmp/svtrobo-hand-flex.lock')
            if resident is not None:
                resident.reserve(request_id, lambda: output(request_id, 'preparing', stage='waiting_for_query_lock'))
            else:
                lock(locks, '/tmp/svtrobo-arm-microtrial.lock')
                query_lock = locks.enter_context(open('/tmp/svtrobo-upper-query.lock', 'a'))
                while True:
                    ipc.check_request(request_id)
                    output(request_id, 'preparing', stage='waiting_for_query_lock')
                    try:
                        fcntl.flock(query_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        break
                    except BlockingIOError:
                        ipc.require(time.monotonic()-started < 2., 'Upper query lock busy')
                        time.sleep(.02)
            monitor = BaseMotionMonitor().open()
            while True:
                ipc.require(not STOPPED, 'Coordinator stopped')
                record = ipc.check_request(request_id)
                ipc.require(all(abs(v) < 1e-6 for v in record.get('sent_twist', [1, 1, 1])),
                            'F710 not publishing stationary preflight')
                output(request_id, 'preparing', stage='checking_wheels')
                monitor.poll()
                try:
                    monitor.health(stationary=True)
                    monitor.reset_distance()
                    break
                except BaseMonitorError as exc:
                    ipc.require(not monitor.error and time.monotonic()-started < 2., str(exc))
                    time.sleep(.02)
            result['aligned_heading_rad'] = prepare_steering(request_id, direction, monitor)
            ready_odometry = read_distance_odometry()
            check_distance_source(ready_odometry)
            ready_control = make_distance_controller(direction)
            ready_control.anchor(ready_odometry, time.monotonic())
            ipc.require(ready_control.identity == preflight_control.identity
                        and ready_control.odom_config_hash == preflight_control.odom_config_hash
                        and ready_control.anchor_pose['gap_count'] == preflight_control.anchor_pose['gap_count'],
                        'Wheel odometry source changed during steering preparation')
            # No limb process is created before stationary wheel verification.
            ipc.write(folder/'lease.json', ipc.stamped(request_id=request_id, **{
                'continue': True, 'phase': phase, 'stationary': True, 'run_start': None}))
            workers_started = time.monotonic()
            if resident is not None:
                workers['arms'] = resident.begin(folder, request_id, direction)
                output(request_id, 'preparing', stage='resident_preparing')
            for part in (('hands',) if resident is not None else ('arms', 'hands')):
                handle = (folder/f'{part}.log').open('w')
                handles.append(handle)
                workers[part] = subprocess.Popen([sys.executable, str(ROOT/'scripts/social_limb_worker.py'),
                    '--execute', '--part', part, '--folder', str(folder), '--request-id', request_id,
                    '--direction', direction], stdout=handle, stderr=subprocess.STDOUT)
            with (folder/'base_samples.jsonl').open('w', buffering=1) as base_log:
                while True:
                    tick_started = now = time.monotonic()
                    ipc.require(not STOPPED, 'Coordinator stopped')
                    if resident is not None:
                        resident.require_healthy()
                    ipc.check_request(request_id)
                    monitor.poll()
                    wheels = monitor.health(stationary=(phase == 'preparing'))
                    records = {}
                    for part, proc in workers.items():
                        path = folder/f'{part}_state.json'
                        if not path.exists():
                            ipc.require(proc.poll() is None and now-workers_started < 3., f'{part} did not start')
                            continue
                        s = ipc.read(path)
                        records[part] = s
                        ipc.require(s.get('phase') not in ('aborted', 'stopping'),
                                    f'{part}: '+str(s.get('error', s.get('result', {}).get('error'))))
                        if s.get('phase') == 'finished':
                            ipc.require(phase == 'finishing', f'{part} finished before stop handshake')
                        else:
                            ipc.require(proc.poll() is None, f'{part} worker exited unexpectedly')
                            # After stationary handshake the worker performs
                            # bounded FD/readback cleanup, not trajectory writes.
                            max_age = .75 if phase == 'preparing' else 3. if phase == 'finishing' else .20
                            ipc.require(ipc.fresh(s, max_age),
                                        f'{part} feedback heartbeat lost')
                    # A worker may finish while its state file is being read.
                    # Evaluate the profile and deadlines after those reads, not
                    # against the earlier tick time (which may precede completion).
                    now = time.monotonic()
                    if phase == 'preparing':
                        ipc.require(now-workers_started < 13., 'Limb preparation timed out')
                        if len(records) == 2 and all(s['phase'] == 'ready' for s in records.values()):
                            anchor_odometry = read_distance_odometry()
                            check_distance_source(anchor_odometry)
                            distance_control = make_distance_controller(direction)
                            now = time.monotonic()
                            distance_state = distance_control.anchor(anchor_odometry, now)
                            ipc.require(distance_control.identity == preflight_control.identity
                                        and distance_control.odom_config_hash == preflight_control.odom_config_hash
                                        and distance_control.anchor_pose['gap_count'] == preflight_control.anchor_pose['gap_count'],
                                        'Wheel odometry source changed during limb preparation')
                            ipc.write(folder/'distance_anchor.json', anchor_odometry)
                            phase, run_start = 'running', now+.30
                            if resident is not None:
                                resident.set_mode('run', run_start)
                            print(f'RUNNING {direction} {request_id}: {folder}', flush=True)
                    t = max(0., now-run_start) if run_start is not None else 0.
                    point = sample(direction, t)
                    if phase in ('running', 'finishing'):
                        odometry = read_distance_odometry()
                        now = time.monotonic()
                        t = max(0., now-run_start)
                        point = sample(direction, t)
                        distance_state = distance_control.update(odometry, now, t)
                        result['distance_control'] = distance_state
                    if phase == 'running':
                        ipc.require(t < duration(direction)+5., 'Action exceeded fixed duration')
                        if len(records) == 2 and all(s['phase'] == 'motion_complete' for s in records.values()):
                            ipc.require(point['done'], 'Premature worker completion')
                        if (distance_state['reached'] and point['done'] and len(records) == 2
                                and all(s['phase'] == 'motion_complete' for s in records.values())):
                            # The limbs keep their origins while the sole base
                            # writer receives zero and actual wheels settle.
                            output(request_id, 'running', stage='waiting_for_stationary')
                            try:
                                monitor.health(stationary=True)
                            except BaseMonitorError as exc:
                                ipc.require(not monitor.error and str(exc).startswith('NOT_STATIONARY'), str(exc))
                            else:
                                phase, finishing_started = 'finishing', now
                    ipc.write(folder/'lease.json', ipc.stamped(request_id=request_id, **{
                        'continue': True, 'phase': phase, 'run_start': run_start,
                        'stationary': phase in ('preparing', 'finishing')}))
                    # F710's running lease remains active during orderly
                    # finishing; regressing its public phase cancels the workers.
                    output(request_id, 'running' if phase == 'finishing' else phase,
                           base_velocity=distance_state['base_velocity'] if phase == 'running' else [0., 0., 0.],
                           stage=phase, profile_t=t, log_dir=str(folder),
                           distance_control=distance_state,
                           wheel_travel_estimate_m=wheels['distance_estimate_m'])
                    base_log.write(json.dumps(ipc.stamped(profile_t=t, distance_control=distance_state, **wheels))+'\n')
                    if phase == 'finishing':
                        ipc.require(now-finishing_started < 3., 'Limb cleanup timed out')
                        monitor.health(stationary=True)
                        if (resident is not None and records.get('hands', {}).get('phase') == 'finished'
                                and resident.command.get('mode') != 'hold'):
                            # Leave arms motion_complete until the hand loop has
                            # stopped reading it as a live motion prerequisite.
                            resident.set_mode('hold')
                        if len(records) == 2 and all(s['phase'] == 'finished' for s in records.values()):
                            if resident is not None:
                                ipc.require(resident.holding(), 'Resident final hold unconfirmed')
                            target = math.hypot(*PROFILES[direction]['base_target_m'][:2])
                            observed = wheels.get('observed_wheel_travel_min_m', 0.)
                            ipc.require(observed >= target*.65,
                                        f'Base travel not observed: {observed:.3f}m of {target:.3f}m plan')
                            ipc.require(distance_state['reached'], 'Measured distance has not settled at target')
                            result['completed'] = True
                            result['wheel_travel_estimate_m'] = wheels['distance_estimate_m']
                            result['minimum_observed_wheel_travel_m'] = observed
                            break
                    time.sleep(max(0., .02-(time.monotonic()-tick_started)))
        except BaseException as exc:
            result['error'] = str(exc)
            if isinstance(exc, DistanceControlError):
                result['distance_control'] = exc.state
            print('STOP '+str(exc), flush=True)
        finally:
            # Zero is visible to the sole base writer before any slow cleanup.
            cleanup_phase = 'running' if result['completed'] else 'preparing'
            output(request_id, cleanup_phase, stage='stopping', error=result['error'])
            ipc.write(folder/'lease.json', ipc.stamped(request_id=request_id, **{
                'continue': False, 'phase': 'stopping', 'run_start': run_start}))
            ending_workers = {k: p for k, p in workers.items() if resident is None or k != 'arms'}
            for proc in ending_workers.values():
                if proc.poll() is None:
                    try:
                        proc.send_signal(signal.SIGTERM)
                    except ProcessLookupError:
                        pass
            deadline = time.monotonic()+3.
            while any(p.poll() is None for p in ending_workers.values()) and time.monotonic() < deadline:
                output(request_id, cleanup_phase, stage='stopping', error=result['error'])
                time.sleep(.04)
            killed = []
            for part, proc in ending_workers.items():
                if proc.poll() is None:
                    try:
                        proc.kill()
                        proc.wait(timeout=1.)
                    except (OSError, subprocess.TimeoutExpired) as exc:
                        result.setdefault('worker_kill_errors', {})[part] = str(exc)
                    killed.append(part)
            if killed:
                result['killed_workers'] = killed
                result['completed'] = False
            try:
                if resident is None:
                    cleanup = cleanup_confirmed(folder, workers)
                    if cleanup['workers_dead'] and not cleanup.get('arms_confirmed', False):
                        try:
                            recover_arm(folder)
                        except BaseException as exc:
                            result['arm_cleanup_error'] = str(exc)
                        cleanup = cleanup_confirmed(folder, workers)
                else:
                    cleanup = resident_cleanup(folder, ending_workers, resident, result, request_id)
                result['cleanup'] = cleanup
            except BaseException as exc:
                result['cleanup'] = {'stop_confirmed': False, 'error': str(exc)}
            if monitor:
                # Preserve the session snapshot, then close its receive queue.
                # Cleanup can take >.25s; polling that old queue after a fresh
                # stop window would manufacture a stale-final-feedback fault.
                result['last_session_base_feedback'] = monitor.snapshot()
                monitor.close()
                monitor = None
            try:
                result['base_stop'] = verify_base_stopped(request_id, result)
                if 'feedback' in result['base_stop']:
                    result['final_base_feedback'] = result['base_stop']['feedback']
            except BaseException as exc:
                result['base_stop'] = {'confirmed': False, 'error': str(exc)}
            result['stop_confirmed'] = (result['cleanup']['stop_confirmed']
                                        and result['base_stop']['confirmed'])
            if resident is not None and result['completed']:
                try:
                    ipc.require(resident.holding(), 'Resident hold lost during final stop verification')
                except RuntimeError as exc:
                    result['error'] = str(exc)
                    result['stop_confirmed'] = False
            if resident is not None and not result['stop_confirmed']:
                # Uncertain base/hand stop must never leave arms in a healthy-idle state.
                result['resident_stop'] = resident.stop(lambda: output(
                    request_id, 'preparing', stage='resident_stopping', stop_confirmed=False))
            if not result['stop_confirmed']:
                result['completed'] = False
                result['fault_latched'] = True
                result['recovery_required'] = True
                FAULT_OWNERS.append(locks.pop_all())
            for handle in handles:
                handle.close()
            for part in workers:
                path = folder/f'{part}_result.json'
                result[part] = ipc.read(path) if path.exists() else {'error': 'No worker result'}
            ipc.write(folder/'result.json', result)
    output(request_id, result_phase(result), result=result, log_dir=str(folder),
           stop_confirmed=result['stop_confirmed'], fault_latched=not result['stop_confirmed'])
    return result


def main():
    global RESIDENT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='Wait for new physical D-pad requests')
    parser.add_argument('--log-root', type=Path, default=ROOT/'log/social_motion')
    parser.add_argument('--resident-arms', action='store_true',
                        help='Keep monitored arm hold between completed physical D-pad actions')
    parser.add_argument('--motion-plans', action='store_true',
                        help='Serve explicitly previewed GUI plans under this same coordinator owner')
    args = parser.parse_args()
    if not args.execute:
        print(json.dumps({d: summary(d) for d in PROFILES}, ensure_ascii=False, indent=2))
        return
    args.log_root.mkdir(parents=True, exist_ok=True)
    RESIDENT = ResidentArmClient(ROOT) if args.resident_arms else None
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    with open('/tmp/svtrobo-social-coordinator.lock', 'a') as owner:
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            initial = ipc.read(ipc.INPUT)
        except (OSError, ValueError):
            initial = {}
        if not isinstance(initial, dict):
            initial = {}
        # Never replay a request across a daemon restart, including same boot.
        seen = {initial.get('request_id')}
        last_id = initial.get('request_id')
        terminal, terminal_fields = startup_status(initial)
        motion_server = None
        if args.motion_plans:
            from motion_plan_service import MotionPlanServer
            motion_server = MotionPlanServer(sys.modules[__name__], ROOT/'log/motion_plans')
        print('RECOVERY_REQUIRED: previous session stop unverified' if terminal_fields.get('fault_latched')
              else 'READY: waiting for fresh A-enabled D-pad edge; no startup movement', flush=True)
        while not STOPPED:
            try:
                if RESIDENT is not None:
                    RESIDENT.tick()
                    if RESIDENT.failure and not terminal_fields.get('fault_latched'):
                        stopped = stop_resident(last_id, RESIDENT, RESIDENT.failure)
                        terminal, terminal_fields = result_phase(stopped), {
                            'result': stopped, 'stop_confirmed': stopped['stop_confirmed'],
                            'fault_latched': not stopped['stop_confirmed']}
                if terminal_fields.get('fault_latched'):
                    if motion_server is not None:
                        motion_server.tick(normal_fault=True)
                    output(last_id, terminal, **terminal_fields)
                    time.sleep(.04)
                    continue
                if motion_server is not None:
                    try:
                        motion_server.tick()
                    except BaseException as exc:
                        # Never substitute an idle ACK after an unverified GUI
                        # exception; the F710 lease expires to zero independently.
                        motion_server.fault = True
                        motion_server.reason = 'Motion supervisor failure: '+str(exc)
                        print(motion_server.reason, flush=True)
                    if motion_server.fault or motion_server.terminal_pending:
                        output(last_id, terminal, **terminal_fields)
                        time.sleep(.02)
                        continue
                record = ipc.read(ipc.INPUT)
                request_id = record.get('request_id')
                if ipc.fresh(record) and request_id and request_id not in seen:
                    seen.add(request_id)
                    last_id = request_id
                    if (record.get('active') is True and record.get('armed') is True
                            and record.get('neutral') is True and record.get('direction') in PROFILES):
                        try:
                            result = (execute_request(record, args.log_root, RESIDENT) if RESIDENT is not None
                                      else execute_request(record, args.log_root))
                        except BaseException as exc:
                            # File/cleanup errors must not fall back to the
                            # preceding idle terminal acknowledgement.
                            result = {'completed': False, 'stop_confirmed': False,
                                      'fault_latched': True, 'recovery_required': True,
                                      'error': 'Session cleanup interrupted: '+str(exc)}
                            if RESIDENT is not None:
                                # Stop ownership even if writing a per-action log failed.
                                stopped = stop_resident(request_id, RESIDENT, result['error'])
                                result['resident_stop'] = stopped
                        terminal = result_phase(result)
                        terminal_fields = {'result': result,
                                           'stop_confirmed': result.get('stop_confirmed') is True,
                                           'fault_latched': result.get('stop_confirmed') is not True}
                    else:
                        terminal, terminal_fields = 'aborted', {'reason': 'request_not_active_and_neutral',
                                                               'stop_confirmed': True}
                output(last_id, terminal, **terminal_fields)
            except (OSError, ValueError, TypeError, AttributeError) as exc:
                # A malformed/missing file is not evidence of a successful stop.
                if RESIDENT is not None and RESIDENT.owner_id:
                    stopped = stop_resident(last_id, RESIDENT, 'Idle control I/O failed: '+str(exc))
                    terminal, terminal_fields = result_phase(stopped), {
                        'result': stopped, 'stop_confirmed': stopped['stop_confirmed'],
                        'fault_latched': not stopped['stop_confirmed']}
                    output(last_id, terminal, **terminal_fields)
                elif last_id is None:
                    output(None, 'aborted', reason='waiting_for_f710_interface', stop_confirmed=True)
                else:
                    terminal, terminal_fields = 'preparing', dict(error=str(exc), stop_confirmed=False,
                                                                 fault_latched=True, recovery_required=True)
                    output(last_id, terminal, **terminal_fields)
            time.sleep(.04)
        if RESIDENT is not None and (RESIDENT.proc is not None or RESIDENT.lock_handles):
            stopped = stop_resident(last_id, RESIDENT, 'coordinator_stopped')
            # Preserve an earlier unresolved hand/base fault across service stop.
            confirmed = stopped['stop_confirmed'] and not terminal_fields.get('fault_latched')
            terminal, terminal_fields = ('aborted' if confirmed else 'preparing'), {
                'result': stopped, 'stop_confirmed': confirmed, 'fault_latched': not confirmed}
        if motion_server is not None:
            motion_server.shutdown()
        output(last_id, terminal if terminal_fields.get('fault_latched') else 'aborted',
               **dict(terminal_fields, reason='coordinator_stopped'))
        if RESIDENT is not None and RESIDENT.disabled_confirmed:
            # Let F710 observe the final proof and return its stop-token ACK.
            for _ in range(5):
                time.sleep(.04)
                output(last_id, terminal if terminal_fields.get('fault_latched') else 'aborted',
                       **dict(terminal_fields, reason='coordinator_stopped'))


if __name__ == '__main__':
    main()
