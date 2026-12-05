#!/usr/bin/env python3
"""GUI-authorized, F710-arbitrated, single 20 cm base feedback trial.

Only the separate backend state file is written. The GUI request/heartbeat and
F710 input are never written here. No ROS publisher, CAN transmitter, arm/hand
client, service control or automatic retry exists in this process.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import time
import uuid

import social_session as ipc
import social_motion_coordinator as coordinator
from social_base_monitor import BaseMotionMonitor, BaseMonitorError
from social_distance_control import DistanceControlError
from base_translation_trial import (number, check_steering, check_continuity,
                                    make_controller, stop_requested, require_running)

ROOT = Path(__file__).resolve().parents[1]
LOCK = '/tmp/svtrobo-social-coordinator.lock'
INPUT = ipc.RUN/'svtrobo-ui-trial-input.json'
TICK_S = .02
READY_S = 600.


def plan():
    return dict(kind='gui_base_translation_trial', target_distance_m=.20, max_speed_m_s=.05,
        max_lateral_m=.02, max_yaw_error_rad=.04, max_path_m=.30, repeats=1,
        trigger='One GUI execute_once accepted by the independent F710 GUI gate; no A required',
        ready_timeout_s=READY_S, manual_armed_required=False, arms_and_hands_commanded=False,
        measured_distance_source='wheel_odometry', ground_distance_verified=False)


def validate_input(record, now, *, idle=False, check_controls=True):
    ipc.require(isinstance(record, dict) and type(record.get('schema_version')) is int
        and record['schema_version'] == 1 and record.get('kind') == 'gui_base_trial_input_v1'
        and record.get('boot_id') == ipc.BOOT and number(record.get('monotonic_s'))
        and 0 <= now-record['monotonic_s'] <= .25, 'GUI F710 input stale or invalid')
    for key in ('session_id', 'request_id'):
        value = record.get(key)
        ipc.require(value is None or isinstance(value, str) and bool(value), 'Invalid GUI '+key)
    if check_controls:
        ipc.require(record.get('ready') is True and record.get('neutral') is True
            and record.get('manual_armed') is False and record.get('arm_resident_owner') is None,
            'GUI trial requires ready neutral F710, manual A disarmed and no resident owner')
    if idle:
        ipc.require(record.get('active') is False and record.get('awaiting_terminal') is False
            and record.get('execution_enabled') is False, 'GUI trial cannot resume a pending session')
        twist = record.get('sent_twist')
        ipc.require(isinstance(twist, list) and len(twist) == 3 and
            all(number(v) and v == 0 for v in twist), 'Idle F710 must publish zero')
    return record


def emit(session, request_id, phase, **fields):
    coordinator.output(request_id, phase, session=session, **fields)


def new_monitor(config):
    return BaseMotionMonitor(wheel_perimeter=config['wheel_perimeter_m'],
                             max_speed_m_s=.06, distance_limit_m=.30)


def stationary(monitor, session=None, request_id=None):
    deadline = time.monotonic()+2.
    while True:
        require_running()
        if session is None:
            validate_input(ipc.read(INPUT), time.monotonic(), idle=True)
        else:
            record = session.check_request(request_id)
            twist = record.get('sent_twist')
            ipc.require(isinstance(twist, list) and len(twist) == 3
                and all(number(v) and v == 0 for v in twist), 'Nonzero drive before preparation')
            emit(session, request_id, 'preparing', stage='checking_wheels')
        monitor.poll()
        try:
            return monitor.health(stationary=True)
        except BaseMonitorError:
            if monitor.error or time.monotonic() >= deadline:
                raise
        time.sleep(TICK_S)


def fault_hold(session, request_id, result, folder):
    result.update(completed=False, fault_latched=True, recovery_required=True)
    try:
        ipc.write(folder/'result.json', result)
    except (OSError, ValueError):
        pass
    print('FAULT_LATCHED: GUI session retains zero lease and coordinator lock', flush=True)
    while True:
        try:
            emit(session, request_id, 'preparing', stage='fault_latched', can_execute=False,
                result=result, stop_confirmed=result.get('stop_confirmed') is True,
                fault_latched=True, recovery_required=True)
        except (OSError, ValueError):
            pass
        time.sleep(TICK_S)


def terminal_ack(session, request_id, result, folder):
    phase = 'finished' if result['completed'] else 'aborted'
    deadline, acknowledged = time.monotonic()+3., None
    while True:
        emit(session, request_id, phase, stage='terminal', can_execute=False, result=result,
            stop_confirmed=True, reason='session_spent', log_dir=str(folder),
            distance_control=result.get('distance_control'))
        if acknowledged is None:
            record = session.read(session.INPUT)
            if (session.fresh(record) and record.get('session_id') == session.session_id
                    and record.get('request_id') == request_id and record.get('active') is False
                    and record.get('awaiting_terminal') is False
                    and record.get('execution_enabled') is False
                    and record.get('arm_resident_owner') is None):
                acknowledged = time.monotonic()
                result['f710_terminal_ack'] = True
                ipc.write(folder/'result.json', result)
            elif time.monotonic() >= deadline:
                raise RuntimeError('GUI F710 terminal acknowledgement timed out')
        elif time.monotonic()-acknowledged >= 2.:
            return  # Leave a spent terminal record, never another ready lease.
        time.sleep(TICK_S)


def execute_once(folder):
    result = dict(plan(), completed=False, stop_confirmed=False, error=None, arm_hand_writes=0)
    # Admission and the first independent stop proof perform no IPC mutation.
    # Refusing someone else's pending/manual/resident session never ACKs it.
    try:
        require_running()
        ipc.require(coordinator.RESIDENT is None, 'Resident client must not exist')
        initial = validate_input(ipc.read(INPUT), time.monotonic(), idle=True)
        config = coordinator.load_odometry_config()
        with new_monitor(config) as initial_monitor:
            startup_proof = stationary(initial_monitor)
    except BaseException as exc:
        result.update(admission_rejected=True, error=str(exc))
        try:
            ipc.write(folder/'result.json', result)
        except (OSError, ValueError):
            pass
        print('NOT ADMITTED: '+str(exc), flush=True)
        return 1

    session = ipc.GuiTrialEndpoint(str(uuid.uuid4()))
    session.ready_expires_monotonic_s = time.monotonic()+READY_S
    result.update(session_id=session.session_id, startup_stationary=startup_proof)
    request_id, monitor, entered_running = None, None, False
    try:
        ipc.write(folder/'initial_input.json', initial)
        ipc.write(folder/'plan.json', dict(plan(), session_id=session.session_id, wheel_odometry_config=config))
        started = time.monotonic()
        print('READY: GUI execution button; one 20 cm base-only trial, manual A remains disarmed', flush=True)
        while True:
            require_running()
            ipc.require(time.monotonic() <= session.ready_expires_monotonic_s, 'GUI ready window expired')
            emit(session, None, 'aborted', stage='ready', can_execute=True, stop_confirmed=True)
            # Capture the identity of an already-cancelled accepted request
            # before checking neutral/ready: its stop ACK must name that ID.
            record = validate_input(session.read(session.INPUT), time.monotonic(), check_controls=False)
            if record.get('session_id') != session.session_id:
                validate_input(record, time.monotonic(), idle=True)
                ipc.require(time.monotonic()-started <= 2., 'F710 did not adopt the new GUI session')
            elif record.get('active') is True or record.get('awaiting_terminal') is True:
                candidate = record.get('request_id')
                ipc.require(isinstance(candidate, str) and bool(candidate)
                    and candidate != initial.get('request_id') and record['monotonic_s'] > started,
                    'A new GUI request identity is required')
                request_id = candidate
                result['request_id'] = request_id
                session.check_request(request_id)
                # Acknowledge the exact request immediately, before file logging.
                emit(session, request_id, 'preparing', stage='request_accepted', can_execute=False)
                ipc.write(folder/'request.json', record)
                break
            else:
                validate_input(record, time.monotonic(), idle=True)
            time.sleep(TICK_S)

        pre = coordinator.read_distance_odometry()
        coordinator.check_distance_source(pre)
        check_steering(pre, time.monotonic(), aligned=False)
        before = make_controller(config); before.anchor(pre, time.monotonic())
        ipc.write(folder/'before_steering_odometry.json', pre)
        monitor = new_monitor(config).open()
        stationary(monitor, session, request_id)
        monitor.reset_distance()
        coordinator.prepare_steering(request_id, 'up', monitor, session=session)
        result['preparation_wheels'] = monitor.snapshot()
        ready = coordinator.read_distance_odometry()
        coordinator.check_distance_source(ready)
        check_steering(ready, time.monotonic(), aligned=True)
        control = make_controller(config); control.anchor(ready, time.monotonic())
        check_continuity(before, control)
        ipc.write(folder/'distance_anchor.json', ready)
        monitor.reset_distance()
        run_start, entered_running = time.monotonic(), True
        print('RUNNING: GUI-authorized forward 0.20 m using wheel feedback', flush=True)
        with (folder/'ticks.jsonl').open('w', buffering=1) as tick_log:
            while True:
                tick_start = time.monotonic()
                require_running(); session.check_request(request_id)
                monitor.poll(); wheels = monitor.health()
                odometry = coordinator.read_distance_odometry()
                now = time.monotonic()
                steering = check_steering(odometry, now, aligned=True)
                state = control.update(odometry, now, now-run_start)
                result['distance_control'] = state
                emit(session, request_id, 'running', stage='base_only_distance_trial',
                    base_velocity=state['base_velocity'], distance_control=state, can_execute=False,
                    log_dir=str(folder))
                tick_log.write(json.dumps(ipc.stamped(session_id=session.session_id,
                    distance_control=state, steering=steering, odometry=odometry,
                    wheel_feedback=wheels), allow_nan=False)+'\n')
                if state['reached']:
                    monitor.health(stationary=True)
                    result.update(completed=True, last_session_wheels=wheels)
                    break
                time.sleep(max(0., TICK_S-(time.monotonic()-tick_start)))
    except BaseException as exc:
        result['error'] = str(exc)
        if isinstance(exc, DistanceControlError):
            result['distance_control'] = exc.state
        print('STOP: '+str(exc), flush=True)
    finally:
        try:
            emit(session, request_id, 'running' if entered_running else 'preparing',
                 stage='stopping', base_velocity=[0., 0., 0.], can_execute=False)
        except (OSError, ValueError) as exc:
            result['zero_lease_error'] = str(exc)
        if monitor is not None:
            try:
                monitor.close()
            except BaseException as exc:
                result['monitor_close_error'] = str(exc)
        try:
            result['base_stop'] = coordinator.verify_base_stopped(request_id, result, session=session)
            result['stop_confirmed'] = result['base_stop'].get('confirmed') is True
        except BaseException as exc:
            result['base_stop'] = dict(confirmed=False, error=str(exc))
        if not result['stop_confirmed']:
            result['completed'] = False
        try:
            ipc.write(folder/'result.json', result)
        except (OSError, ValueError) as exc:
            result['result_write_error'] = str(exc)
    if not result['stop_confirmed'] or result.get('result_write_error'):
        fault_hold(session, request_id, result, folder)
    try:
        terminal_ack(session, request_id, result, folder)
    except (OSError, ValueError, RuntimeError) as exc:
        result['error'] = result.get('error') or 'Terminal acknowledgement: '+str(exc)
        fault_hold(session, request_id, result, folder)
    return 0 if result['completed'] else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-once', action='store_true')
    parser.add_argument('--log-root', type=Path, default=ROOT/'log/gui_base_translation_trial')
    args = parser.parse_args(argv)
    if not args.execute_once:
        print(json.dumps(plan(), ensure_ascii=False, indent=2)); return 0
    with open(LOCK, 'a') as owner:
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        coordinator.STOPPED = False
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, stop_requested)
        folder = args.log_root/(time.strftime('%Y%m%d_%H%M%S')+'_'+str(os.getpid()))
        folder.mkdir(parents=True, exist_ok=False)
        return execute_once(folder)


if __name__ == '__main__':
    raise SystemExit(main())
