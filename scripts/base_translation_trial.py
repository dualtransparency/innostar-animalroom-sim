#!/usr/bin/env python3
"""One physical F710-triggered 20 cm base trial; default is a plan printout.

F710 remains the sole robot command publisher. This temporary coordinator only
writes its existing leased state file and receives wheel feedback; it never
writes the F710 input, starts services, or constructs arm/hand controllers.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import time

import social_session as ipc
import social_motion_coordinator as coordinator
from social_base_monitor import BaseMotionMonitor, BaseMonitorError
from social_distance_control import DistanceController, DistanceControlError

ROOT = Path(__file__).resolve().parents[1]
LOCK = '/tmp/svtrobo-social-coordinator.lock'
WAIT_S = 180.
TICK_S = .02


def plan():
    return dict(kind='base_translation_trial', direction='up', target_distance_m=.20,
        max_speed_m_s=.05, max_yaw_error_rad=.04, max_lateral_m=.02,
        max_path_m=.30, wait_for_physical_trigger_s=WAIT_S, repeats=1,
        trigger='fresh disarmed neutral startup, then physical A and new UP',
        measured_distance_source='wheel_odometry', ground_distance_verified=False,
        arms_and_hands_commanded=False, f710_sole_command_publisher=True)


def number(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def check_input(record, now, *, disarmed=False):
    ipc.require(isinstance(record, dict) and ipc.fresh(record, now=now), 'F710 input stale or invalid')
    request_id = record.get('request_id')
    ipc.require(request_id is None or isinstance(request_id, str) and bool(request_id),
                'Invalid F710 request identity')
    resident = record.get('arm_resident')
    ipc.require(isinstance(resident, dict) and not resident.get('owner_id')
                and not resident.get('stop_token'), 'Resident arm ownership must be absent')
    ipc.require(record.get('neutral') is True, 'F710 controls must be neutral')
    twist = record.get('sent_twist')
    ipc.require(isinstance(twist, list) and len(twist) == 3 and
                all(number(v) and v == 0 for v in twist), 'F710 is not publishing zero')
    if disarmed:
        ipc.require(record.get('armed') is False and record.get('active') is False
                    and record.get('awaiting_terminal') is False,
                    'Startup requires disarmed idle F710 with no pending request')
    return record


def check_steering(odometry, now, *, aligned):
    """Fault and angle share each type-2 steering frame's source timestamp."""
    ipc.require(isinstance(odometry, dict) and odometry.get('valid') is True
                and odometry.get('online') is True, 'Wheel odometry unavailable')
    stamp = odometry.get('monotonic_s')
    ipc.require(number(stamp) and 0 <= now-stamp <= .15, 'Wheel publication stale or future')
    feedback = odometry.get('feedback')
    ipc.require(isinstance(feedback, dict) and feedback.get('valid') is True,
                'Wheel source feedback invalid')
    angles, times = feedback.get('steering_rad'), feedback.get('source_times_s')
    codes = feedback.get('fault_codes')
    ipc.require(isinstance(angles, list) and len(angles) == 4 and all(number(v) for v in angles),
                'Four real steering angles are required')
    ipc.require(isinstance(times, list) and len(times) == 8 and
                all(number(t) and 0 <= now-t <= .15 and t <= stamp for t in times[4:]),
                'Steering source timestamps stale, missing or future')
    faults = codes.get('steering') if isinstance(codes, dict) else None
    ipc.require(isinstance(faults, list) and len(faults) == 4 and
                all(type(v) is int and v == 0 for v in faults), 'Steering fault or missing fault status')
    if aligned:
        ipc.require(all(abs(v) <= .04 for v in angles), 'Actual steering exceeds 0.04 rad from forward')
    return dict(steering_rad=list(angles), source_times_s=list(times[4:]), fault_codes=list(faults))


def make_controller(config):
    return DistanceController('up', boot_id=ipc.BOOT, target_distance_m=.20, max_speed_m_s=.05,
        config=dict(wheel_perimeter_m=config['wheel_perimeter_m'],
                    max_yaw_rad=.04, max_lateral_m=.02, max_path_m=.30))


def check_continuity(before, after):
    ipc.require(after.identity == before.identity and after.odom_config_hash == before.odom_config_hash
                and after.anchor_pose['gap_count'] == before.anchor_pose['gap_count'],
                'Wheel odometry identity, configuration or gap changed during preparation')


def stop_requested(*unused):
    # Also reaches prepare_steering's bounded 20 ms cancellation checks.
    coordinator.STOPPED = True


def require_running():
    ipc.require(not coordinator.STOPPED, 'Trial interrupted')


def stationary_window(monitor, request_id, *, startup=False):
    deadline = time.monotonic()+2.
    while True:
        require_running()
        if startup:
            check_input(ipc.read(ipc.INPUT), time.monotonic(), disarmed=True)
        else:
            record = ipc.check_request(request_id)
            check_input(record, time.monotonic())
        coordinator.output(request_id, 'preparing', stage='trial_checking_wheels', stop_confirmed=False)
        monitor.poll()
        try:
            return monitor.health(stationary=True)
        except BaseMonitorError:
            if monitor.error or time.monotonic() >= deadline:
                raise
        time.sleep(TICK_S)


def fault_hold(request_id, result, folder):
    """No uncertain stop releases ownership; external recovery is required."""
    result.update(completed=False, fault_latched=True, recovery_required=True)
    try:
        ipc.write(folder/'result.json', result)
    except (OSError, ValueError):
        pass
    print('FAULT_LATCHED: zero lease retained; explicit recovery required', flush=True)
    while True:
        try:
            coordinator.output(request_id, 'preparing', stage='trial_fault_latched',
                result=result, stop_confirmed=result.get('stop_confirmed') is True,
                fault_latched=True, recovery_required=True)
        except (OSError, ValueError):
            pass  # An unavailable state file also expires F710's velocity lease.
        time.sleep(TICK_S)


def finish_ack(request_id, result, folder):
    phase = 'finished' if result['completed'] else 'aborted'
    deadline = time.monotonic()+3.
    while True:
        # This terminal both ACKs the current request and forbids another edge.
        coordinator.output(request_id, phase, result=result, stop_confirmed=True,
                           fault_latched=False, reason='coordinator_stopped', log_dir=str(folder))
        record = ipc.read(ipc.INPUT)
        if (isinstance(record, dict) and ipc.fresh(record) and record.get('request_id') == request_id
                and record.get('active') is False and record.get('awaiting_terminal') is False):
            result['f710_terminal_ack'] = True
            ipc.write(folder/'result.json', result)
            return
        if time.monotonic() >= deadline:
            result['error'] = result.get('error') or 'F710 terminal acknowledgement timeout'
            fault_hold(request_id, result, folder)
        time.sleep(TICK_S)


def execute_once(folder):
    result = dict(plan(), completed=False, stop_confirmed=False, error=None,
                  arm_hand_writes=0, physical_trial_requested=True)
    request_id, monitor, entered_running = None, None, False
    config = None
    # Admission is read-only. An existing pending/armed/resident session belongs
    # to somebody else; this trial must not write its lease or acknowledge it.
    try:
        require_running()
        ipc.require(coordinator.RESIDENT is None, 'Resident client must not exist in this trial')
        initial = check_input(ipc.read(ipc.INPUT), time.monotonic(), disarmed=True)
    except BaseException as exc:
        result.update(admission_rejected=True, error=str(exc))
        try:
            ipc.write(folder/'result.json', result)
        except (OSError, ValueError):
            pass
        print('NOT ADMITTED: '+str(exc), flush=True)
        return 1
    try:
        request_id = initial.get('request_id')
        ipc.write(folder/'initial_input.json', initial)
        config = coordinator.load_odometry_config()
        ipc.write(folder/'plan.json', dict(plan(), wheel_odometry_config=config))
        with BaseMotionMonitor(wheel_perimeter=config['wheel_perimeter_m'],
                               max_speed_m_s=.06, distance_limit_m=.30) as startup_monitor:
            result['startup_stationary'] = stationary_window(startup_monitor, request_id, startup=True)
        started = time.monotonic()
        armed_seen = False
        print('READY: new physical A then UP; one 20 cm base-only trial', flush=True)
        while True:
            require_running()
            ipc.require(time.monotonic()-started <= WAIT_S, 'Physical trigger wait expired')
            coordinator.output(request_id, 'aborted', stop_confirmed=True,
                               reason='base_trial_ready', stage='waiting_for_new_A_and_UP')
            record = ipc.read(ipc.INPUT)
            check_input(record, time.monotonic())
            ipc.require(type(record.get('armed')) is bool, 'F710 armed state invalid')
            if record['armed']:
                armed_seen = True
            else:
                ipc.require(not armed_seen, 'F710 disarmed after A; trial consumed')
            candidate = record.get('request_id')
            if candidate != request_id:
                ipc.require(isinstance(candidate, str) and bool(candidate), 'Invalid new request identity')
                request_id = candidate  # A rejected direction consumes the trial too.
                result['request_id'] = request_id
                ipc.write(folder/'request.json', record)
                ipc.require(record.get('direction') == 'up', 'Only UP is accepted; trial consumed')
                ipc.require(record.get('armed') is True and record.get('active') is True
                            and record.get('awaiting_terminal') is True
                            and record['monotonic_s'] > started, 'New armed physical UP request required')
                break
            ipc.require(record.get('active') is False and record.get('awaiting_terminal') is False,
                        'Old or pending request cannot start this trial')
            time.sleep(TICK_S)

        pre = coordinator.read_distance_odometry()
        coordinator.check_distance_source(pre)
        check_steering(pre, time.monotonic(), aligned=False)
        before = make_controller(config)
        before.anchor(pre, time.monotonic())
        ipc.write(folder/'before_steering_odometry.json', pre)
        monitor = BaseMotionMonitor(wheel_perimeter=config['wheel_perimeter_m'],
                                   max_speed_m_s=.06, distance_limit_m=.30).open()
        stationary_window(monitor, request_id)
        monitor.reset_distance()
        coordinator.prepare_steering(request_id, 'up', monitor)
        result['preparation_wheels'] = monitor.snapshot()
        ready = coordinator.read_distance_odometry()
        coordinator.check_distance_source(ready)
        check_steering(ready, time.monotonic(), aligned=True)
        control = make_controller(config)
        control.anchor(ready, time.monotonic())
        check_continuity(before, control)
        ipc.write(folder/'distance_anchor.json', ready)
        monitor.reset_distance()
        run_start = time.monotonic()
        entered_running = True
        print('RUNNING: forward 0.20 m using wheel feedback', flush=True)
        with (folder/'ticks.jsonl').open('w', buffering=1) as tick_log:
            while True:
                tick_start = time.monotonic()
                require_running()
                ipc.check_request(request_id)
                monitor.poll()
                wheels = monitor.health()
                odometry = coordinator.read_distance_odometry()
                now = time.monotonic()
                steering = check_steering(odometry, now, aligned=True)
                state = control.update(odometry, now, now-run_start)
                result['distance_control'] = state
                coordinator.output(request_id, 'running', stage='base_only_distance_trial',
                    base_velocity=state['base_velocity'], distance_control=state, log_dir=str(folder))
                tick_log.write(json.dumps(ipc.stamped(distance_control=state, steering=steering,
                    odometry=odometry, wheel_feedback=wheels), allow_nan=False)+'\n')
                if state['reached']:
                    monitor.health(stationary=True)
                    result['completed'] = True
                    result['last_session_wheels'] = wheels
                    break
                time.sleep(max(0., TICK_S-(time.monotonic()-tick_start)))
    except BaseException as exc:
        result['error'] = str(exc)
        if isinstance(exc, DistanceControlError):
            result['distance_control'] = exc.state
        print('STOP: '+str(exc), flush=True)
    finally:
        try:
            coordinator.output(request_id, 'running' if entered_running else 'preparing',
                               stage='trial_stopping', base_velocity=[0., 0., 0.])
        except (OSError, ValueError) as exc:
            result['zero_lease_error'] = str(exc)
        if monitor is not None:
            try:
                monitor.close()
            except BaseException as exc:
                result['monitor_close_error'] = str(exc)
        try:
            result['base_stop'] = coordinator.verify_base_stopped(request_id, result)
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
        fault_hold(request_id, result, folder)
    try:
        finish_ack(request_id, result, folder)
    except (OSError, ValueError) as exc:
        result['error'] = result.get('error') or 'Terminal acknowledgement I/O: '+str(exc)
        fault_hold(request_id, result, folder)
    return 0 if result['completed'] else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-once', action='store_true')
    parser.add_argument('--log-root', type=Path, default=ROOT/'log/base_translation_trial')
    args = parser.parse_args(argv)
    if not args.execute_once:
        print(json.dumps(plan(), ensure_ascii=False, indent=2))
        return 0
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
