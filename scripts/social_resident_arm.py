#!/usr/bin/env python3
"""Explicit resident arm writer: fixed-baseline monitored hold between actions.

No hardware is opened without --execute. The coordinator supplies inherited
arm/query locks and a fresh lease; B, disarm, disconnect or owner loss disables
all fourteen joints. Normal action completion keeps the same writer and origin.
"""
import argparse
import copy
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import time
import uuid

import arm_semantic_trial as arm
import social_session as ipc
from social_motion_profile import (PROFILES, ELBOWS, active_joints, duration, sample,
                                   ARM_GAIN_RAMP_S, ARM_GAIN_SETTLE_S, PREPARE_S)
from social_program_timeline import CAPTURE_POSE_WINDOWS, baseline_region_valid, capture_evidence

common, hold = arm.common, arm.hold
MIRROR = Path('/run/svtrobo-control/svtrobo-resident-arm-state.json')
STOPPED = False
PERIOD, OUTPUT_PERIOD, SETTLE_S = .02, .04, .15


class ResidentStop(RuntimeError):
    pass


def stop(*_):
    global STOPPED
    STOPPED = True


def configure(direction=None):
    """Reset all globals, then keep both elbows' hold gains constant."""
    arm.configure_profile('duet_fast')
    arm.ACTIVE_TARGETS = () if direction is None else active_joints(direction)
    arm.AMPLITUDE = (0. if direction is None else math.radians(max(
        p[4] for pulses in PROFILES[direction]['arm_pulses'].values() for p in pulses)))
    for key in ELBOWS:
        arm.GAINS[key], arm.TORQUES[key] = (45., 3.), 3.
    for key in arm.SPEEDS:
        arm.SPEEDS[key] = .50 if key in arm.ACTIVE_TARGETS else .20


def validate_lock_fds(fds):
    expected = {'/tmp/svtrobo-arm-microtrial.lock', '/tmp/svtrobo-upper-query.lock'}
    ipc.require(len(fds) == 2 and len(set(fds)) == 2 and all(fd >= 3 for fd in fds),
                'Two inherited arm/query lock descriptors required')
    paths = {os.readlink(f'/proc/self/fd/{fd}') for fd in fds}
    ipc.require(paths == expected, 'Inherited lock identities mismatch')
    for fd in fds:
        os.fstat(fd)
        # pass_fds preserves the parent's open file description and flock.
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)


class ResidentArm:
    def __init__(self, folder, owner_id, parent_pid, lock_fds=()):
        self.folder, self.owner_id, self.parent_pid = Path(folder), owner_id, parent_pid
        self.lock_fds = tuple(lock_fds)
        self.wire = None
        self.baseline, self.originals, self.output_origins, self.outputs = {}, {}, {}, {}
        self.phase, self.targets = 'initializing', {}
        self.action, self.log = None, None
        self.seen_requests, self.seen_folders = set(), set()
        self.last_lease_stamp, self.owner_observed = None, False
        self.next_output, self.settled_since = 0., None
        self.ready_at, self.run_start = None, None
        self.no_write, self.holding_confirmed = True, False
        self.result = {'owner_id': owner_id, 'parent_pid': parent_pid,
                       'disabled_confirmed': False, 'no_write': True, 'error': None}

    def control(self):
        if STOPPED or (self.folder/'STOP').exists():
            raise ResidentStop('Resident operator/process stop')
        ipc.require(os.getppid() == self.parent_pid and self.parent_pid > 1,
                    'Resident coordinator parent lost')
        lease = ipc.read(self.folder/'control.json')
        record = ipc.read(ipc.INPUT)
        now = time.monotonic()  # After both reads; never compare with an earlier tick.
        ipc.require(isinstance(lease, dict) and ipc.fresh(lease, now=now)
                    and lease.get('owner_id') == self.owner_id
                    and lease.get('parent_pid') == self.parent_pid,
                    'Resident owner lease invalid/stale')
        stamp = lease['monotonic_s']
        ipc.require(self.last_lease_stamp is None or stamp >= self.last_lease_stamp,
                    'Resident owner lease regressed')
        self.last_lease_stamp = stamp
        ipc.require(lease.get('mode') in ('prepare', 'run', 'hold', 'stop'), 'Invalid resident mode')
        if lease['mode'] == 'stop':
            raise ResidentStop('Coordinator requested resident stop')
        ipc.require(isinstance(record, dict) and ipc.fresh(record, now=now),
                    'Resident F710 heartbeat stale')
        resident = record.get('arm_resident')
        ipc.require(resident is None or isinstance(resident, dict), 'Invalid F710 resident record')
        resident = resident or {}
        if resident.get('stop_token'):
            raise ResidentStop('F710 resident stop token')
        owner = resident.get('owner_id')
        ipc.require(owner == self.owner_id or (owner is None and not self.owner_observed),
                    'F710 resident owner changed')
        self.owner_observed = self.owner_observed or owner == self.owner_id
        ipc.require(record.get('armed') is True, 'Resident F710 disarmed/disconnected')
        if lease['mode'] in ('prepare', 'run'):
            ipc.require(record.get('request_id') == lease.get('request_id')
                        and record.get('active') is True and record.get('neutral') is True,
                        'Resident action cancelled/manual takeover')
        return lease

    @staticmethod
    def action_identity(lease):
        return (lease.get('request_id'), lease.get('direction'), lease.get('action_folder'))

    def require_current_action(self, lease):
        ipc.require(self.action is not None and self.action_identity(lease) == self.action['identity'],
                    'Resident action identity changed')

    def check_prepare(self):
        lease = self.control()
        self.require_current_action(lease)
        ipc.require(lease['mode'] == 'prepare' and lease.get('stationary') is True,
                    'Resident preparation requires stationary chassis')
        self.publish(action_phase='preparing')

    def before(self):
        return dict(owner_id=self.owner_id, baseline_rad=dict(self.baseline),
                    limits=dict(self.wire.limits), original_watchdogs=dict(self.originals),
                    gains=dict(arm.GAINS), torques=dict(arm.TORQUES),
                    capture_evidence=copy.deepcopy(self.result.get('capture_evidence')))

    def new_action(self, lease, *, first=False):
        ipc.require(lease['mode'] == 'prepare' and lease.get('stationary') is True,
                    'New resident action requires stationary prepare')
        ipc.require(first or (self.phase == 'holding' and self.holding_confirmed
                             and self.action['finalized']), 'Resident is not holding after a finished action')
        request_id, direction, folder = self.action_identity(lease)
        ipc.require(isinstance(request_id, str) and request_id and direction in PROFILES,
                    'Invalid resident action request')
        ipc.require(isinstance(folder, str) and Path(folder).is_absolute() and Path(folder).is_dir(),
                    'Invalid resident action folder')
        resolved = Path(folder).resolve()
        ipc.require(request_id not in self.seen_requests and resolved not in self.seen_folders
                    and not (resolved/'arms_result.json').exists(), 'Resident action replay refused')
        self.seen_requests.add(request_id)
        self.seen_folders.add(resolved)
        self.action = {'identity': (request_id, direction, folder), 'folder': resolved,
                       'completed': False, 'finalized': False, 'profile_t': 0.,
                       'elbows': {key: {'planned_delta_deg': max(p[4] for p in PROFILES[direction]['arm_pulses'][key]),
                                        'actual_max_delta_deg': 0., 'peak_speed_rad_s': 0.,
                                        'peak_torque_Nm': 0.} for key in active_joints(direction)}}
        self.log = (resolved/'arms_samples.jsonl').open('x', buffering=1)
        self.run_start, self.settled_since, self.holding_confirmed = None, None, False
        configure()
        if not first:
            self.check_envelope(direction)
            ipc.write(resolved/'arms_before.json', self.before())
            self.phase, self.ready_at = 'ready', time.monotonic()
        self.publish(action_phase='preparing' if first else 'ready')

    def check_envelope(self, direction):
        for key in active_joints(direction):
            amplitude = math.radians(max(p[4] for p in PROFILES[direction]['arm_pulses'][key]))
            ipc.require(arm.native_lower_bound(key, self.baseline) <= self.baseline[key]
                        and self.baseline[key]+amplitude <= arm.ELBOW_NATIVE_LIMITS[1],
                        'Resident elbow native envelope')

    def feedback(self):
        self.wire.refresh()
        now = time.monotonic()
        if now >= self.next_output:
            for key in ELBOWS:
                bus, motor = key.split(':')
                self.wire.query(bus, int(motor), 81)
            self.next_output = now+OUTPUT_PERIOD
        self.wire.receive(.003)

    def check_outputs(self, *, capture=False):
        for key in ELBOWS:
            bus, motor = key.split(':')
            value, stamp = self.wire.params.get((bus, int(motor), 81), (math.nan, -1.))
            ipc.require(math.isfinite(value) and 0 <= time.monotonic()-stamp < .3,
                        f'Resident output encoder stale: {key}')
            if capture:
                self.output_origins.setdefault(key, value)
            ipc.require(key in self.output_origins, 'Resident output origin missing')
            self.outputs[key] = value-self.output_origins[key]
            actual = self.wire.states[key]['position_rad']-self.baseline[key]
            lower = arm.native_lower_bound(key, self.baseline)
            tolerance = 2*self.wire.limits[key][0]/65535 if lower < 0. else 0.
            ipc.require(lower-tolerance <= self.wire.states[key]['position_rad'] <= arm.ELBOW_NATIVE_LIMITS[1],
                        f'Resident native elbow feedback limit: {key}')
            ipc.require(abs(self.outputs[key]-actual) < math.radians(2),
                        f'Resident output encoder disagreement: {key}')

    def command(self, desired, gain, lease):
        # Recheck after receive/file I/O and immediately before position writes.
        latest = self.control()
        token = lambda s: (s['mode'], self.action_identity(s), s.get('run_start'))
        if token(latest) != token(lease):
            return False  # Observe the new owner command on the next 20 ms tick.
        self.no_write = False
        self.wire.command(desired, gain)
        self.targets = dict(desired)
        return True

    def initialize(self):
        self.wire = arm.GestureWire()
        self.baseline = common.preflight(self.wire, pose_windows=dict(CAPTURE_POSE_WINDOWS),
                                         coordinated_check=self.check_prepare)
        # Share GUI admission: capture current elbow angles within native bounds,
        # retain shoulder/wrist regions, and only move the selected elbows.
        ipc.require(baseline_region_valid(self.baseline), 'Outside resident captured pose region')
        self.result['capture_evidence'] = capture_evidence(self.baseline)
        self.targets = dict(self.baseline)
        self.check_envelope(self.action['identity'][1])
        for bus, motor in hold.JOINTS:
            self.check_prepare()
            value = self.wire.parameter(bus, motor, 9)
            ipc.require(value in (0, common.MOTOR_TIMEOUT_COUNTS), 'Unexpected resident watchdog')
            self.originals[f'{bus}:{motor}'] = value
        # Both records commit before the first RAM-watchdog or motor write.
        ipc.write(self.folder/'before.json', self.before())
        ipc.write(self.action['folder']/'arms_before.json', self.before())
        self.wire.origins, self.wire.allow_commands = dict(self.baseline), True
        for bus, motor in hold.JOINTS:
            self.check_prepare()
            self.no_write = False
            self.wire.timeout(bus, motor, common.MOTOR_TIMEOUT_COUNTS)
        start = last = time.monotonic()
        stage, enabled_at, ramp_started = 'preload', None, None
        while True:
            tick = time.monotonic()
            lease = self.control()
            self.require_current_action(lease)
            ipc.require(lease['mode'] == 'prepare' and lease.get('stationary') is True,
                        'Resident initialization lease changed')
            ipc.require(tick-last < .12, 'Resident arm scheduling gap')
            last = tick
            self.feedback()
            now = time.monotonic()
            arm.check(self.wire, self.baseline, self.baseline, {0} if stage == 'preload'
                      else {0, 1} if stage == 'enable' else {1})
            output_ready = all(math.isfinite(self.wire.params.get((key.split(':')[0], int(key[-1]), 81),
                                     (math.nan, -1.))[0])
                               and 0 <= now-self.wire.params[(key.split(':')[0], int(key[-1]), 81)][1] < .3
                               for key in ELBOWS)
            if stage == 'preload' and not output_ready:
                ipc.require(now-start <= .2, 'Resident initial output encoders missing/stale')
            else:
                self.check_outputs(capture=stage == 'preload')
            gain = 0. if ramp_started is None else min((now-ramp_started)/ARM_GAIN_RAMP_S, 1.)
            if not self.command(self.baseline, gain, lease):
                continue
            if stage == 'preload' and now-start > .2:
                ipc.require(output_ready and set(self.output_origins) == set(ELBOWS),
                            'Resident initial output encoders unavailable')
                for bus, motor in hold.JOINTS:
                    self.check_prepare()
                    self.wire.special(bus, motor, 0xfc)
                    key = f'{bus}:{motor}'
                    self.wire.send(bus, motor, common.mit(self.baseline[key], 0., arm.GAINS[key][1],
                                                         self.wire.limits[key]), kind='mit')
                stage, enabled_at = 'enable', time.monotonic()
            elif stage == 'enable':
                ipc.require(now-enabled_at < .25, 'Resident enable acknowledgement timeout')
                if all(s['status_nibble'] == 1 and s['time'] >= enabled_at for s in self.wire.states.values()):
                    stage, ramp_started = 'ramp', now
            elif stage == 'ramp' and now-start >= PREPARE_S and now-ramp_started >= ARM_GAIN_RAMP_S+ARM_GAIN_SETTLE_S:
                self.phase, self.ready_at = 'ready', now
                self.publish(action_phase='ready')
                return
            self.publish(action_phase='preparing')
            time.sleep(max(0., PERIOD-(time.monotonic()-tick)))

    def settled(self):
        errors = {key: math.degrees(abs(s['position_rad']-self.baseline[key]))
                  for key, s in self.wire.states.items()}
        okay = max(errors.values()) <= 2. and all(abs(s['velocity_rad_s']) <= .05
                                                 for s in self.wire.states.values())
        now = time.monotonic()
        self.settled_since = (self.settled_since if self.settled_since is not None else now) if okay else None
        return okay and now-self.settled_since >= SETTLE_S, errors

    def action_result(self, **extra):
        result = dict(owner_id=self.owner_id, request_id=self.action['identity'][0],
                      completed=self.action['completed'], holding_confirmed=False,
                      disabled_confirmed=False, no_write=self.no_write, error=None,
                      baseline_rad=dict(self.baseline), elbows=copy.deepcopy(self.action['elbows']),
                      capture_evidence=copy.deepcopy(self.result.get('capture_evidence')))
        result.update(extra)
        result['tracking_accepted_2deg'] = result['completed'] and all(
            abs(item['planned_delta_deg']-item['actual_max_delta_deg']) <= 2.
            for item in result['elbows'].values())
        return result

    def finish_action(self):
        ipc.require(self.action['completed'] and not self.action['finalized'], 'Resident finish handshake invalid')
        settled, errors = self.settled()
        ipc.require(settled, 'Resident return not stable for hold')
        configure()
        self.phase, self.holding_confirmed = 'holding', True
        result = self.action_result(holding_confirmed=True, return_error_deg=errors,
                                    watchdogs_active=True)
        ipc.write(self.action['folder']/'arms_result.json', result)
        self.publish(action_phase='finished', action_result=result)
        self.action['finalized'] = True
        self.log.close()
        self.log = None

    def publish(self, *, action_phase=None, action_result=None):
        record = ipc.stamped(owner_id=self.owner_id, parent_pid=self.parent_pid, phase=self.phase,
                             request_id=None if self.action is None else self.action['identity'][0],
                             current_request_id=None if self.action is None else self.action['identity'][0],
                             action_folder=None if self.action is None else str(self.action['folder']),
                             direction=None if self.action is None else self.action['identity'][1],
                             states={} if self.wire is None else dict(self.wire.states),
                             limits={} if self.wire is None else dict(self.wire.limits),
                             baseline_rad=dict(self.baseline), targets_rad=dict(self.targets),
                             output_delta_rad=dict(self.outputs), holding_confirmed=self.holding_confirmed,
                             disabled_confirmed=self.result['disabled_confirmed'], no_write=self.no_write,
                             error=self.result.get('error'))
        ipc.write(self.folder/'state.json', record)
        ipc.write(MIRROR, record)
        if self.action is not None and not self.action['finalized'] and action_phase is not None:
            row = dict(record, phase=action_phase, profile_t=self.action['profile_t'])
            if action_result is not None:
                row['result'] = action_result
            ipc.write(self.action['folder']/'arms_state.json', row)
            if self.log is not None:
                self.log.write(json.dumps(row, allow_nan=False)+'\n')

    def loop(self):
        last = time.monotonic()
        while True:
            tick = time.monotonic()
            lease = self.control()
            ipc.require(tick-last < .12, 'Resident arm scheduling gap')
            last = tick
            mode = lease['mode']
            if mode == 'prepare':
                if self.action_identity(lease) != self.action['identity']:
                    self.new_action(lease)
                else:
                    ipc.require(self.phase == 'ready', 'Resident prepare phase regression')
                ipc.require(lease.get('stationary') is True, 'Resident prepare chassis not stationary')
            elif mode == 'run':
                self.require_current_action(lease)
                start = lease.get('run_start')
                ipc.require(isinstance(start, (int, float)) and not isinstance(start, bool)
                            and math.isfinite(start), 'Invalid resident run_start')
                if self.run_start is None:
                    now = time.monotonic()
                    ipc.require(self.phase == 'ready' and self.ready_at <= start
                                and -.10 <= start-now <= 1., 'Resident run_start outside ready window')
                    self.run_start = start
                    configure(self.action['identity'][1])
                    self.phase = 'running'
                else:
                    ipc.require(start == self.run_start and self.phase in ('running', 'motion_complete'),
                                'Resident run replay/regression')
            else:
                ipc.require(mode == 'hold' and self.phase in ('motion_complete', 'holding'),
                            'Resident hold before action completion')
            self.feedback()
            desired = dict(self.baseline)
            point = None
            if mode == 'run':
                direction = self.action['identity'][1]
                self.action['profile_t'] = max(0., time.monotonic()-self.run_start)
                ipc.require(self.action['profile_t'] < duration(direction)+5., 'Resident action exceeded fixed duration')
                point = sample(direction, self.action['profile_t'])
                for key, delta in point['arm_delta_rad'].items():
                    desired[key] += delta
            arm.check(self.wire, self.baseline, desired, {1})
            self.check_outputs()
            if not self.command(desired, 1., lease):
                time.sleep(max(0., PERIOD-(time.monotonic()-tick)))
                continue
            settled, errors = self.settled()
            if mode == 'run':
                for key, item in self.action['elbows'].items():
                    s = self.wire.states[key]
                    item['actual_max_delta_deg'] = max(item['actual_max_delta_deg'],
                        math.degrees(s['position_rad']-self.baseline[key]))
                    item['peak_speed_rad_s'] = max(item['peak_speed_rad_s'], abs(s['velocity_rad_s']))
                    item['peak_torque_Nm'] = max(item['peak_torque_Nm'], abs(s['reported_torque_Nm']))
                if point['done']:
                    ipc.require(max(errors.values()) <= 2., 'Resident arm return not reached')
                    if settled:
                        self.action['completed'], self.phase = True, 'motion_complete'
            elif mode == 'hold':
                if not self.action['finalized']:
                    self.finish_action()
                # Stable low speed is required for the completion handoff.
                # Thereafter arm.check keeps the specified 2deg/.20rad/s hold
                # bounds, including during authorized manual chassis driving.
                self.holding_confirmed = True
            self.publish(action_phase=self.phase if not self.action['finalized'] else None)
            time.sleep(max(0., PERIOD-(time.monotonic()-tick)))

    def run(self):
        try:
            validate_lock_fds(self.lock_fds)
            lease = self.control()
            self.new_action(lease, first=True)
            self.initialize()
            self.loop()
        except BaseException as error:
            self.result['error'] = str(error)
            self.result['stop_reason'] = str(error)
        finally:
            self.phase, self.holding_confirmed = 'stopping', False
            try:
                self.publish(action_phase='stopping' if self.action and not self.action['finalized'] else None)
            except BaseException:
                pass  # An IPC failure must never suppress motor cleanup.
            if self.wire is not None:
                if self.originals and self.wire.allow_commands:
                    try:
                        states = hold.disable_all(self.wire)
                        ipc.require(set(states) == {f'{b}:{m}' for b, m in hold.JOINTS}
                                    and all(s['status_nibble'] == 0 for s in states.values()),
                                    'Resident disable proof incomplete')
                        self.result.update(disabled_confirmed=True, disabled_states=states)
                        self.no_write = False
                        for key, count in self.originals.items():
                            bus, motor = key.split(':')
                            self.wire.timeout(bus, int(motor), count)
                        self.result['restored_watchdogs'] = dict(self.originals)
                    except BaseException as error:
                        self.result['cleanup_error'] = str(error)
                self.wire.close()
            self.result['no_write'] = self.no_write
            proved = self.result['disabled_confirmed'] and 'cleanup_error' not in self.result
            self.phase = 'disabled' if proved else 'fault'
            if self.action is not None and not self.action['finalized']:
                result = self.action_result(completed=False, error=self.result['error'],
                    disabled_confirmed=self.result['disabled_confirmed'],
                    **{k: self.result[k] for k in ('disabled_states', 'restored_watchdogs', 'cleanup_error')
                       if k in self.result})
                ipc.write(self.action['folder']/'arms_result.json', result)
                self.publish(action_phase='aborted', action_result=result)
                self.action['finalized'] = True
            if self.log is not None:
                self.log.close()
            ipc.write(self.folder/'result.json', self.result)
            self.publish()
            if proved:
                for fd in self.lock_fds:
                    os.close(fd)  # Parent retains its own flock descriptors.
        return self.result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--folder', type=Path)
    parser.add_argument('--owner-id')
    parser.add_argument('--parent-pid', type=int)
    parser.add_argument('--lock-fds', default='')
    args = parser.parse_args(argv)
    if not args.execute:
        print('Offline: resident arm writer requires --execute, inherited locks and live coordinator/F710 leases.')
        return 0
    try:
        uuid.UUID(args.owner_id)
        fds = tuple(int(value) for value in args.lock_fds.split(','))
        ipc.require(args.folder is not None and args.folder.is_dir()
                    and args.parent_pid is not None and args.parent_pid > 1,
                    'Resident folder/parent required')
    except (TypeError, ValueError, AttributeError, RuntimeError) as error:
        parser.error(str(error))
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    result = ResidentArm(args.folder, args.owner_id, args.parent_pid, fds).run()
    return 0 if result['disabled_confirmed'] and 'cleanup_error' not in result else 1


if __name__ == '__main__':
    raise SystemExit(main())
