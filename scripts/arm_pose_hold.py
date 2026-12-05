#!/usr/bin/env python3
"""Attended, continuous 14-joint hold at freshly measured encoder positions.

Default is read-only. Explicit execution requires stopped chassis/telemetry,
stationary unloaded hanging arms, and a neutral F710. B or service stop disables
all arm motors. No trajectories, hand commands, zeroing, or flash writes.
"""
import argparse
from collections import deque
import fcntl
import hashlib
import json
import math
import multiprocessing
import os
from pathlib import Path
import signal
import struct
import time

import arm_microtrial as common

JOINTS = tuple((bus, m) for bus in ('can0', 'can1') for m in range(1, 8))
KP, KD = 15., 1.5
STATE = Path(f'/run/user/{os.getuid()}/svtrobo-arm-hold.json')


class HoldWire(common.Wire):
    def __init__(self):
        super().__init__('can1')
        self.origins = {}

    def send(self, bus, cid, data, *, kind):
        if kind == 'query':
            return super().send(bus, cid, data, kind=kind)
        common.require(self.allow_commands and bus in self.sockets and len(data) == 8,
                       'Hold writes locked or invalid frame')
        if kind == 'timeout':
            common.require(cid == 0x7ff and (bus, data[0]) in JOINTS
                           and data[1:4] == bytes((0, 0x55, 9))
                           and struct.unpack('<I', data[4:])[0] in (0, common.MOTOR_TIMEOUT_COUNTS),
                           'Only arm watchdog RAM settings may be written')
        else:
            key = f'{bus}:{cid}'
            common.require((bus, cid) in JOINTS, 'Non-arm destination')
            if kind == 'special':
                common.require(data[:7] == b'\xff'*7 and data[7] in (0xfc, 0xfd),
                               'Only enable/disable allowed')
            elif kind == 'mit':
                common.require(key in self.origins, 'Missing measured hold origin')
                pm, vm, tm = self.limits[key]
                p = (data[0] << 8) | data[1]
                v = (data[2] << 4) | (data[3] >> 4)
                k = ((data[3] & 15) << 8) | data[4]
                d = (data[5] << 4) | (data[6] >> 4)
                tau = ((data[6] & 15) << 8) | data[7]
                common.require(p == common.uint(self.origins[key], -pm, pm, 16)
                               and v == common.uint(0, -vm, vm, 12)
                               and 0 <= k <= common.uint(KP, 0, 500, 12)
                               and d == common.uint(KD, 0, 5, 12)
                               and tau == common.uint(0, -tm, tm, 12),
                               'Only fixed measured position/limited gains/zero feedforward allowed')
            else:
                raise RuntimeError('Unknown hold write type')
        common.require(self.sockets[bus].send(struct.pack('=IBB2x64s', cid, 8, 1, data)) == 72,
                       'Short CAN send')

    def special(self, bus, m, code):
        self.send(bus, m, b'\xff'*7+bytes((code,)), kind='special')

    def timeout(self, bus, m, count):
        self.send(bus, 0x7ff, bytes((m, 0, 0x55, 9))+struct.pack('<I', count), kind='timeout')
        common.require(self.parameter(bus, m, 9) == count, f'Watchdog readback: {bus}:{m}')

    def command_all(self, kp):
        for bus, m in JOINTS:
            key = f'{bus}:{m}'
            self.send(bus, m, common.mit(self.origins[key], kp, KD, self.limits[key]), kind='mit')


def check(wire, baseline, allowed_status):
    now = time.monotonic()
    common.require(set(wire.states) == set(baseline) and len(baseline) == 14, 'Missing arm feedback')
    for key, s in wire.states.items():
        common.require(0 <= now-s['time'] <= .15, f'Stale feedback: {key}')
        common.require(s['status_nibble'] in allowed_status, f'Unexpected state: {key}')
        common.require(all(math.isfinite(s[k]) for k in ('position_rad', 'velocity_rad_s',
                       'reported_torque_Nm', 'mos_temperature_C', 'rotor_temperature_C')),
                       f'Nonfinite feedback: {key}')
        common.require(max(s['mos_temperature_C'], s['rotor_temperature_C']) < 50,
                       f'Temperature: {key}')
        common.require(abs(s['position_rad']-baseline[key]) <= math.radians(2), f'Hold drift: {key}')
        common.require(abs(s['velocity_rad_s']) <= .20, f'Speed: {key}')
        common.require(abs(s['reported_torque_Nm']) <= .60, f'Torque: {key}')


def disable_all(wire):
    started = time.monotonic()
    while time.monotonic()-started < 1.5:
        for bus, m in JOINTS:
            wire.special(bus, m, 0xfd)
            wire.query(bus, m)
        wire.receive(.015, detect_writers=False)
        if all((s := wire.states.get(f'{bus}:{m}')) and s['time'] >= started
               and s['status_nibble'] == 0 for bus, m in JOINTS):
            return dict(wire.states)
        time.sleep(.01)
    raise RuntimeError('Not all arm motors confirmed disabled; use physical emergency stop')


def write_live(record):
    tmp = STATE.with_suffix('.tmp')
    tmp.write_text(json.dumps(record, allow_nan=False)+'\n')
    tmp.replace(STATE)


def worker(baseline, limits, folder, heartbeat):
    result = {'stop_reason': None, 'enabled_confirmed': False}
    wire = joystick = None
    parent, stopped = os.getppid(), False
    history = deque(maxlen=1000)  # Bounded last ~20 s; never grow an unattended log.

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        wire = HoldWire()
        wire.limits, wire.origins, wire.allow_commands = limits, baseline, True
        joystick = common.StopInput()
        start = last = next_report = time.monotonic()
        phase = 'preload'
        while True:
            now = time.monotonic()
            heartbeat.send_bytes(struct.pack('d', now))
            common.require(not stopped and os.getppid() == parent and not (folder/'STOP').exists(),
                           'Operator/process stop')
            joystick.poll()
            common.require(now-last < .12, 'Control scheduling gap')
            last = now
            wire.refresh()
            wire.receive(.003)
            elapsed = now-start
            if phase == 'preload':
                if len(wire.states) < 14:
                    common.require(elapsed < .12, 'Initial feedback missing')
                    time.sleep(.01)
                    continue
                check(wire, baseline, {0})
                wire.command_all(0.)
                if elapsed > .2:
                    for bus, m in JOINTS:
                        wire.special(bus, m, 0xfc)
                        key = f'{bus}:{m}'
                        wire.send(bus, m, common.mit(baseline[key], 0., KD, limits[key]), kind='mit')
                    phase, enabled_at = 'enable', now
            elif phase == 'enable':
                check(wire, baseline, {0, 1})
                common.require(now-enabled_at < .25, 'Enable acknowledgement timeout')
                wire.command_all(0.)
                if all(s['status_nibble'] == 1 and s['time'] >= enabled_at for s in wire.states.values()):
                    phase = 'hold'
                    result['enabled_confirmed'] = True
                    print('HOLD_ENABLED: all 14 motors acknowledged; ramping gains at measured positions', flush=True)
            else:
                check(wire, baseline, {1})
                wire.command_all(KP*min(max((elapsed-.4)/4., 0.), 1.))
            row = {'online': True, 'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                   'host_timestamp_ns': time.time_ns(), 'elapsed_s': elapsed, 'phase': phase,
                   'fixed_targets_rad': baseline, 'states': dict(wire.states)}
            history.append(row)
            if now >= next_report:
                write_live(row)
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
                result['disabled_states'] = disable_all(wire)
            except BaseException as e:
                result['disable_error'] = str(e)
            wire.close()
        if joystick:
            joystick.close()
        (folder/'tail_samples.json').write_text(json.dumps(list(history))+'\n')
        (folder/'worker_result.json').write_text(json.dumps(result, indent=2)+'\n')
        heartbeat.close()


def execute(folder, *, wire_factory=HoldWire, worker_function=worker,
            profile='both_arms_fixed_measured_pose', pose_windows=None):
    pose_windows = pose_windows or {}
    folder.mkdir(parents=True, exist_ok=False)
    lock = open('/tmp/svtrobo-arm-microtrial.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    base_lock = (Path.home()/'.local/state/svtrobo/base.lock').open('a')
    fcntl.flock(base_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    result = {'profile': profile, 'enabled_on_boot': False, 'start_pose_windows_rad': pose_windows,
              'started_at': time.strftime('%Y-%m-%d %H:%M:%S %z'), 'disabled_confirmed': False,
              'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
              'source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'shared_source_sha256': hashlib.sha256(Path(common.__file__).read_bytes()).hexdigest(),
              'controller_source_sha256': hashlib.sha256(
                  Path(worker_function.__code__.co_filename).read_bytes()).hexdigest()}
    wire, proc, originals = wire_factory(), None, {}
    try:
        joystick = common.StopInput()
        joystick.close()
        baseline = common.preflight(wire, pose_windows=pose_windows)
        common.require(all(abs(q) < pose_windows.get(k, .20 if int(k[-1]) <= 4 else .35)
                           for k, q in baseline.items()),
                       'Arms outside confirmed hanging-pose window')
        for bus, m in JOINTS:
            count = wire.parameter(bus, m, 9)
            common.require(count in (0, common.MOTOR_TIMEOUT_COUNTS), f'Unexpected watchdog: {bus}:{m}')
            originals[f'{bus}:{m}'] = count
        result.update(baseline_rad=baseline, encoding_limits=wire.limits, original_watchdogs=originals)
        (folder/'before.json').write_text(json.dumps(result, indent=2)+'\n')
        wire.allow_commands = True
        for bus, m in JOINTS:
            wire.timeout(bus, m, common.MOTOR_TIMEOUT_COUNTS)
        limits = dict(wire.limits)
        wire.close()
        receiver, sender = multiprocessing.Pipe(duplex=False)
        proc = multiprocessing.get_context('fork').Process(target=worker_function,
                   args=(baseline, limits, folder, sender))
        proc.start()
        sender.close()
        wire = wire_factory()
        wire.limits, wire.allow_commands = limits, True
        last_ping = time.monotonic()
        seen, interrupted = False, False

        def stop(*_):
            nonlocal interrupted
            interrupted = True

        handlers = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
        try:
            while proc.is_alive():
                if receiver.poll(.02):
                    try:
                        last_ping, = struct.unpack('d', receiver.recv_bytes())
                        seen = True
                    except EOFError:
                        break
                operator_stop = interrupted or (folder/'STOP').exists()
                if operator_stop or time.monotonic()-last_ping > (.25 if seen else 2.):
                    result['guardian_stop'] = 'Operator stop' if operator_stop else 'Heartbeat loss'
                    proc.kill()  # Stop the writer before any parent disable command.
                    break
            proc.join(1.)
            if proc.is_alive():
                proc.kill()
                proc.join(1.)
        finally:
            for s, handler in handlers.items():
                signal.signal(s, handler)
            receiver.close()
        result['child_exitcode'] = proc.exitcode
        if (folder/'worker_result.json').exists():
            result['worker'] = json.loads((folder/'worker_result.json').read_text())
    except BaseException as e:
        result['error'] = str(e)
    finally:
        if proc and proc.is_alive():
            proc.kill()
            proc.join(1.)
        if originals:
            try:
                if not wire.sockets:
                    wire = wire_factory()
                wire.allow_commands = True
                result['final_states'] = disable_all(wire)
                result['disabled_confirmed'] = True
                for key, count in originals.items():
                    bus, m = key.split(':')
                    wire.timeout(bus, int(m), count)
                result['restored_watchdogs'] = originals
            except BaseException as e:
                result['cleanup_error'] = str(e)
        wire.close()
        write_live({'online': False, 'host_timestamp_ns': time.time_ns(),
                    'disabled_confirmed': result['disabled_confirmed'],
                    'stop_reason': result.get('error', result.get('guardian_stop',
                         result.get('worker', {}).get('stop_reason')))})
        lock.close()
        base_lock.close()
        (folder/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k: v for k, v in result.items() if k not in
                    ('worker', 'baseline_rad', 'encoding_limits', 'final_states')}, indent=2), flush=True)
    normal_stop = (result.get('guardian_stop') == 'Operator stop' or
                   result.get('worker', {}).get('stop_reason') in ('F710 B stop', 'Operator/process stop'))
    return 0 if result['disabled_confirmed'] and normal_stop and 'cleanup_error' not in result else 2


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    if a.execute:
        common.require(a.output is not None, 'Execution requires a new output directory')
        return execute(a.output)
    print(json.dumps({'read_only': True, 'profile': 'both_arms_fixed_measured_pose',
                     'joints': 14, 'kp': KP, 'kd': KD, 'gain_ramp_s': 4.,
                     'drift_limit_deg': 2., 'speed_limit_rad_s': .20, 'torque_limit_Nm': .60,
                     'live_state': str(STATE), 'stop': 'F710 B, STOP file, or stop service',
                     'trajectory': None, 'automatic_boot_enable': False}, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
