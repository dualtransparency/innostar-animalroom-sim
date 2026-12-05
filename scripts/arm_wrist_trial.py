#!/usr/bin/env python3
"""Attended right J5/J6 coordinated trial, J7 held at its measured angle.

Fixed profile: +6/+4 degrees together, hold, return; default only prints a plan.
No shoulder/elbow/hand actuation. This is not general MoveIt/Cartesian control.
"""
import argparse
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

import arm_microtrial as single

BUS = 'can1'
AMPLITUDES = {5: math.radians(6), 6: math.radians(4), 7: 0.}
KP, KD = 15., 1.5
DURATION = 22.


def blend(t):
    if t < 2.:
        return 0.
    if t < 10.:
        x = (t-2.)/8.
    elif t < 12.:
        return 1.
    elif t < 20.:
        x = (20.-t)/8.
    else:
        return 0.
    return 10*x**3-15*x**4+6*x**5


def goals(t, baseline):
    return {m: baseline[f'{BUS}:{m}']+a*blend(t) for m, a in AMPLITUDES.items()}


class WristWire(single.Wire):
    def __init__(self):
        super().__init__(BUS)
        self.origins = {}

    def send(self, bus, cid, data, *, kind):
        if kind == 'query':
            return super().send(bus, cid, data, kind=kind)
        single.require(self.allow_commands and bus == BUS and len(data) == 8,
                       'Wrist writes locked or wrong bus/frame')
        if kind == 'timeout':
            single.require(cid == 0x7ff and data[0] in AMPLITUDES
                           and data[1:4] == bytes((0, 0x55, 9))
                           and struct.unpack('<I', data[4:])[0] in (0, single.MOTOR_TIMEOUT_COUNTS),
                           'Only selected wrist watchdog RAM settings are writable')
        else:
            single.require(cid in AMPLITUDES, 'Only J5/J6/J7 may receive commands')
            if kind == 'special':
                single.require(data[:7] == b'\xff'*7 and data[7] in (0xfc, 0xfd),
                               'Only enable/disable; no reset/zero')
            elif kind == 'mit':
                single.require(cid in self.origins, 'Missing measured wrist origin')
                pm, vm, tm = self.limits[f'{BUS}:{cid}']
                p = (data[0] << 8) | data[1]
                v = (data[2] << 4) | (data[3] >> 4)
                k = ((data[3] & 15) << 8) | data[4]
                d = (data[5] << 4) | (data[6] >> 4)
                tau = ((data[6] & 15) << 8) | data[7]
                low = single.uint(self.origins[cid], -pm, pm, 16)
                high = single.uint(self.origins[cid]+AMPLITUDES[cid], -pm, pm, 16)
                single.require(low <= p <= high and 0 <= k <= single.uint(KP, 0, 500, 12)
                               and d == single.uint(KD, 0, 5, 12)
                               and v == single.uint(0, -vm, vm, 12)
                               and tau == single.uint(0, -tm, tm, 12),
                               'Wrist command exceeds fixed profile')
            else:
                raise RuntimeError('Unknown wrist command')
        single.require(self.sockets[bus].send(struct.pack('=IBB2x64s', cid, 8, 1, data)) == 72,
                       'Short CAN send')

    def special(self, motor, code):
        self.send(BUS, motor, b'\xff'*7+bytes((code,)), kind='special')

    def timeout(self, motor, counts):
        self.send(BUS, 0x7ff, bytes((motor, 0, 0x55, 9))+struct.pack('<I', counts), kind='timeout')
        single.require(self.parameter(BUS, motor, 9) == counts, 'Watchdog readback mismatch')

    def command(self, motor, q, kp):
        self.send(BUS, motor, single.mit(q, kp, KD, self.limits[f'{BUS}:{motor}']), kind='mit')


def check(wire, baseline, desired, enabled):
    now = time.monotonic()
    single.require(set(wire.states) == set(baseline) and len(baseline) == 14, 'Missing arm feedback')
    for key, s in wire.states.items():
        single.require(0 <= now-s['time'] <= .15, f'Stale feedback: {key}')
        bus, motor = key.split(':')
        motor = int(motor)
        selected = bus == BUS and motor in AMPLITUDES
        expected = 1 if selected and enabled else 0
        single.require(s['status_nibble'] == expected, f'Unexpected status: {key}={s["status_nibble"]}')
        single.require(all(math.isfinite(s[k]) for k in ('position_rad', 'velocity_rad_s',
                       'reported_torque_Nm', 'mos_temperature_C', 'rotor_temperature_C')),
                       f'Nonfinite feedback: {key}')
        single.require(max(s['mos_temperature_C'], s['rotor_temperature_C']) < 50,
                       f'Temperature too high: {key}')
        if selected:
            excursion = AMPLITUDES[motor]+math.radians(2)
            single.require(abs(s['position_rad']-baseline[key]) <= excursion, f'Excursion: {key}')
            single.require(abs(s['position_rad']-desired[motor]) <= math.radians(3), f'Tracking: {key}')
            single.require(abs(s['velocity_rad_s']) <= .20, f'Speed: {key}')
            single.require(abs(s['reported_torque_Nm']) <= .60, f'Torque: {key}')
        else:
            single.require(abs(s['position_rad']-baseline[key]) <= math.radians(1), f'Uncommanded drift: {key}')
            single.require(abs(s['velocity_rad_s']) <= .05, f'Uncommanded speed: {key}')


def check_output_encoders(wire, baseline, output_origins):
    now = time.monotonic()
    for m in AMPLITUDES:
        value, stamp = wire.params.get((BUS, m, 81), (math.nan, -1.))
        single.require(math.isfinite(value) and 0 <= now-stamp <= .5,
                       f'Output encoder stale/missing: J{m}')
        delta = value-output_origins[m]
        # Compare samples up to 0.5 s apart at the small planned speed.
        feedback_delta = wire.states[f'{BUS}:{m}']['position_rad']-baseline[f'{BUS}:{m}']
        single.require(abs(delta-feedback_delta) <= math.radians(1), f'Output encoder mismatch: J{m}')
        single.require(abs(delta) <= AMPLITUDES[m]+math.radians(2), f'Output encoder excursion: J{m}')


def disable_all(wire):
    started = time.monotonic()
    while time.monotonic()-started < 1.2:
        for m in AMPLITUDES:
            wire.special(m, 0xfd)
            wire.query(BUS, m)
        wire.receive(.015, detect_writers=False)
        states = {m: wire.states.get(f'{BUS}:{m}') for m in AMPLITUDES}
        if all(s and s['time'] >= started and s['status_nibble'] == 0 for s in states.values()):
            return states
        time.sleep(.01)
    raise RuntimeError('Wrist disable NOT confirmed; use physical emergency stop')


def worker(baseline, limits, output_origins, folder, heartbeat):
    result = {'completed': False, 'stop_reason': None}
    wire = joystick = None
    parent = os.getppid()
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        wire = WristWire()
        wire.limits, wire.allow_commands = limits, True
        wire.origins = {m: baseline[f'{BUS}:{m}'] for m in AMPLITUDES}
        joystick = single.StopInput()
        start = last = time.monotonic()
        next_output = 0.
        phase = 'preload'
        with (folder/'samples.jsonl').open('w', buffering=1) as log:
            while time.monotonic()-start < DURATION:
                now = time.monotonic()
                heartbeat.send_bytes(struct.pack('d', now))
                single.require(not stopped and os.getppid() == parent and not (folder/'STOP').exists(),
                               'Operator/process stop')
                joystick.poll()
                single.require(now-last < .12, 'Control loop scheduling gap')
                last = now
                t = now-start
                desired = goals(t, baseline)
                wire.refresh()
                if now >= next_output:
                    for m in AMPLITUDES:
                        wire.query(BUS, m, 81)
                    next_output = now+.1
                wire.receive(.003)
                if phase == 'preload':
                    if len(wire.states) < 14:
                        single.require(t < .12, 'Initial feedback missing')
                        time.sleep(.01)
                        continue
                    check(wire, baseline, wire.origins, False)
                    for m, q in wire.origins.items():
                        wire.command(m, q, 0.)
                    if t > .20:
                        check_output_encoders(wire, baseline, output_origins)
                        for m, q in wire.origins.items():
                            wire.special(m, 0xfc)
                            wire.command(m, q, 0.)
                        phase, enabled_at = 'enable', now
                elif phase == 'enable':
                    single.require(now-enabled_at < .20, 'Enable acknowledgement timeout')
                    for m in AMPLITUDES:
                        single.require(wire.states[f'{BUS}:{m}']['status_nibble'] in (0, 1), f'Enable fault: J{m}')
                    if all(wire.states[f'{BUS}:{m}']['status_nibble'] == 1 and
                           wire.states[f'{BUS}:{m}']['time'] >= enabled_at for m in AMPLITUDES):
                        phase = 'run'
                    for m, q in wire.origins.items():
                        wire.command(m, q, 0.)
                else:
                    check(wire, baseline, desired, True)
                    check_output_encoders(wire, baseline, output_origins)
                    gain = KP*min(max(t-.4, 0.), 1.)
                    for m, q in desired.items():
                        wire.command(m, q, gain)
                    log.write(json.dumps({'t': t, 'commands_rad': desired, 'states': wire.states,
                        'output_encoders': {m: wire.params[(BUS, m, 81)] for m in AMPLITUDES}},
                        allow_nan=False)+'\n')
                remaining = .02-(time.monotonic()-now)
                if remaining > 0:
                    time.sleep(remaining)
            result['completed'] = True
    except BaseException as e:
        result['stop_reason'] = str(e)
        if wire:
            result['abort_feedback'] = dict(wire.states)
    finally:
        if wire:
            try:
                result['disabled_states'] = disable_all(wire)
            except BaseException as e:
                result['disable_error'], result['completed'] = str(e), False
            wire.close()
        if joystick:
            joystick.close()
        (folder/'worker_result.json').write_text(json.dumps(result, indent=2)+'\n')
        heartbeat.close()


def analyze(folder, baseline, output_origins):
    rows = [json.loads(l) for l in (folder/'samples.jsonl').read_text().splitlines()]
    single.require(bool(rows), 'No trajectory samples')
    report = {}
    for m, amp in AMPLITUDES.items():
        key = f'{BUS}:{m}'
        qs = [math.degrees(r['states'][key]['position_rad']-baseline[key]) for r in rows]
        outputs = [math.degrees(r['output_encoders'][str(m)][0]-output_origins[m]) for r in rows]
        endpoints = []
        for t, offset in ((11., amp), (21.5, 0.)):
            r = min(rows, key=lambda r: abs(r['t']-t))
            error = abs(r['states'][key]['position_rad']-baseline[key]-offset)
            endpoints.append({'requested_t': t, 'sample_t': r['t'], 'error_deg': math.degrees(error),
                              'accepted': abs(r['t']-t) < .1 and error < math.radians(1)})
        report[m] = {'feedback_range_deg': [min(qs), max(qs)],
                     'output_encoder_range_deg': [min(outputs), max(outputs)], 'endpoints': endpoints,
                     'peak_speed_rad_s': max(abs(r['states'][key]['velocity_rad_s']) for r in rows),
                     'peak_torque_Nm': max(abs(r['states'][key]['reported_torque_Nm']) for r in rows)}
    return {'joints': report, 'tracking_accepted': all(e['accepted'] for s in report.values() for e in s['endpoints'])}


def execute(folder):
    folder.mkdir(parents=True, exist_ok=False)
    lock = open('/tmp/svtrobo-arm-microtrial.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    base_lock = (Path.home()/'.local/state/svtrobo/base.lock').open('a')
    fcntl.flock(base_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    result = {'profile': 'right_J5_plus6_J6_plus4_J7_hold', 'kp': KP, 'kd': KD,
              'completed': False, 'disabled_confirmed': False,
              'started_at': time.strftime('%Y-%m-%d %H:%M:%S %z'),
              'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
              'source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'shared_source_sha256': hashlib.sha256(Path(single.__file__).read_bytes()).hexdigest()}
    wire, proc, originals = WristWire(), None, {}
    try:
        joystick = single.StopInput()
        joystick.close()
        baseline = single.preflight(wire)
        single.require(all(abs(baseline[f'{BUS}:{m}']) < .35 for m in (6, 7)),
                       'Wrist pose outside this commissioning profile')
        output_origins = {}
        for m in AMPLITUDES:
            originals[m] = wire.parameter(BUS, m, 9)
            single.require(originals[m] in (0, single.MOTOR_TIMEOUT_COUNTS), 'Unexpected watchdog setting')
            single.require(wire.parameter(BUS, m, 20) == 10., 'Unexpected wrist gear setting')
            output_origins[m] = wire.parameter(BUS, m, 81)
            single.require(abs(output_origins[m]-baseline[f'{BUS}:{m}']) < .02, 'Output/feedback angle mismatch')
        result.update(baseline_rad=baseline, output_origins=output_origins, encoding_limits=wire.limits)
        (folder/'before.json').write_text(json.dumps(result, indent=2)+'\n')
        wire.allow_commands = True
        for m in AMPLITUDES:
            wire.timeout(m, single.MOTOR_TIMEOUT_COUNTS)
        limits = dict(wire.limits)
        wire.close()
        receiver, sender = multiprocessing.Pipe(duplex=False)
        proc = multiprocessing.get_context('fork').Process(target=worker,
                    args=(baseline, limits, output_origins, folder, sender))
        proc.start()
        sender.close()
        wire = WristWire()
        wire.limits, wire.allow_commands = limits, True
        start = last_ping = time.monotonic()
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
                now = time.monotonic()
                if (interrupted or (folder/'STOP').exists() or now-start > DURATION+4
                        or now-last_ping > (.25 if seen else 2.)):
                    result['guardian_stop'] = 'Interrupt/deadline/heartbeat loss'
                    proc.kill()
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
            w = json.loads((folder/'worker_result.json').read_text())
            result['worker'], result['stop_reason'] = w, w['stop_reason']
            result['completed'] = w['completed'] and proc.exitcode == 0 and 'guardian_stop' not in result
            if (folder/'samples.jsonl').exists():
                result['tracking'] = analyze(folder, baseline, output_origins)
    except BaseException as e:
        result['error'] = str(e)
    finally:
        if proc and proc.is_alive():
            proc.kill()
            proc.join(1.)
        if originals:
            try:
                if not wire.sockets:
                    wire = WristWire()
                    wire.limits = result['encoding_limits']
                wire.allow_commands = True
                result['final_states'] = disable_all(wire)
                result['disabled_confirmed'] = True
                for m, counts in originals.items():
                    if counts in (0, single.MOTOR_TIMEOUT_COUNTS):
                        wire.timeout(m, counts)
                result['restored_watchdogs'] = originals
            except BaseException as e:
                result['cleanup_error'], result['completed'] = str(e), False
        wire.close()
        lock.close()
        base_lock.close()
        (folder/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k: v for k, v in result.items() if k not in
                     ('worker', 'baseline_rad', 'encoding_limits', 'final_states')}, indent=2), flush=True)
    return 0 if (result['completed'] and result['disabled_confirmed'] and
                 result.get('tracking', {}).get('tracking_accepted')) else 2


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    if a.execute:
        single.require(a.output is not None, '--execute requires a new output directory')
        return execute(a.output)
    single.plan('right', math.radians(2))  # Existing boot/freshness check, no actuator access.
    report = {'read_only': True, 'bus': BUS, 'duration_s': DURATION,
              'relative_goals_deg': {m: math.degrees(v) for m, v in AMPLITUDES.items()},
              'sequence': '2s enable/ramp; 8s coordinated outward; 2s hold; 8s return; 2s hold',
              'other_arm_and_hand_commands': False,
              'note': 'Requires unloaded hanging arms and physical clearance; no model calibration claim.'}
    if a.output:
        a.output.parent.mkdir(parents=True, exist_ok=True)
        a.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
