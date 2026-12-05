#!/usr/bin/env python3
"""Bounded, attended J5 commissioning; default is a read-only plan.

This is NOT a general arm controller or a calibrated Cartesian planner. Only one
forearm-roll motor may be enabled. No O6, homing, zeroing or flash-save frames.
Execute only with both unloaded arms hanging freely and base/lift stopped.
"""
import argparse
import fcntl
import hashlib
import json
import math
import multiprocessing
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import time

from inspect_upper_body import decode_arm

BUSES = {'left': 'can0', 'right': 'can1'}
MOTOR = 5
MAX_AMPLITUDE = math.radians(2)
EXCURSION = math.radians(4)
MAX_SPEED = .20
MAX_TORQUE = .60
MAX_OTHER_DRIFT = math.radians(1)
FEEDBACK_TIMEOUT = .15
HOST_TIMEOUT = .25
MOTOR_TIMEOUT_COUNTS = 10000  # 50 us/count, 0.5 s; RAM only, restored disabled.
KP, KD = 15., 1.5  # J5 commissioning; 5/.7 and 10/1 under-tracked small reversals.
RIDS = (9, 10, 20, 21, 22, 23, 80, 81)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def uint(value, lo, hi, bits):
    require(math.isfinite(value) and lo <= value <= hi, 'Out-of-range MIT field')
    return int((value - lo) * ((1 << bits) - 1) / (hi - lo))


def mit(q, kp, kd, limits):
    """Same field encoding as local openarm_can, with rejection not clipping."""
    pm, vm, tm = limits
    p, v, k, d, t = (uint(q, -pm, pm, 16), uint(0., -vm, vm, 12),
                     uint(kp, 0., 500., 12), uint(kd, 0., 5., 12),
                     uint(0., -tm, tm, 12))
    return bytes((p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (k >> 8),
                  k & 255, d >> 4, ((d & 15) << 4) | (t >> 8), t & 255))


def waypoint(t, amplitude):
    """Two 4-second quintic out/return motions, positive then negative."""
    require(math.isfinite(amplitude) and 0 < amplitude <= MAX_AMPLITUDE,
            'Amplitude must be >0 and <=2 degrees')
    points = (0., amplitude, 0., -amplitude, 0.)
    segment = min(int(max(t, 0.) / 4.), 3)
    x = min(max((t - 4. * segment) / 4., 0.), 1.)
    blend = 10*x**3 - 15*x**4 + 6*x**5
    return points[segment] + (points[segment + 1] - points[segment])*blend


def check_state(states, baseline, target, now, enabled, expected_q):
    require(set(states) == set(baseline) and len(states) == 14, 'Missing arm feedback')
    for key, s in states.items():
        require(0 <= now - s['time'] <= FEEDBACK_TIMEOUT, f'Stale feedback: {key}')
        fields = ('position_rad', 'velocity_rad_s', 'reported_torque_Nm',
                  'mos_temperature_C', 'rotor_temperature_C')
        require(all(math.isfinite(s[k]) for k in fields), f'Nonfinite feedback: {key}')
        require(s['status_nibble'] == (1 if key == target and enabled else 0),
                f'Unexpected enable/fault status: {key}={s["status_nibble"]}')
        require(max(s['mos_temperature_C'], s['rotor_temperature_C']) < 50,
                f'Temperature too high: {key}')
        q = s['position_rad']
        if key == target:
            require(abs(q - baseline[key]) <= EXCURSION, 'J5 excursion limit')
            require(abs(q - expected_q) <= math.radians(3), 'J5 tracking error')
            require(abs(s['velocity_rad_s']) <= MAX_SPEED, 'J5 speed limit')
            require(abs(s['reported_torque_Nm']) <= MAX_TORQUE, 'J5 torque limit')
        else:
            require(abs(q - baseline[key]) <= MAX_OTHER_DRIFT,
                    f'Uncommanded joint moved: {key}')
            require(abs(s['velocity_rad_s']) <= .05, f'Uncommanded joint moving: {key}')


class Wire:
    def __init__(self, target_bus):
        self.target_bus = target_bus
        self.sockets, self.states, self.params = {}, {}, {}
        self.limits = {}
        self.allow_commands = False
        self.motion_center = None
        try:
            for bus in BUSES.values():
                path = Path('/sys/class/net', bus)
                require(path.resolve().parent.parent.name == '1-4.4.1:1.0'
                        and int((path/'dev_id').read_text(), 0) == int(bus[-1]),
                        f'USB identity mismatch: {bus}')
                s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.sockets[bus] = s
                s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
                s.setsockopt(socket.SOL_SOCKET, 35, 1)  # SO_TIMESTAMPNS on this Linux host
                s.bind((bus,))
                s.setblocking(False)
        except BaseException:
            self.close()
            raise

    def close(self):
        for s in self.sockets.values():
            s.close()
        self.sockets.clear()

    def send(self, bus, cid, data, *, kind):
        require(bus in self.sockets and len(data) == 8, 'Invalid CAN destination/frame')
        if kind == 'query':
            require(cid == 0x7ff and 1 <= data[0] <= 7 and data[1] == 0
                    and data[4:] == bytes(4)
                    and ((data[2:4] == bytes((0xcc, 0)))
                         or (data[2] == 0x33 and data[3] in RIDS)), 'Invalid read query')
        else:
            require(self.allow_commands and bus == self.target_bus, 'Writes are locked')
            if kind == 'timeout':
                require(cid == 0x7ff and data[:4] == bytes((MOTOR, 0, 0x55, 9))
                        and struct.unpack('<I', data[4:])[0] in (0, MOTOR_TIMEOUT_COUNTS),
                        'Only temporary watchdog configuration is permitted')
            elif kind == 'special':
                require(cid == MOTOR and data[:7] == b'\xff'*7
                        and data[7] in (0xfc, 0xfd), 'Only J5 enable/disable permitted')
            elif kind == 'mit':
                require(cid == MOTOR and data[:7] != b'\xff'*7, 'Invalid J5 MIT frame')
                p = (data[0] << 8) | data[1]
                v = (data[2] << 4) | (data[3] >> 4)
                k = ((data[3] & 15) << 8) | data[4]
                d = (data[5] << 4) | (data[6] >> 4)
                t = ((data[6] & 15) << 8) | data[7]
                require(self.motion_center is not None, 'Missing measured motion origin')
                pm, vm, tm = self.limits[f'{bus}:{MOTOR}']
                require(uint(self.motion_center-MAX_AMPLITUDE, -pm, pm, 16) <= p <=
                        uint(self.motion_center+MAX_AMPLITUDE, -pm, pm, 16)
                        and v == uint(0, -vm, vm, 12) and t == uint(0, -tm, tm, 12)
                        and 0 <= k <= uint(KP, 0, 500, 12) and d == uint(KD, 0, 5, 12),
                        'J5 command exceeds fixed position/gain/zero-feedforward envelope')
            else:
                raise RuntimeError('Unknown write type')
        frame = struct.pack('=IBB2x64s', cid, 8, 1, data)
        require(self.sockets[bus].send(frame) == 72, 'Short CAN send')

    def query(self, bus, motor, rid=None):
        self.send(bus, 0x7ff, bytes((motor, 0, 0xcc if rid is None else 0x33,
                                  0 if rid is None else rid, 0, 0, 0, 0)), kind='query')

    def refresh(self):
        for bus in self.sockets:
            for motor in range(1, 8):
                self.query(bus, motor)

    def receive(self, wait=.002, detect_writers=True):
        ready = select.select(list(self.sockets.values()), [], [], wait)[0]
        for bus, s in self.sockets.items():
            if s not in ready:
                continue
            for _ in range(512):
                try:
                    f, anc, _, _ = s.recvmsg(72, 128)
                except BlockingIOError:
                    break
                stamps = [struct.unpack('ll', value[:16]) for level, kind, value in anc
                          if level == socket.SOL_SOCKET and kind == 35]
                require(len(stamps) == 1, 'Missing kernel CAN receive timestamp')
                sec, ns = stamps[0]
                age = (time.time_ns() - (sec*1_000_000_000 + ns))/1e9
                require(age >= -.001, 'CAN receive clock discontinuity')
                received = time.monotonic() - max(age, 0.)
                cid, n = struct.unpack_from('=IB', f)
                d = f[8:8+n]
                if detect_writers and (1 <= cid <= 7 or
                        (cid == 0x7ff and len(d) == 8 and d[2] not in (0x33, 0xcc))):
                    raise RuntimeError(f'Another arm command writer on {bus}: {cid:x}/{d.hex()}')
                if not (0x11 <= cid <= 0x17 and len(d) == 8):
                    continue
                m, key = cid - 0x10, f'{bus}:{cid - 0x10}'
                if d[:3] in (bytes((m, 0, 0x33)), bytes((m, 0, 0x55))):
                    if d[2] == 0x33 and d[3] in RIDS:
                        rid = d[3]
                        value = struct.unpack('<I' if rid in (9, 10) else '<f', d[4:])[0]
                        self.params[(bus, m, rid)] = (value, received)
                    continue
                elif (d[0] & 15) == m and key in self.limits:
                    self.states[key] = {**decode_arm(d, self.limits[key]), 'time': received}

    def parameter(self, bus, m, rid):
        sent = time.monotonic()
        self.query(bus, m, rid)
        end = sent + .35
        while time.monotonic() < end:
            self.receive(.005)
            v = self.params.get((bus, m, rid))
            if v and v[1] >= sent:
                return v[0]
        raise RuntimeError(f'Parameter read timeout: {bus}/{m}/{rid}')

    def special(self, code):
        self.send(self.target_bus, MOTOR, b'\xff'*7 + bytes((code,)), kind='special')

    def timeout(self, counts):
        self.send(self.target_bus, 0x7ff, bytes((MOTOR, 0, 0x55, 9)) +
                  struct.pack('<I', counts), kind='timeout')
        require(self.parameter(self.target_bus, MOTOR, 9) == counts,
                'Watchdog readback mismatch')


class StopInput:
    """F710 D-mode B is stop-only; it never starts/enables an arm."""
    def __init__(self):
        path = Path('/dev/input/svtrobo-f710').resolve()
        device = Path('/sys/class/input', path.name, 'device/id')
        require((device/'vendor').read_text().strip() == '046d' and
                (device/'product').read_text().strip() == 'c219', 'F710 must be in D mode')
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.axes, self.buttons = {}, {}
        self.poll()
        require(all(i in self.axes and abs(self.axes[i]) < 4000 for i in range(4))
                and len(self.buttons) >= 10 and not any(self.buttons.values()),
                'F710 input not neutral/initialized')

    def poll(self):
        for _ in range(128):
            try:
                raw = os.read(self.fd, 8)
            except BlockingIOError:
                break
            require(len(raw) == 8, 'F710 disconnected')
            _, value, kind, number = struct.unpack('IhBB', raw)
            kind &= 0x7f
            if kind == 1:
                self.buttons[number] = value
            elif kind == 2:
                self.axes[number] = value
        require(not self.buttons.get(2, 0), 'F710 B stop')

    def close(self):
        os.close(self.fd)


def preflight(wire, pose_windows=None, coordinated_check=None):
    pose_windows = pose_windows or {}
    if coordinated_check is None:
        for service in ('svtrobo-base.service', 'svtrobo-upper-body-telemetry.service'):
            result = subprocess.run(['systemctl', 'show', service, '-p', 'ActiveState', '--value'],
                                    text=True, capture_output=True, check=True)
            require(result.stdout.strip() == 'inactive', f'Stop {service} before execute')
    else:
        # Only the coordinated controller uses this path: it owns the query
        # lock and verifies a fresh F710 session plus stationary wheel feedback.
        coordinated_check()
    for bus in wire.sockets:
        for m in range(1, 8):
            if coordinated_check is not None:
                coordinated_check()
            require(wire.parameter(bus, m, 10) == 1, f'{bus} J{m} is not in MIT mode')
            limits = tuple(wire.parameter(bus, m, r) for r in (21, 22, 23))
            expected = (12.5, 45., 54.) if m < 3 else ((12.5, 10., 28.) if m < 5 else (12.5, 30., 10.))
            require(limits == expected, f'Unexpected motor encoding scales: {bus} J{m}: {limits}')
            wire.limits[f'{bus}:{m}'] = limits
    first, last = {}, {}
    end = time.monotonic() + 1.
    while time.monotonic() < end:
        if coordinated_check is not None:
            coordinated_check()
        wire.refresh()
        wire.receive(.015)
        for k, s in wire.states.items():
            first.setdefault(k, s['position_rad'])
            last[k] = s['position_rad']
            require(s['status_nibble'] == 0, f'Joint already enabled/faulted: {k}')
            require(abs(s['position_rad'] - first[k]) < .005, f'Joint not stationary: {k}')
        time.sleep(.025)
    require(len(last) == 14, 'Expected 14 responding arm motors')
    for k, q in last.items():
        if int(k.split(':')[1]) <= 4:
            require(abs(q) < pose_windows.get(k, .20),
                    f'Arm not near the confirmed pose window: {k}')
    target = f'{wire.target_bus}:{MOTOR}'
    check_state(wire.states, last, target, time.monotonic(), False, last[target])
    require(abs(last[target]) < 1.6, 'J5 outside conservative commissioning window')
    require(wire.parameter(wire.target_bus, MOTOR, 9) in (0, MOTOR_TIMEOUT_COUNTS),
            'Unexpected watchdog setting; inspect before modifying')
    return last


def disable_confirm(wire):
    """Retry stop then require a fresh disabled reply; never infer success from send."""
    target = f'{wire.target_bus}:{MOTOR}'
    started = time.monotonic()
    end = started + 1.2
    while time.monotonic() < end:
        wire.special(0xfd)
        wire.query(wire.target_bus, MOTOR)
        wire.receive(.02, detect_writers=False)
        s = wire.states.get(target)
        if s and s['time'] >= started and s['status_nibble'] == 0:
            return dict(s)
        time.sleep(.02)
    raise RuntimeError('J5 disable NOT confirmed; use the physical emergency stop')


def worker(bus, baseline, limits, amplitude, folder, heartbeat):
    wire, joystick = None, None
    parent = os.getppid()
    result = {'completed': False, 'stop_reason': None}
    target = f'{bus}:{MOTOR}'
    q0 = baseline[target]
    stopped = False

    def interrupt(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        wire = Wire(bus)
        wire.limits = limits
        wire.allow_commands = True
        wire.motion_center = q0
        joystick = StopInput()
        start = last = time.monotonic()
        phase = 'preload'
        with (folder/'samples.jsonl').open('w', buffering=1) as log:
            while time.monotonic() - start < 20.:
                now = time.monotonic()
                heartbeat.send_bytes(struct.pack('d', now))
                require(not stopped and os.getppid() == parent and not (folder/'STOP').exists(),
                        'Operator/process stop')
                joystick.poll()
                require(now-last < .12, 'Control loop scheduling gap')
                last = now
                t = now - start
                wire.refresh()
                wire.receive(.003)
                if phase == 'preload':
                    if len(wire.states) < 14:
                        require(t < .12, 'Initial feedback missing')
                        time.sleep(.01)
                        continue
                    check_state(wire.states, baseline, target, time.monotonic(), False, q0)
                    wire.send(bus, MOTOR, mit(q0, 0., KD, limits[target]), kind='mit')
                    if t > .20:
                        wire.special(0xfc)
                        wire.send(bus, MOTOR, mit(q0, 0., KD, limits[target]), kind='mit')
                        phase, enabled_at = 'enable', now
                elif phase == 'enable':
                    s = wire.states[target]
                    require(now-enabled_at < .20, 'Enable acknowledgement timeout')
                    if s['status_nibble'] == 1 and s['time'] >= enabled_at:
                        phase = 'run'
                    wire.send(bus, MOTOR, mit(q0, 0., KD, limits[target]), kind='mit')
                else:
                    offset = waypoint(t - 2., amplitude) if t >= 2. else 0.
                    q = q0 + offset
                    check_state(wire.states, baseline, target, time.monotonic(), True, q)
                    gain = KP * min(max((t - .4) / 1., 0.), 1.)
                    wire.send(bus, MOTOR, mit(q, gain, KD, limits[target]), kind='mit')
                    log.write(json.dumps({'t': t, 'command_rad': q, 'kp': gain,
                                          'states': wire.states}, allow_nan=False)+'\n')
                remaining = .02 - (time.monotonic() - now)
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
                result['disabled_state'] = disable_confirm(wire)
            except BaseException as e:
                result['disable_error'] = str(e)
                result['completed'] = False
            wire.close()
        if joystick:
            joystick.close()
        (folder/'worker_result.json').write_text(json.dumps(result, indent=2)+'\n')
        heartbeat.close()


def analyze_samples(folder, baseline, target, amplitude):
    rows = [json.loads(line) for line in (folder/'samples.jsonl').read_text().splitlines()]
    require(bool(rows), 'No trajectory samples')
    q0 = baseline[target]
    measurements = []
    for t, offset in ((6., amplitude), (10., 0.), (14., -amplitude), (19.8, 0.)):
        row = min(rows, key=lambda r: abs(r['t']-t))
        error = abs(row['states'][target]['position_rad']-(q0+offset))
        measurements.append({'requested_t_s': t, 'sample_t_s': row['t'],
                             'target_offset_deg': math.degrees(offset),
                             'measured_offset_deg': math.degrees(row['states'][target]['position_rad']-q0),
                             'error_deg': math.degrees(error),
                             'accepted': abs(row['t']-t) < .1 and error <= math.radians(.75)})
    offsets = [math.degrees(r['states'][target]['position_rad']-q0) for r in rows]
    return {'tracking_accepted': all(p['accepted'] for p in measurements),
            'waypoints': measurements, 'actual_offset_range_deg': [min(offsets), max(offsets)],
            'peak_speed_rad_s': max(abs(r['states'][target]['velocity_rad_s']) for r in rows),
            'peak_reported_torque_Nm': max(abs(r['states'][target]['reported_torque_Nm']) for r in rows),
            'largest_other_joint_drift_deg': max(abs(math.degrees(s['position_rad']-baseline[k]))
                 for r in rows for k, s in r['states'].items() if k != target)}


def execute(side, amplitude, folder):
    bus, target = BUSES[side], f'{BUSES[side]}:{MOTOR}'
    folder.mkdir(parents=True, exist_ok=False)
    lock = open('/tmp/svtrobo-arm-microtrial.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    base_lock = (Path.home()/'.local/state/svtrobo/base.lock').open('a')
    fcntl.flock(base_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    wire = Wire(bus)
    proc, original_timeout = None, None
    result = {'side': side, 'joint': MOTOR, 'amplitude_deg': math.degrees(amplitude),
              'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
              'started_at': time.strftime('%Y-%m-%d %H:%M:%S %z'),
              'source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'completed': False, 'disabled_confirmed': False, 'kp': KP, 'kd': KD,
              'scope': 'Native encoder J5 microtrial; not physical model calibration'}
    try:
        joystick = StopInput()
        joystick.close()
        baseline = preflight(wire)
        result['baseline_rad'] = baseline
        result['encoding_limits'] = wire.limits
        (folder/'before.json').write_text(json.dumps(result, indent=2)+'\n')
        original_timeout = wire.parameter(bus, MOTOR, 9)
        wire.allow_commands = True
        wire.timeout(MOTOR_TIMEOUT_COUNTS)
        result['temporary_watchdog_counts'] = MOTOR_TIMEOUT_COUNTS
        limits = dict(wire.limits)
        wire.close()
        receiver, sender = multiprocessing.Pipe(duplex=False)
        proc = multiprocessing.get_context('fork').Process(
            target=worker, args=(bus, baseline, limits, amplitude, folder, sender))
        proc.start()
        sender.close()
        wire = Wire(bus)
        wire.limits, wire.allow_commands = limits, True
        start = last_ping = time.monotonic()
        seen_ping, interrupted = False, False

        def stop(*_):
            nonlocal interrupted
            interrupted = True

        old_handlers = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
        try:
            while proc.is_alive():
                if receiver.poll(.02):
                    try:
                        last_ping = struct.unpack('d', receiver.recv_bytes())[0]
                        seen_ping = True
                    except EOFError:
                        break
                now = time.monotonic()
                if (interrupted or (folder/'STOP').exists() or now-start > 24.
                        or now-last_ping > (HOST_TIMEOUT if seen_ping else 2.)):
                    result['guardian_stop'] = 'Interrupt/deadline/heartbeat loss'
                    proc.kill()  # Kill writer BEFORE sending final stop frames.
                    break
            proc.join(1.)
            if proc.is_alive():
                proc.kill()
                proc.join(1.)
        finally:
            for s, handler in old_handlers.items():
                signal.signal(s, handler)
            receiver.close()
        result['child_exitcode'] = proc.exitcode
        if (folder/'worker_result.json').exists():
            result['worker'] = json.loads((folder/'worker_result.json').read_text())
            result['stop_reason'] = result['worker']['stop_reason']
            result['completed'] = (result['worker']['completed'] and proc.exitcode == 0
                                   and 'guardian_stop' not in result)
            if (folder/'samples.jsonl').exists():
                result['tracking'] = analyze_samples(folder, baseline, target, amplitude)
    except BaseException as e:
        result['error'] = str(e)
    finally:
        if proc and proc.is_alive():
            proc.kill()
            proc.join(1.)
        if original_timeout is not None:
            try:
                if not wire.sockets:
                    wire = Wire(bus)
                    wire.limits = result['encoding_limits']
                wire.allow_commands = True
                result['final_state'] = disable_confirm(wire)
                result['disabled_confirmed'] = True
                wire.timeout(original_timeout)
                result['watchdog_restored'] = original_timeout
            except BaseException as e:
                result['cleanup_error'] = str(e)
                result['completed'] = False
        wire.close()
        lock.close()
        base_lock.close()
        (folder/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k: v for k, v in result.items() if k not in
                      ('baseline_rad', 'encoding_limits', 'worker')}, indent=2), flush=True)
    return 0 if (result['completed'] and result['disabled_confirmed'] and
                 result.get('tracking', {}).get('tracking_accepted')) else 2


def plan(side, amplitude):
    snapshot = json.loads(Path('/run/svtrobo-telemetry/upper_body.json').read_text())
    now = time.monotonic_ns()
    require(snapshot.get('online') and snapshot['boot_id'] ==
            Path('/proc/sys/kernel/random/boot_id').read_text().strip() and
            0 <= now - snapshot['monotonic_ns'] < 500_000_000, 'Telemetry not fresh')
    q0 = snapshot['arms'][side][str(MOTOR)]['position_rad']
    points = [q0+waypoint(t, amplitude) for t in (0, 4, 8, 12, 16)]
    return {'read_only': True, 'side': side, 'bus': BUSES[side], 'motor_id': MOTOR,
            'native_encoder_waypoints_rad': points,
            'segment_duration_s': 4., 'planned_peak_speed_rad_s': 1.875*amplitude/4.,
            'planned_peak_accel_rad_s2': (10/math.sqrt(3))*amplitude/16.,
            'actuator_count': 1, 'hand_commands': False, 'home_or_zero_commands': False,
            'required': 'Both unloaded arms down, 10cm clearance, base/lift stopped, attended.',
            'note': 'Encoder-relative motion; model signs/zeros remain uncalibrated.'}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--side', choices=BUSES, default='right')
    p.add_argument('--amplitude-deg', type=float, default=2.)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    require(math.isfinite(a.amplitude_deg) and 0 < a.amplitude_deg <= 2.,
            '--amplitude-deg must be in (0, 2]')
    amplitude = math.radians(a.amplitude_deg)
    if a.execute:
        require(a.output is not None, '--execute requires a new --output directory')
        return execute(a.side, amplitude, a.output)
    result = plan(a.side, amplitude)
    if a.output:
        a.output.parent.mkdir(parents=True, exist_ok=True)
        a.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
