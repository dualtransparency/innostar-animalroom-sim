#!/usr/bin/env python3
"""Bounded steering-zero candidate capture, using parameter reads only.

This tool never enables/disables a motor, writes a target, sets a hardware zero,
edits params.yaml or starts/stops a service. It requires the control services to
be stopped. Service state alone does NOT prove motor disable or wheel alignment;
the operator/root workflow must establish those separately before capture.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import statistics
import struct
import subprocess
import tempfile
import time

import yaml


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PARAMS = ROOT / 'src/svtrobo_swerve/config/params.yaml'
BOOT_FILE = Path('/proc/sys/kernel/random/boot_id')
SERVICES = ('svtrobo-base.service', 'svtrobo-social.service')
MOTORS = {'fl_motor_start_angle': 0x65, 'fr_motor_start_angle': 0x66,
          'rl_motor_start_angle': 0x67, 'rr_motor_start_angle': 0x68}
PAIRS = {'front': tuple(MOTORS)[:2], 'rear': tuple(MOTORS)[2:], 'all': tuple(MOTORS)}
EFF, RTR, ERR = 0x80000000, 0x40000000, 0x20000000
FRAME = struct.Struct('=IB3x8s')
STAMP = struct.Struct('@ll')
SO_TIMESTAMPNS = getattr(socket, 'SO_TIMESTAMPNS', 35)
HOST = 0xFF
INDEX = 0x7019
SPAN_LIMIT_RAD = .003
MIN_SAMPLES = 20
READ_TIMEOUT_S = .06


def finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError(name + ' must be finite numeric data')
    return float(value)


def load_parameters(path):
    raw = Path(path).read_bytes()
    robot = yaml.safe_load(raw)['/**']['ros__parameters']['robot']
    zeros = {name: finite(robot[name], name) for name in MOTORS}
    return zeros, hashlib.sha256(raw).hexdigest()


def require_stopped_services(run=subprocess.run):
    result = run(['systemctl', 'show', *SERVICES, '-p', 'Id', '-p', 'ActiveState',
                  '-p', 'SubState', '-p', 'MainPID', '-p', 'ControlPID', '-p', 'LoadState'],
                 capture_output=True, text=True, timeout=3, check=True)
    records = {}
    for block in result.stdout.strip().split('\n\n'):
        row = dict(line.split('=', 1) for line in block.splitlines() if '=' in line)
        if row.get('Id'):
            records[row['Id']] = row
    if set(records) != set(SERVICES):
        raise ValueError('Cannot identify both stopped control services')
    for name, row in records.items():
        if (row.get('LoadState') != 'loaded' or row.get('ActiveState') != 'inactive'
                or row.get('SubState') != 'dead' or row.get('MainPID') != '0'
                or row.get('ControlPID') != '0'):
            raise ValueError('Control service is not fully stopped: ' + name)
    return records


def read_request(motor):
    if motor not in MOTORS.values():
        raise ValueError('Unexpected steering motor ID')
    # The only transmit-frame constructor in this module: type 17, read 0x7019.
    return FRAME.pack(EFF | (0x11 << 24) | (HOST << 8) | motor, 8,
                      struct.pack('<H', INDEX) + bytes(6))


def decode_reply(frame, ancillary, flags, motor, request_wall_ns, receive_wall_ns):
    if flags & (socket.MSG_DONTROUTE | socket.MSG_TRUNC | socket.MSG_CTRUNC):
        raise ValueError('echo_or_truncated_reply')
    if len(frame) != FRAME.size:
        raise ValueError('not_classic_can_frame')
    cid, length, data = FRAME.unpack(frame)
    if length != 8 or cid & (RTR | ERR) or not cid & EFF:
        raise ValueError('invalid_can_flags_or_length')
    if ((cid >> 24) & 31 != 0x11 or (cid >> 8) & 255 != motor or cid & 255 != HOST
            or data[:4] != struct.pack('<H', INDEX) + bytes(2)):
        raise ValueError('reply_identity_or_parameter_mismatch')
    stamps = [STAMP.unpack(value[:STAMP.size]) for level, kind, value in ancillary
              if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(value) >= STAMP.size]
    if len(stamps) != 1:
        raise ValueError('missing_or_ambiguous_kernel_timestamp')
    seconds, nanos = stamps[0]
    if seconds < 0 or not 0 <= nanos < 1_000_000_000:
        raise ValueError('invalid_kernel_timestamp')
    kernel_ns = seconds * 1_000_000_000 + nanos
    if not request_wall_ns <= kernel_ns <= receive_wall_ns:
        raise ValueError('reply_outside_current_request_window')
    value = struct.unpack_from('<f', data, 4)[0]
    finite(value, 'mechPos')
    return dict(raw_angle_rad=value, kernel_timestamp_ns=kernel_ns,
                can_id=hex(cid), raw_data_hex=data.hex())


def near_reference(value, reference):
    return reference + math.remainder(finite(value, 'position') - finite(reference, 'reference'),
                                      2 * math.pi)


def summarize_samples(samples, references, pair):
    names = PAIRS[pair]
    if len(samples) < MIN_SAMPLES:
        raise ValueError('Need at least 20 complete sample rounds')
    summary = {}
    for name in names:
        rows = [row['motors'][name] for row in samples]
        stamps = [row['kernel_timestamp_ns'] for row in rows]
        if any(not isinstance(t, int) or isinstance(t, bool) for t in stamps):
            raise ValueError('Invalid sample timestamp')
        if any(b <= a for a, b in zip(stamps, stamps[1:])):
            raise ValueError('Repeated or reversed source timestamp')
        values = [near_reference(row['raw_angle_rad'], references[name]) for row in rows]
        span = max(values) - min(values)
        mean = statistics.fmean(values)
        summary[name] = dict(motor_id=MOTORS[name], sample_count=len(rows),
            previous_zero_rad=references[name], mean_near_previous_zero_rad=mean,
            minimum_rad=min(values), maximum_rad=max(values), span_rad=span,
            standard_deviation_rad=statistics.pstdev(values),
            shift_from_previous_zero_rad=mean-references[name],
            stable=span <= SPAN_LIMIT_RAD,
            first_kernel_timestamp_ns=stamps[0], last_kernel_timestamp_ns=stamps[-1])
    return summary


def capture(*, pair, duration_s, params_path=DEFAULT_PARAMS, socket_factory=socket.socket,
            check_services=require_stopped_services, boot_reader=lambda: BOOT_FILE.read_text().strip(),
            clock=time.monotonic, wall_clock_ns=time.time_ns, sleep=time.sleep):
    if pair not in PAIRS:
        raise ValueError('Choose front, rear or all')
    duration_s = finite(duration_s, 'duration_s')
    if not 2 <= duration_s <= 5:
        raise ValueError('Capture duration must be between 2 and 5 seconds')
    references, source_sha = load_parameters(params_path)
    boot = boot_reader()
    if not isinstance(boot, str) or not boot.strip():
        raise ValueError('Missing boot identity')
    before_services = check_services()
    # Pre-open checks above are deliberately before socket_factory.
    sock = socket_factory(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    samples, rejects = [], Counter()
    started = clock()
    try:
        filters = b''.join(struct.pack('=II', EFF | (0x11 << 24) | (MOTORS[name] << 8) | HOST,
                                       EFF | RTR | 0x1F00FFFF) for name in PAIRS[pair])
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        sock.bind(('can2',))
        deadline = started + duration_s
        while clock() < deadline - READ_TIMEOUT_S * len(PAIRS[pair]):
            if boot_reader() != boot:
                raise ValueError('Boot changed during capture')
            sample = {'round': len(samples), 'motors': {}}
            for name in PAIRS[pair]:
                motor = MOTORS[name]
                sent_mono = clock()
                sent_wall = wall_clock_ns()
                request = read_request(motor)
                if sock.send(request) != len(request):
                    raise RuntimeError('Short read-request write')
                read_deadline = min(deadline, sent_mono + READ_TIMEOUT_S)
                while True:
                    remaining = read_deadline - clock()
                    if remaining <= 0:
                        # Fail immediately: do not re-request and confuse a late old response.
                        raise TimeoutError('No fresh mechPos reply from ' + name)
                    sock.settimeout(remaining)
                    try:
                        frame, ancillary, flags, _address = sock.recvmsg(FRAME.size, socket.CMSG_SPACE(STAMP.size))
                    except socket.timeout as exc:
                        raise TimeoutError('No fresh mechPos reply from ' + name) from exc
                    received_mono, received_wall = clock(), wall_clock_ns()
                    if abs((received_wall-sent_wall)/1e9-(received_mono-sent_mono)) > .005:
                        raise ValueError('Host clock changed during request')
                    try:
                        decoded = decode_reply(frame, ancillary, flags, motor, sent_wall, received_wall)
                    except ValueError as exc:
                        rejects[str(exc)] += 1
                        continue
                    decoded.update(request_monotonic_s=sent_mono, received_monotonic_s=received_mono)
                    sample['motors'][name] = decoded
                    break
            samples.append(sample)
            sleep(min(.04, max(0., deadline-clock())))
    finally:
        sock.close()
    after_services = check_services()
    if boot_reader() != boot:
        raise ValueError('Boot changed during capture')
    _, after_sha = load_parameters(params_path)
    if after_sha != source_sha:
        raise ValueError('Source params changed during capture')
    summary = summarize_samples(samples, references, pair)
    stable = all(row['stable'] for row in summary.values())
    return dict(schema_version=1, kind='steering_zero_candidate', pair=pair, boot_id=boot,
        interface='can2', read_parameter='0x7019', transmitted_operation='type_17_read_only',
        source_params_path=str(Path(params_path).resolve()), source_params_sha256=source_sha,
        started_monotonic_s=started, ended_monotonic_s=clock(), requested_duration_s=duration_s,
        stable=stable, span_limit_rad=SPAN_LIMIT_RAD, minimum_complete_rounds=MIN_SAMPLES,
        summary=summary, candidate_zeros_rad={name: row['mean_near_previous_zero_rad']
                                            for name, row in summary.items()} if stable else {},
        samples=samples, rejected_replies=dict(rejects),
        control_services_before=before_services, control_services_after=after_services,
        calibration_applied=False, operator_alignment_verified=False, motor_disable_verified=False,
        limitations=['Read replies establish angle freshness, not physical alignment or motor disable.',
                     'The protocol has no transaction ID; each request is serial and any timeout aborts capture.',
                     'Angles use the nearest 2pi branch of the prior software zero; stability is not accuracy.'])


def save_candidate(path, report, params_path):
    path, params_path = Path(path), Path(params_path)
    if path.resolve() == params_path.resolve():
        raise ValueError('Candidate output must not overwrite params.yaml')
    if path.suffix.lower() != '.json' or path.is_symlink():
        raise ValueError('Candidate output must be a nonsymlink .json path')
    if path.exists():
        raise ValueError('Candidate output already exists; choose a new record path')
    encoded = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix='.' + path.name + '.', dir=path.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8', newline='\n') as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
        # Hard-link is atomic and refuses to replace an existing destination.
        os.link(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pair', required=True, choices=tuple(PAIRS))
    parser.add_argument('--duration-s', type=float, default=3.)
    parser.add_argument('--params', type=Path, default=DEFAULT_PARAMS)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    # Reject an unsafe/existing output before opening a CAN device.
    if (args.output.resolve() == args.params.resolve() or args.output.suffix.lower() != '.json'
            or args.output.exists() or args.output.is_symlink()):
        parser.error('Output must be a new .json candidate file, not params.yaml')
    try:
        report = capture(pair=args.pair, duration_s=args.duration_s, params_path=args.params)
        save_candidate(args.output, report, args.params)
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
        parser.exit(1, str(exc) + '\n')
    print(json.dumps({'output': str(args.output), 'stable': report['stable'],
                      'sample_rounds': len(report['samples']), 'summary': report['summary'],
                      'calibration_applied': False}, ensure_ascii=False, allow_nan=False))
    return 0 if report['stable'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
