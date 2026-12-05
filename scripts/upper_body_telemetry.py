#!/usr/bin/env python3
"""Continuously query arm/O6 feedback. No motor driver or command subscriber."""
import argparse
import fcntl
import json
import math
from pathlib import Path
import select
import signal
import socket
import struct
import time

from inspect_upper_body import PARAMS, HAND_FIELDS, HAND_ORDER, query_frame, decode_arm
from telemetry_common import STATE_DIR, envelope, write_json
import social_session as control_session
from motion_feedback_mirror import load_program_snapshot

MAPPING = {'can0': ('left', 0x28), 'can1': ('right', 0x27)}
O6_RAD_MAX = (0.58, 1.36, 1.6, 1.6, 1.6, 1.6)
RESIDENT_STATE = Path('/run/svtrobo-control/svtrobo-resident-arm-state.json')
RESIDENT_FEEDBACK_PHASES = {'ready', 'running', 'motion_complete', 'holding', 'stopping', 'disabled'}


def resident_snapshot(record, public, request, sequence, now=None):
    """Bridge controller-owned measured poses; this function never queries CAN.

    The publication has a new envelope, but each joint keeps its original
    receive timestamp. An arm-only resident mirror cannot refresh hand data.
    """
    now = time.monotonic() if now is None else now
    result = envelope('upper_body', sequence, online=False)
    result.update(monotonic_ns=int(now*1e9), paused_for_controller=True,
                  telemetry_source='resident_arm_feedback', arms={}, hands={}, joints={},
                  missing_arm_ids={side: list(range(1, 8)) for side, _ in MAPPING.values()},
                  physical_mapping={'can0': 'left', 'can1': 'right'},
                  pose_mapping_verified=False, real_control_available=False)
    for bus, (side, hand_id) in MAPPING.items():
        result['hands'][side] = {'can_id': hand_id, 'bus': bus, 'valid': False, 'fields': {},
                                'reason': 'No separately fresh resident hand feedback',
                                'mapping': 'SDK_estimate_unverified_physically'}
    if not all(isinstance(value, dict) and control_session.fresh(value, .25, now)
               for value in (record, public, request)):
        result['reason'] = 'Resident source or ownership heartbeat stale/missing'
        return result
    resident = public.get('arm_resident')
    requested_owner = request.get('arm_resident')
    owner = record.get('owner_id')
    if (not isinstance(owner, str) or not owner or not isinstance(resident, dict)
            or not isinstance(requested_owner, dict) or resident.get('owner_id') != owner
            or requested_owner.get('owner_id') != owner
            or record.get('phase') not in RESIDENT_FEEDBACK_PHASES
            or resident.get('phase') not in RESIDENT_FEEDBACK_PHASES):
        result['reason'] = 'Resident ownership or phase is not verified'
        return result
    states, limits = record.get('states'), record.get('limits')
    if not isinstance(states, dict) or not isinstance(limits, dict):
        result['reason'] = 'Resident measured states/scales missing'
        return result
    result.update(online=True, owner_id=owner, resident_phase=record['phase'],
                  holding_confirmed=record.get('holding_confirmed') is True,
                  source_monotonic_s=record['monotonic_s'])
    for bus, (side, _) in MAPPING.items():
        result['arms'][side] = {}
        missing = []
        for motor in range(1, 8):
            key = f'{bus}:{motor}'
            sample, scale = states.get(key), limits.get(key)
            numeric = ('position_rad', 'velocity_rad_s', 'reported_torque_Nm',
                       'mos_temperature_C', 'rotor_temperature_C', 'time')
            finite = (isinstance(sample, dict) and all(
                isinstance(sample.get(k), (int, float)) and not isinstance(sample[k], bool)
                and math.isfinite(sample[k]) for k in numeric))
            valid_scale = (isinstance(scale, (list, tuple)) and len(scale) == 3 and all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0
                for v in scale))
            if not finite or not valid_scale:
                result['arms'][side][str(motor)] = {'valid': False,
                    'reason': 'missing_feedback_or_scale'}
                missing.append(motor)
                continue
            stamp, age = int(sample['time']*1e9), now-sample['time']
            valid = (0 <= age <= .15 and type(sample.get('status_nibble')) is int
                     and sample['status_nibble'] in (0, 1))
            state = dict(sample, valid=valid, monotonic_ns=stamp, age_s=age, bus=bus,
                         position_deg=math.degrees(sample['position_rad']),
                         parameters=dict(zip(('pmax', 'vmax', 'tmax'), scale)),
                         source='resident_motor_feedback')
            result['arms'][side][str(motor)] = state
            if not valid:
                missing.append(motor)
            result['joints'][f'openarm_{side}_joint{motor}'] = {
                'position_rad': sample['position_rad'], 'velocity_rad_s': sample['velocity_rad_s'],
                'reported_torque_Nm': sample['reported_torque_Nm'], 'valid': valid,
                'monotonic_ns': stamp, 'source': 'resident_motor_feedback',
                'mapping': 'driver_identity_unverified_physically'}
        result['missing_arm_ids'][side] = missing
    return result


def read_resident_snapshot(sequence):
    try:
        record = control_session.read(RESIDENT_STATE)
        public = control_session.read(control_session.OUTPUT)
        request = control_session.read(control_session.INPUT)
    except (OSError, ValueError, TypeError, AttributeError):
        record = public = request = None
    return resident_snapshot(record, public, request, sequence)


def read_controller_snapshot(sequence):
    # A generic active claim, even invalid/stale, must never display an older
    # resident controller's posture as current program feedback.
    snapshot = load_program_snapshot(sequence)
    return snapshot if snapshot is not None else read_resident_snapshot(sequence)


def query_reserved():
    """Yield to a new action before it waits for EX; avoid SH lock starvation."""
    try:
        plan = control_session.read(control_session.RUN/'svtrobo-motion-plan-input.json')
        public = control_session.read(control_session.RUN/'svtrobo-motion-plan-state.json')
        now = time.monotonic()
        identity = ('boot_id', 'session_id', 'request_id', 'ticket_id', 'plan_hash')
        # GUI admission still needs live direct feedback for its final frozen
        # reference check. Only the backend's explicit post-check reservation
        # yields the bus; an active click alone must not pause that feedback.
        if (isinstance(plan, dict) and isinstance(public, dict)
                and control_session.fresh(plan, now=now) and control_session.fresh(public, now=now)
                and type(plan.get('schema_version')) is int and plan['schema_version'] == 1
                and type(public.get('schema_version')) is int and public['schema_version'] == 1
                and plan.get('kind') == 'gui_motion_plan_input_v1'
                and public.get('kind') == 'gui_motion_plan_v1'
                and all(isinstance(public.get(k), str) and public[k]
                        and plan.get(k) == public[k] for k in identity)
                and public.get('phase') in ('preparing', 'running')
                and public.get('upper_query_reserved') is True):
            return True
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    try:
        request = control_session.read(control_session.INPUT)
        return (control_session.fresh(request) and request.get('active') is True
                and request.get('armed') is True and request.get('request_id'))
    except (OSError, ValueError, TypeError, AttributeError):
        return False


class UpperBodyReader:
    def __init__(self):
        self.sockets = {}
        self.parameters = {name: {} for name in MAPPING}
        self.arms = {name: {} for name in MAPPING}
        self.hands = {name: {} for name in MAPPING}
        self.next_poll = self.next_health = self.next_parameters = 0.0
        try:
            for name, (_, hand) in MAPPING.items():
                path = Path('/sys/class/net', name)
                if (path.resolve().parent.parent.name != '1-4.4.1:1.0'
                        or int((path / 'dev_id').read_text().strip(), 0) != int(name[-1])):
                    raise RuntimeError(f'Arm CAN USB identity mismatch: {name}')
                can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.sockets[name] = can
                can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
                can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                               b''.join(struct.pack('=II', cid, 0xc00007ff)
                                        for cid in [*range(0x11, 0x18), hand]))
                can.bind((name,))
                can.setblocking(False)
        except Exception:
            self.close()
            raise

    def close(self):
        for can in self.sockets.values():
            can.close()
        self.sockets.clear()

    def send(self, bus, cid, payload, fd):
        self.sockets[bus].send(query_frame(cid, payload, fd))
        time.sleep(0.001)

    def receive(self, bus, frame):
        if len(frame) not in (16, 72):
            return
        cid, length = struct.unpack_from('=IB', frame)
        data = frame[8:8+length]
        stamp = {'monotonic_ns': time.monotonic_ns(), 'host_timestamp_ns': time.time_ns()}
        if cid == MAPPING[bus][1] and len(data) == 7 and data[0] in HAND_FIELDS:
            self.hands[bus][HAND_FIELDS[data[0]]] = {'values': list(data[1:]), **stamp}
        elif 0x11 <= cid <= 0x17 and len(data) == 8:
            motor = cid - 0x10
            if data[:3] in (bytes((motor, 0, 0x33)), bytes((motor, 0, 0x55))):
                if data[2] == 0x33 and data[3] in PARAMS:
                    rid = data[3]
                    value = struct.unpack('<I' if rid == 10 else '<f', data[4:])[0]
                    if math.isfinite(value):
                        self.parameters[bus].setdefault(motor, {})[PARAMS[rid]] = value
            elif data[0] & 15 == motor:
                self.arms[bus][motor] = {'raw': data, **stamp}

    def step(self):
        now = time.monotonic()
        if now >= self.next_parameters:
            for bus in MAPPING:
                for motor in range(1, 8):
                    for rid in PARAMS:
                        self.send(bus, 0x7ff, bytes((motor, 0, 0x33, rid, 0, 0, 0, 0)), True)
            self.next_parameters = now + 5.0
        if now >= self.next_poll:
            for bus, (_, hand) in MAPPING.items():
                for motor in range(1, 8):
                    self.send(bus, 0x7ff, bytes((motor, 0, 0xcc, 0, 0, 0, 0, 0)), True)
                self.send(bus, hand, b'\x01', False)
            self.next_poll = now + 0.1
        if now >= self.next_health:
            for bus, (_, hand) in MAPPING.items():
                for code in (0x33, 0x35):
                    self.send(bus, hand, bytes((code,)), False)
            self.next_health = now + 1.0
        ready, _, _ = select.select(list(self.sockets.values()), [], [], 0.01)
        for bus, can in self.sockets.items():
            if can in ready:
                # Bounded drain: even a noisy bus must not starve freshness updates.
                for _ in range(256):
                    try:
                        self.receive(bus, can.recv(72))
                    except BlockingIOError:
                        break

    def snapshot(self, sequence):
        result = envelope('upper_body', sequence)
        result.update({'arms': {}, 'hands': {}, 'joints': {}, 'missing_arm_ids': {},
                       'physical_mapping': {'can0': 'left', 'can1': 'right'},
                       'pose_mapping_verified': False, 'real_control_available': False})
        now = time.monotonic_ns()
        for bus, (side, hand_id) in MAPPING.items():
            result['arms'][side] = {}
            missing = []
            for motor in range(1, 8):
                sample = self.arms[bus].get(motor)
                params = self.parameters[bus].get(motor, {})
                valid_scale = all(math.isfinite(params.get(k, 0)) and params.get(k, 0) > 0
                                  for k in ('pmax', 'vmax', 'tmax'))
                recent = sample is not None and 0 <= now - sample['monotonic_ns'] <= 500_000_000
                if not sample or not valid_scale:
                    missing.append(motor)
                    result['arms'][side][str(motor)] = {'valid': False, 'reason': 'missing_feedback_or_scale'}
                    continue
                state = decode_arm(sample['raw'], tuple(params[k] for k in ('pmax', 'vmax', 'tmax')))
                valid = recent and state['status_nibble'] in (0, 1)
                state.update({k: v for k, v in sample.items() if k != 'raw'})
                state.update({'valid': valid, 'parameters': params, 'bus': bus,
                              'age_s': (now-sample['monotonic_ns']) / 1e9})
                result['arms'][side][str(motor)] = state
                if not valid:
                    missing.append(motor)
                result['joints'][f'openarm_{side}_joint{motor}'] = {
                    'position_rad': state['position_rad'], 'velocity_rad_s': state['velocity_rad_s'],
                    'reported_torque_Nm': state['reported_torque_Nm'], 'valid': valid,
                    'monotonic_ns': sample['monotonic_ns'], 'source': 'motor_feedback',
                    'mapping': 'driver_identity_unverified_physically'}
            result['missing_arm_ids'][side] = missing
            fields = self.hands[bus]
            position = fields.get('position_raw')
            faults = fields.get('fault_raw')
            valid = (position is not None and faults is not None
                     and 0 <= now-position['monotonic_ns'] <= 500_000_000
                     and 0 <= now-faults['monotonic_ns'] <= 2_000_000_000
                     and not any(faults['values']))
            result['hands'][side] = {'can_id': hand_id, 'bus': bus, 'valid': valid,
                                     'fields': fields, 'mapping': 'SDK_estimate_unverified_physically'}
            if position:
                prefix = 'lh_' if side == 'left' else 'rh_'
                for i, name in enumerate(HAND_ORDER):
                    result['joints'][prefix + name] = {
                        'position_rad': (255-position['values'][i]) / 255 * O6_RAD_MAX[i],
                        'raw_0_255': position['values'][i], 'valid': valid,
                        'monotonic_ns': position['monotonic_ns'], 'source': 'O6_feedback_SDK_mapping',
                        'mapping': 'SDK_estimate_unverified_physically'}
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=STATE_DIR / 'upper_body.json')
    parser.add_argument('--duration', type=float, default=0, help='0 means continuous')
    parser.add_argument('--ros', action='store_true', help='Publish feedback on /svtrobo/telemetry only')
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lock = args.output.with_suffix('.lock').open('w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    # Controllers take EX for an entire coordinated session. Readers hold SH
    # only while querying so an O6 query cannot race its paced position writes.
    query_lock = open('/tmp/svtrobo-upper-query.lock', 'a')
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = publisher = status_publisher = None
    if args.ros:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        # Keep our SIGINT/SIGTERM handler so shutdown writes offline status once.
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('svt_upper_body_telemetry')
        publisher = node.create_publisher(JointState, '/svtrobo/telemetry/joint_states', 10)
        status_publisher = node.create_publisher(String, '/svtrobo/telemetry/upper_body_status', 10)
    reader = None
    sequence = 0
    start = time.monotonic()
    next_output = 0.0
    try:
        print('Read-only upper-body telemetry: no motor enable/reset/target commands', flush=True)
        while running and (not args.duration or time.monotonic()-start < args.duration):
            querying = False
            try:
                if query_reserved():
                    raise BlockingIOError('New coordinated action reserved the query bus')
                fcntl.flock(query_lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
                querying = True
            except BlockingIOError:
                # Do not keep a queue of old CAN replies that could later be
                # stamped at dequeue time and displayed as a fresh pose.
                if reader is not None:
                    reader.close()
                    reader = None
                snapshot = read_controller_snapshot(sequence)
            else:
                try:
                    if reader is None:
                        reader = UpperBodyReader()
                    reader.step()
                    snapshot = reader.snapshot(sequence)
                finally:
                    fcntl.flock(query_lock, fcntl.LOCK_UN)
            if time.monotonic() >= next_output:
                write_json(args.output, snapshot)
                if node:
                    msg = JointState()
                    msg.header.stamp = node.get_clock().now().to_msg()
                    for name, item in snapshot['joints'].items():
                        if item['valid']:
                            msg.name.append(name)
                            msg.position.append(item['position_rad'])
                    publisher.publish(msg)
                    status_publisher.publish(String(data=json.dumps(snapshot, allow_nan=False)))
                sequence += 1
                next_output = time.monotonic() + 0.1
            if not querying:
                time.sleep(.1)
    finally:
        if reader:
            reader.close()
        write_json(args.output, envelope('upper_body', sequence, online=False))
        if node:
            node.destroy_node()
            rclpy.try_shutdown()
        lock.close()
        query_lock.close()


if __name__ == '__main__':
    main()
