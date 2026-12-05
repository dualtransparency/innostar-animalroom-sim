#!/usr/bin/env python3
"""Read OpenArm/O6 telemetry only. Never import or activate a hardware driver.

Wire formats are taken from the installed openarm_can encoder and O6 SDK.
Only DM state/parameter queries and single-byte O6 queries can be transmitted.
No enable, disable, reset, calibration, position or torque writes are implemented.
"""
import argparse
import datetime
import json
import math
from pathlib import Path
import select
import socket
import struct
import time

ARM_LIMITS = {1: (12.5, 45, 54), 2: (12.5, 45, 54),
              3: (12.5, 8, 28), 4: (12.5, 8, 28),
              5: (12.5, 30, 10), 6: (12.5, 30, 10), 7: (12.5, 30, 10)}
PARAMS = {10: 'control_mode', 21: 'pmax', 22: 'vmax', 23: 'tmax'}
HAND_FIELDS = {0x01: 'position_raw', 0x02: 'torque_limit_raw',
               0x05: 'speed_limit_raw', 0x33: 'temperature_raw',
               0x35: 'fault_raw', 0x36: 'current_raw', 0x64: 'version_raw'}
HAND_ORDER = ['thumb_cmc_pitch', 'thumb_cmc_yaw', 'index_mcp_pitch',
              'middle_mcp_pitch', 'ring_mcp_pitch', 'pinky_mcp_pitch']


def query_frame(can_id, payload, fd):
    """Enforce a wire-level allowlist before every send."""
    arm = (fd and can_id == 0x7ff and len(payload) == 8
           and 1 <= payload[0] <= 7 and payload[1] == 0 and payload[4:] == bytes(4)
           and ((payload[2] == 0xcc and payload[3] == 0)
                or (payload[2] == 0x33 and payload[3] in PARAMS)))
    hand = not fd and can_id in (0x27, 0x28) and len(payload) == 1 and payload[0] in HAND_FIELDS
    if not (arm or hand):
        raise ValueError('Refusing non-allowlisted CAN frame')
    if fd:
        return struct.pack('=IBB2x64s', can_id, len(payload), 1, payload)  # CANFD_BRS
    return struct.pack('=IB3x8s', can_id, len(payload), payload)


def decode_arm(data, limits):
    pmax, vmax, tmax = limits
    q = ((data[1] << 8) | data[2]) * 2 * pmax / 65535 - pmax
    dq = ((data[3] << 4) | (data[4] >> 4)) * 2 * vmax / 4095 - vmax
    tau = (((data[4] & 15) << 8) | data[5]) * 2 * tmax / 4095 - tmax
    return {'position_rad': q, 'position_deg': math.degrees(q),
            'velocity_rad_s': dq, 'reported_torque_Nm': tau,
            'mos_temperature_C': data[6], 'rotor_temperature_C': data[7],
            'status_nibble': data[0] >> 4, 'raw': data.hex()}


def inspect(duration=3.0):
    sockets = {}
    states = {name: {} for name in ('can0', 'can1')}
    parameters = {name: {} for name in states}
    hands, raw_states = {name: {} for name in states}, {name: {} for name in states}
    start = time.monotonic()
    try:
        for interface in states:
            can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sockets[interface] = can
            can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            ids = list(range(0x11, 0x18)) + [0x27, 0x28]
            # Include EFF/RTR in matching, but not CAN_ERR_FLAG: Linux treats
            # that bit specially when registering error-frame receivers.
            can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                           b''.join(struct.pack('=II', n, 0xc00007ff) for n in ids))
            can.bind((interface,))
            can.setblocking(False)
        # Read the motor's encoding scales; do not assume the SDK matches firmware.
        for can in sockets.values():
            for motor in range(1, 8):
                for rid in PARAMS:
                    can.send(query_frame(0x7ff, bytes((motor, 0, 0x33, rid, 0, 0, 0, 0)), True))
                    time.sleep(0.002)
        next_poll = 0.0
        end = time.monotonic() + duration
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_poll:
                for can in sockets.values():
                    for motor in range(1, 8):
                        can.send(query_frame(0x7ff, bytes((motor, 0, 0xcc, 0, 0, 0, 0, 0)), True))
                        time.sleep(0.002)
                for can in sockets.values():
                    for addr in (0x27, 0x28):
                        for code in HAND_FIELDS:
                            can.send(query_frame(addr, bytes((code,)), False))
                            time.sleep(0.005)
                next_poll = now + 0.5
            ready, _, _ = select.select(list(sockets.values()), [], [], 0.03)
            for can in ready:
                interface = next(k for k, v in sockets.items() if v is can)
                while True:
                    try:
                        frame = can.recv(72)
                    except BlockingIOError:
                        break
                    cid, length = struct.unpack_from('=IB', frame)
                    data = frame[8:8+length]
                    if cid in (0x27, 0x28) and len(data) > 1:
                        if data[0] in HAND_FIELDS:
                            hand = hands[interface].setdefault(hex(cid), {})
                            hand[HAND_FIELDS[data[0]]] = {'values': list(data[1:]),
                                                         'received_s': time.monotonic() - start}
                    elif 0x11 <= cid <= 0x17 and len(data) >= 8:
                        motor = cid - 0x10
                        if data[:3] in (bytes((motor, 0, 0x33)), bytes((motor, 0, 0x55))):
                            if data[2] == 0x33 and data[3] in PARAMS:
                                rid = data[3]
                                value = struct.unpack('<I' if rid == 10 else '<f', data[4:8])[0]
                                parameters[interface].setdefault(motor, {})[PARAMS[rid]] = value
                        elif (data[0] & 15) == motor:
                            raw_states[interface][motor] = (bytes(data[:8]), time.monotonic() - start)
        for interface in states:
            for motor, (raw, received) in raw_states[interface].items():
                p = parameters[interface].get(motor, {})
                valid = all(k in p and math.isfinite(p[k]) and p[k] > 0 for k in ('pmax', 'vmax', 'tmax'))
                limits = tuple(p[k] for k in ('pmax', 'vmax', 'tmax')) if valid else ARM_LIMITS[motor]
                states[interface][motor] = {**decode_arm(raw, limits), 'received_s': received,
                    'parameters': p, 'scale_source': 'motor_parameters' if valid else 'SDK_defaults_unverified'}
    finally:
        for can in sockets.values():
            can.close()
    return {'timestamp': datetime.datetime.now().astimezone().isoformat(),
            'read_only': True, 'duration_s': time.monotonic() - start,
            'arms': states, 'arm_parameters': parameters,
            'missing_arm_ids': {k: sorted(set(range(1, 8)) - set(v)) for k, v in states.items()},
            'hands': hands, 'O6_order_from_local_SDK': HAND_ORDER,
            'SDK_hand_ids': {'right': '0x27', 'left': '0x28'},
            'notes': ['No enable, disable, reset or motion frames were transmitted.',
                      'O6 position/speed/torque/current values are protocol bytes, not SI units.',
                      'Missing replies are unknown, never interpreted as a zero or healthy reading.',
                      'CAN port names do not by themselves establish physical left/right.']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=3.0)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not 1.0 <= args.duration <= 30.0:
        parser.error('duration must be between 1 and 30 seconds')
    report = inspect(args.duration)
    result = json.dumps(report, ensure_ascii=False, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(result + '\n')
    print(result)


if __name__ == '__main__':
    main()
