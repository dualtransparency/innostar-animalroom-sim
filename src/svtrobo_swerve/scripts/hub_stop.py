#!/usr/bin/env python3
"""ExecStopPost: zero wheel targets, then disable both hub controllers."""
import json
import socket
import struct
import time


def stop_hubs(sdo, sleep=time.sleep, clock=time.monotonic):
    errors = []
    for n in (1, 2):
        try:
            sdo(n, 0x60FF, 3, bytes(4))
        except Exception as error:
            errors.append(('zero', n, repr(error)))
    deadline = clock() + 3.0
    stable = 0
    while clock() < deadline:
        try:
            speeds = [struct.unpack('<hh', sdo(n, 0x606C, 3)) for n in (1, 2)]
            stable = stable + 1 if all(abs(v) <= 2 for pair in speeds for v in pair) else 0
            if stable >= 3:
                break
        except Exception as error:
            errors.append(('speed_read', repr(error)))
            break
        sleep(0.1)
    for n in (1, 2):
        try:
            sdo(n, 0x6040, 0, bytes(2))
        except Exception as error:
            errors.append(('disable', n, repr(error)))
    return errors


def main():
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind(('can3',))
    s.settimeout(0.02)

    def sdo(n, index, sub, value=None):
        cmd = 0x40 if value is None else (0x23 if len(value) == 4 else 0x2B)
        request = bytes((cmd, index & 255, index >> 8, sub)) + (value or b'').ljust(4, b'\0')
        s.send(struct.pack('=IB3x8s', 0x600 + n, 8, request))
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            try:
                cid, size, data = struct.unpack('=IB3x8s', s.recv(16))
            except socket.timeout:
                continue
            if cid == 0x580 + n and data[1:4] == request[1:4]:
                if data[0] == 0x80:
                    raise RuntimeError(('SDO_ABORT', n, data.hex()))
                if value is not None and data[0] != 0x60:
                    raise RuntimeError(('BAD_WRITE_ACK', n, data.hex()))
                return data[4:]
        raise RuntimeError(('SDO_TIMEOUT', n, hex(index), sub))

    errors = stop_hubs(sdo)
    time.sleep(0.5)
    for n in (1, 2):
        try:
            row = {'node': n, 'controlword': int.from_bytes(sdo(n, 0x6040, 0)[:2], 'little'),
                   'fault': int.from_bytes(sdo(n, 0x603F, 0), 'little'),
                   'speed_0.1rpm': struct.unpack('<hh', sdo(n, 0x606C, 3)),
                   'current_0.1A': struct.unpack('<hh', sdo(n, 0x6077, 3))}
            print('HUB_STOP_RESULT ' + json.dumps(row), flush=True)
            if row['controlword'] != 0 or row['current_0.1A'] != (0, 0):
                errors.append(('not_disabled', n))
        except Exception as error:
            errors.append(('verify', n, repr(error)))
    s.close()
    if errors:
        print('HUB_STOP_ERRORS ' + repr(errors), flush=True)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
