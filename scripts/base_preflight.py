#!/usr/bin/env python3
"""Wait for cold-boot readiness using read-only checks; never reset or enable motors."""
import json
from pathlib import Path
import socket
import struct
import subprocess
import time


class StartupNotReady(RuntimeError):
    """A device has not appeared/replied yet; retry only before launching drivers."""


def check_no_controller():
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            args = (proc / 'cmdline').read_bytes().split(b'\0')[:3]
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        names = {Path(a.decode(errors='replace')).name for a in args if a}
        if names & {'svtrobo_swerve_node', 'chassis_control_node', 'chassis_control',
                    'f710_teleop_node.py', 'f710_teleop_node', 'f710_teleop.py'}:
            raise RuntimeError(f'Another controller already exists: PID {proc.name}')


def check_base_ready():
    for name in ('can2', 'can3'):
        if not Path('/sys/class/net', name).exists():
            raise StartupNotReady(f'{name} has not appeared')
        data = json.loads(subprocess.check_output(
            ['/usr/sbin/ip', '-details', '-json', 'link', 'show', name], text=True))[0]
        info = data.get('linkinfo', {}).get('info_data', {})
        if (data.get('linkinfo', {}).get('info_kind') != 'can'
                or 'UP' not in data.get('flags', [])
                or info.get('bittiming', {}).get('bitrate') != 1000000):
            raise RuntimeError(f'{name} must be UP at 1000000 bit/s')
        if info.get('state') == 'BUS-OFF':
            raise RuntimeError(f'{name} BUS-OFF')
    if not Path('/dev/ttyACM0').is_char_device():
        raise StartupNotReady('Lift serial device /dev/ttyACM0 has not appeared')
    check_hubs()


def check_hubs():
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
        can.bind(('can3',))
        can.settimeout(0.03)
        for node in (1, 2):
            # SDO upload of 0x603f:0 only. No controlword/target/fault-clear writes.
            can.send(struct.pack('=IB3x8s', 0x600 + node, 8, bytes.fromhex('403f600000000000')))
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                try:
                    cid, size, data = struct.unpack('=IB3x8s', can.recv(16))
                except socket.timeout:
                    continue
                if cid != 0x580 + node or size != 8 or data[1:4] != bytes.fromhex('3f6000'):
                    continue
                if data[0] != 0x43:
                    raise RuntimeError(f'Hub {node} fault query rejected/invalid: {data.hex()}')
                fault = int.from_bytes(data[4:], 'little')
                if fault:
                    raise RuntimeError(f'Hub {node} fault 0x{fault:08x}; no automatic reset')
                break
            else:
                raise StartupNotReady(f'Hub {node} does not respond yet')


def wait_for_base_ready(check, timeout_s=45.0, clock=time.monotonic, sleep=time.sleep,
                        log=print):
    deadline = clock() + timeout_s
    last_message = None
    next_log = clock()
    while True:
        try:
            check()
            return
        except StartupNotReady as error:
            now = clock()
            if now >= deadline:
                raise RuntimeError(f'Base startup timed out after {timeout_s:g}s: {error}') from error
            if str(error) != last_message or now >= next_log:
                log(f'Waiting for base hardware: {error}')
                last_message = str(error)
                next_log = now + 5.0
            sleep(min(0.5, deadline - now))


def main():
    check_no_controller()
    wait_for_base_ready(check_base_ready, log=lambda message: print(message, flush=True))
    check_no_controller()
    print('Read-only base preflight passed; teleop requires fresh neutral + A', flush=True)


if __name__ == '__main__':
    main()
