#!/usr/bin/env python3
"""Root oneshot: configure only chassis CAN interfaces; never send CAN frames."""
import json
from pathlib import Path
import subprocess
import time


# This host has two identical adapters without unique USB serial numbers.
# Verify the chassis USB port and channel before changing either interface.
CHASSIS_CHANNELS = {'can2': ('1-4.4.2:1.0', 0), 'can3': ('1-4.4.2:1.0', 1)}


def check_chassis_mapping(net_root=Path('/sys/class/net')):
    for name, (usb_interface, channel) in CHASSIS_CHANNELS.items():
        path = net_root / name
        if (path.resolve().parent.parent.name != usb_interface
                or int((path / 'dev_id').read_text().strip(), 0) != channel):
            raise RuntimeError(f'{name} is not the expected chassis USB channel; no CAN settings changed')


def main():
    deadline = time.monotonic() + 30
    while not all(Path('/sys/class/net', n).exists() for n in ('can2', 'can3')):
        if time.monotonic() >= deadline:
            raise RuntimeError('Missing chassis interface can2/can3')
        time.sleep(0.5)
    check_chassis_mapping()
    for name in ('can2', 'can3'):
        data = json.loads(subprocess.check_output(
            ['/usr/sbin/ip', '-details', '-json', 'link', 'show', name], text=True))[0]
        info = data.get('linkinfo', {})
        if info.get('info_kind') != 'can':
            raise RuntimeError(f'{name} is not CAN')
        if 'UP' in data.get('flags', []):
            can = info.get('info_data', {})
            if can.get('bittiming', {}).get('bitrate') != 1000000 or can.get('state') == 'BUS-OFF':
                raise RuntimeError(f'{name} already UP with wrong bitrate/BUS-OFF; inspect manually')
            continue
        subprocess.run(['/usr/sbin/ip', 'link', 'set', name, 'type', 'can',
                        'bitrate', '1000000', 'restart-ms', '0', 'fd', 'off'], check=True)
        subprocess.run(['/usr/sbin/ip', 'link', 'set', name, 'up'], check=True)
    print('can2/can3: classic CAN 1000000; arm interfaces untouched')


if __name__ == '__main__':
    main()
