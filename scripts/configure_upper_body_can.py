#!/usr/bin/env python3
"""Configure verified arm CAN interfaces for telemetry; sends no CAN frames."""
import json
from pathlib import Path
import subprocess
import time


def main():
    channels = {'can0': 0, 'can1': 1}
    deadline = time.monotonic() + 30
    while not all(Path('/sys/class/net', name).exists() for name in channels):
        if time.monotonic() >= deadline:
            raise RuntimeError('Arm CAN adapter has not appeared')
        time.sleep(0.5)
    interfaces = {}
    for name, channel in channels.items():
        path = Path('/sys/class/net', name)
        if (path.resolve().parent.parent.name != '1-4.4.1:1.0'
                or int((path / 'dev_id').read_text().strip(), 0) != channel):
            raise RuntimeError(f'{name} USB identity mismatch; no interfaces changed')
        data = json.loads(subprocess.check_output(
            ['/usr/sbin/ip', '-details', '-json', 'link', 'show', name], text=True))[0]
        if data.get('linkinfo', {}).get('info_kind') != 'can':
            raise RuntimeError(f'{name} is not a CAN interface')
        info = data['linkinfo']['info_data']
        if 'UP' in data['flags'] and (data['mtu'] != 72
                or info.get('bittiming', {}).get('bitrate') != 1000000
                or info.get('data_bittiming', {}).get('bitrate') != 5000000
                or info.get('state') == 'BUS-OFF'):
            raise RuntimeError(f'{name} is UP with unexpected configuration/BUS-OFF; no reset performed')
        interfaces[name] = data
    for name, data in interfaces.items():
        if 'UP' not in data['flags']:
            subprocess.run(['/usr/sbin/ip', 'link', 'set', name, 'type', 'can',
                            'bitrate', '1000000', 'dbitrate', '5000000', 'fd', 'on',
                            'restart-ms', '0'], check=True)
            subprocess.run(['/usr/sbin/ip', 'link', 'set', name, 'up'], check=True)
    print('can0=left/can1=right: CAN-FD 1M/5M ready; no motor commands sent')


if __name__ == '__main__':
    main()
