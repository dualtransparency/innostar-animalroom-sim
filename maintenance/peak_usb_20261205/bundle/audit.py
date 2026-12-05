#!/usr/bin/env python3
"""Bounded, read-only USB-CAN logging audit. Never opens a CAN socket/device."""
import argparse
import collections
import json
from pathlib import Path
import re
import subprocess
import time


def run(argv):
    result = subprocess.run(argv, capture_output=True, text=True, timeout=20)
    return {'returncode': result.returncode, 'text': result.stdout.strip(),
            'error': result.stderr.strip()[:500]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    raw = run(['journalctl', '-k', '-n', '10000', '-o', 'json', '--no-pager'])
    counts, stamps = collections.Counter(), []
    for line in raw['text'].splitlines():
        try:
            entry = json.loads(line)
            stamps.append(int(entry['__REALTIME_TIMESTAMP'])/1e6)
            message = entry.get('MESSAGE', '')
            if 'peak_usb' not in message:
                continue
            if 'dumping received' in message:
                counts['dump_headers'] += 1
            elif re.search(r'(?:[0-9a-fA-F]{2} ){3,}', message):
                counts['hex_rows'] += 1
            elif 'suppressed' in message:
                counts['suppressed_notice_rows'] += 1
            else:
                counts['other_peak_usb_rows'] += 1
        except (ValueError, KeyError, TypeError):
            counts['unparsed_rows'] += 1
    span = max(stamps)-min(stamps) if stamps else 0.
    interfaces = []
    for path in sorted(Path('/sys/class/net').glob('can*')):
        device = (path/'device').resolve()
        row = {'name': path.name, 'device_path': str(device),
               'driver': str((device/'driver').resolve()),
               'operstate': (path/'operstate').read_text().strip()}
        row['statistics'] = {name: (path/'statistics'/name).read_text().strip()
                             for name in ('rx_packets','tx_packets','rx_errors','tx_errors','rx_dropped')}
        interfaces.append(row)
    source = Path('/sys/module/peak_usb/srcversion')
    result = {'captured_unix_s': time.time(), 'read_only': True,
              'kernel': run(['uname', '-r'])['text'],
              'loaded_srcversion': source.read_text().strip() if source.exists() else None,
              'next_boot_module': run(['modinfo', '-n', 'peak_usb'])['text'],
              'journal_disk_usage': run(['journalctl', '--disk-usage'])['text'],
              'journal_sample': {'rows': len(stamps), 'span_s': span, 'counts': dict(counts),
                                 'sample_rows_per_s': len(stamps)/span if span else None,
                                 'command_returncode': raw['returncode']},
              'interfaces': interfaces, 'raw_payloads_saved': False,
              'notes': ['The bounded tail is not a steady-state rate measurement.',
                        'Interface RX errors alone do not establish USB decoding health.',
                        'A logging-only fix does not repair the underlying decode failure.']}
    text = json.dumps(result, indent=2)+'\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    print(text, end='')


if __name__ == '__main__':
    main()
