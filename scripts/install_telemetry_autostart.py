#!/usr/bin/env python3
"""Install and enable verified read-only telemetry services; never start motor drivers."""
import argparse
import datetime
import grp
import os
from pathlib import Path
import pwd
import shutil
import subprocess

COLLECTORS = ('svtrobo-upper-body-telemetry.service', 'svtrobo-distance-telemetry.service',
              'svtrobo-zed-telemetry.service')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--user', default='openarm')
    parser.add_argument('--render-only', action='store_true')
    parser.add_argument('--start', action='store_true', help='Start only the three read-only collectors')
    args = parser.parse_args()
    if not args.render_only and os.geteuid() != 0:
        parser.error('System installation requires sudo')
    workspace = Path(__file__).resolve().parents[1]
    account = pwd.getpwnam(args.user)
    values = {'@WORKSPACE@': str(workspace), '@HOME@': account.pw_dir,
              '@USER@': account.pw_name, '@GROUP@': grp.getgrgid(account.pw_gid).gr_name}
    if any(any(c in value for c in '\n\r%\t ') for value in values.values()):
        raise ValueError('Deployment paths/user/group cannot contain whitespace or %')
    generated = workspace / 'deploy/generated'
    generated.mkdir(exist_ok=True)
    units = {}
    for template in (workspace / 'deploy/telemetry').glob('*.service.in'):
        text = template.read_text()
        for key, value in values.items():
            text = text.replace(key, value)
        units[template.name[:-3]] = text
        (generated / template.name[:-3]).write_text(text)
    if args.render_only:
        print('Telemetry units rendered; no system or hardware changes')
        return
    backup = workspace / 'log' / ('telemetry_backup_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(mode=0o700, parents=True)
    for name, content in units.items():
        path = Path('/etc/systemd/system') / name
        if path.exists():
            shutil.copyfile(path, backup / name)
        path.write_text(content)
        path.chmod(0o644)
    subprocess.run(['systemctl', 'daemon-reload'], check=True)
    subprocess.run(['systemctl', 'enable', *COLLECTORS], check=True)
    if args.start:
        subprocess.run(['systemctl', 'start', *COLLECTORS], check=True)
        print('Read-only arm/distance/camera collectors enabled and started; no motor driver started')
    else:
        print('Read-only upper-body telemetry enabled for boot; no services started/restarted')


if __name__ == '__main__':
    main()
