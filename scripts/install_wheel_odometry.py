#!/usr/bin/env python3
"""Install one receive-only observer; never start or restart control services."""
import argparse
import datetime
import grp
import os
from pathlib import Path
import pwd
import shutil
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--user', default='openarm')
    parser.add_argument('--start', action='store_true', help='Start only the passive odometry observer')
    args = parser.parse_args()
    if os.geteuid() != 0:
        parser.error('Installation requires sudo')
    root = Path(__file__).resolve().parents[1]
    account = pwd.getpwnam(args.user)
    replacements = {'@WORKSPACE@': str(root), '@HOME@': account.pw_dir,
                    '@USER@': account.pw_name, '@GROUP@': grp.getgrgid(account.pw_gid).gr_name}
    if any(any(c in v for c in '\r\n%\t ') for v in replacements.values()):
        raise ValueError('Unsupported deployment path/account')
    name = 'svtrobo-wheel-odometry.service'
    source = (root/'deploy/telemetry'/(name+'.in')).read_text()
    for key, value in replacements.items():
        source = source.replace(key, value)
    target = Path('/etc/systemd/system')/name
    if target.exists():
        backup = root/'log'/('odometry_install_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        backup.mkdir(mode=0o700)
        shutil.copy2(target, backup/name)
    target.write_text(source)
    target.chmod(0o644)
    subprocess.run(['systemctl', 'daemon-reload'], check=True)
    subprocess.run(['systemctl', 'enable', name], check=True)
    if args.start:
        subprocess.run(['systemctl', 'start', name], check=True)
    print('Read-only wheel odometry installed and enabled; no control service started/restarted')


if __name__ == '__main__':
    main()
