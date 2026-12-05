#!/usr/bin/env python3
"""Install sensor/estimation observers only; never restart motion controllers."""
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
    parser.add_argument('--start', action='store_true')
    args = parser.parse_args()
    if os.geteuid() != 0:
        parser.error('Installation requires sudo')
    root = Path(__file__).resolve().parents[1]
    account = pwd.getpwnam(args.user)
    substitutions = {'@WORKSPACE@':str(root), '@HOME@':account.pw_dir,
                     '@USER@':account.pw_name, '@GROUP@':grp.getgrgid(account.pw_gid).gr_name}
    if any(any(c in v for c in '\r\n%\t ') for v in substitutions.values()):
        raise ValueError('Unsupported deployment path/account')
    names = ('svtrobo-zed-imu.service', 'svtrobo-wheel-imu-odometry.service')
    backup = root/'log'/('wheel_imu_install_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    for name in names:
        source = (root/'deploy/telemetry'/(name+'.in')).read_text()
        for key,value in substitutions.items():
            source = source.replace(key,value)
        target = Path('/etc/systemd/system')/name
        if target.exists():
            backup.mkdir(mode=0o700, exist_ok=True)
            shutil.copy2(target, backup/name)
        target.write_text(source)
        target.chmod(0o644)
    subprocess.run(['systemctl','daemon-reload'], check=True)
    subprocess.run(['systemctl','enable',*names], check=True)
    if args.start:
        subprocess.run(['systemctl','start',*names], check=True)
    print('Sensor and fusion observers installed; no motion controller started or restarted')


if __name__ == '__main__':
    main()
