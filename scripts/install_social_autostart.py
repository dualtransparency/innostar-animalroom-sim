#!/usr/bin/env python3
"""Install idle social coordinator and base runtime-directory support.

Does not start/restart services, move hardware, alter joystick arming, or enable
the social.enabled feature flag. Run after board compilation and qualification.
"""
import argparse
from datetime import datetime
import os
from pathlib import Path
import pwd
import shutil
import subprocess

from install_base_autostart import render_units


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--user', default='openarm')
    p.add_argument('--enable', action='store_true', help='Enable idle coordinator on next boot')
    p.add_argument('--restore-motion-plans', action='store_true',
                   help='Back up and remove the known shutdown maintenance override disabling GUI plans')
    args = p.parse_args()
    if os.geteuid() != 0:
        p.error('Installation requires sudo')
    root = Path(__file__).resolve().parents[1]
    units = render_units(root, pwd.getpwnam(args.user))
    backup = root/'log'/('social_install_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(mode=0o700)
    maintenance = Path('/etc/systemd/system/svtrobo-social.service.d/90-motion-plans-maintenance.conf')
    if args.restore_motion_plans and maintenance.exists():
        expected = ('[Service]\nExecStart=\nExecStart=/usr/bin/python3 '
                    f'{root}/scripts/social_motion_coordinator.py --execute --resident-arms')
        if maintenance.read_text().strip() != expected:
            p.error('Unknown maintenance override; inspect it before restoring motion plans')
        shutil.copy2(maintenance, backup/maintenance.name)
        maintenance.unlink()
    for name in ('svtrobo-base.service', 'svtrobo-social.service'):
        target = Path('/etc/systemd/system')/name
        if target.exists():
            shutil.copy2(target, backup/name)
        target.write_text(units[name])
        target.chmod(0o644)
    subprocess.run(['systemctl', 'daemon-reload'], check=True)
    if args.enable:
        subprocess.run(['systemctl', 'enable', 'svtrobo-social.service'], check=True)
    print('Installed; no service started or restarted. Backup:', backup)


if __name__ == '__main__':
    main()
