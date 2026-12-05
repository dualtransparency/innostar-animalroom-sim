#!/usr/bin/env python3
"""Back up legacy startup and enable chassis boot services without restarting them."""
import argparse
import datetime
import grp
import os
from pathlib import Path
import pwd
import re
import shutil
import subprocess


def render_units(workspace, account):
    replacements = {'@WORKSPACE@': str(workspace), '@HOME@': account.pw_dir,
                    '@USER@': account.pw_name, '@GROUP@': grp.getgrgid(account.pw_gid).gr_name}
    for value in replacements.values():
        if any(c in value for c in '\n\r%\t '):
            raise ValueError('Deployment paths/user/group cannot contain whitespace or %')
    result = {}
    for template in sorted((workspace / 'deploy/systemd').glob('*.service.in')):
        content = template.read_text()
        for old, new in replacements.items():
            content = content.replace(old, new)
        result[template.name[:-3]] = content
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--user', default='openarm')
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--user-only', action='store_true',
                        help='Disable legacy login startup and render units, without root installation')
    args = parser.parse_args()
    account = pwd.getpwnam(args.user)
    if args.user_only:
        if os.geteuid() not in (0, account.pw_uid):
            parser.error('Run as the target user or root')
    elif os.geteuid() != 0:
        parser.error('System installation requires sudo; --user-only prepares the user files only')
    workspace = args.workspace.resolve()
    units = render_units(workspace, account)
    home = Path(account.pw_dir)
    backup = workspace / 'log' / ('autostart_backup_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True, mode=0o700)
    backup.chmod(0o700)

    def save(path):
        if path.is_file():
            target = backup / str(path).lstrip('/').replace('/', '__')
            shutil.copyfile(path, target)
            target.chmod(0o600)

    def user_write(path, content, mode=0o644):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
        path.chmod(mode)
        if os.geteuid() == 0:
            os.chown(path, account.pw_uid, account.pw_gid)
            os.chown(path.parent, account.pw_uid, account.pw_gid)

    inhibit = home / '.config/svtrobo/boot-inhibit'
    # Retire the old manual maintenance gate. Fresh neutral + A remains in teleop.
    if inhibit.exists():
        save(inhibit)
        inhibit.unlink()
    desktop = home / '.config/autostart/t_launch.sh.desktop'
    if desktop.exists():
        save(desktop)
        content = desktop.read_text()
        for key, value in (('Hidden', 'true'), ('X-GNOME-Autostart-enabled', 'false')):
            if re.search(r'^' + key + '=', content, re.M):
                content = re.sub(r'^' + key + r'=.*$', key + '=' + value, content, flags=re.M)
            else:
                content += '\n' + key + '=' + value + '\n'
        user_write(desktop, content)
    legacy = home / 't_launch.sh'
    if legacy.exists():
        save(legacy)
        user_write(legacy, '#!/bin/bash\n# Legacy robot startup retired; original is in the migration backup.\n'
                   'echo "Legacy startup disabled. Chassis boot service: svtrobo-base.service."\n'
                   'exit 0\n', 0o755)
    bashrc = home / '.bashrc'
    if bashrc.exists():
        content = bashrc.read_text()
        changed = re.sub(r'^(source|\.)\s+(?:~|' + re.escape(str(home)) + r')/svtrobo_ws/install/setup\.bash\s*$',
                         '# Legacy chassis overlay disabled by SVT 4WS migration.', content, flags=re.M)
        marker = '# SVT 4WS chassis overlay'
        if marker not in changed:
            changed += '\n' + marker + '\nif [ -f "' + str(workspace) + '/install/local_setup.bash" ]; then\n'
            changed += '  source "' + str(workspace) + '/install/local_setup.bash"\nfi\n'
        if changed != content:
            save(bashrc)
            user_write(bashrc, changed)
    generated = workspace / 'deploy/generated'
    generated.mkdir(exist_ok=True)
    for name, content in units.items():
        (generated / name).write_text(content)
    if args.user_only:
        print('USER_MIGRATION_DONE; system units rendered but not installed; legacy maintenance gate removed')
    else:
        for name, content in units.items():
            target = Path('/etc/systemd/system') / name
            save(target)
            target.write_text(content)
            target.chmod(0o644)
        rule = Path('/etc/udev/rules.d/99-svtrobo-f710.rules')
        save(rule)
        shutil.copyfile(workspace / 'deploy/udev/99-svtrobo-f710.rules', rule)
        rule.chmod(0o644)
        subprocess.run(['udevadm', 'control', '--reload-rules'], check=True)
        # Apply on next boot/device add; do not disturb an active F710 session.
        subprocess.run(['systemctl', 'daemon-reload'], check=True)
        subprocess.run(['systemctl', 'enable', 'svtrobo-base.service'], check=True)
        print('SYSTEM_UNITS_INSTALLED_ENABLED; no service was started or restarted')
    print('Private backup:', backup)
    print('On boot: automatic readiness checks, then fresh neutral + A to arm teleop')


if __name__ == '__main__':
    main()
