#!/usr/bin/env python3
"""Restore this robot's CAN names by USB identity; never configure or send CAN.

Default/--check only prints the plan. --apply renames interfaces only after all
matched interfaces are DOWN. An already correct mapping is accepted while UP.
--gimbal-only requires the original can0-can3 names to be correct and renames
only the verified DOWN gimbal adapter; original interfaces may remain UP.
The adapters expose no unique USB serial, so moving a USB plug requires an
explicit update to the physical paths below.
"""
import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import time


USB_ROOT = 'pci0000:00/0000:00:14.0/usb1/1-4/'
# Target name, exact USB interface path relative to /sys/devices, VID, PID,
# channel (sysfs dev_id), required.
EXPECTED = (
    ('can0', USB_ROOT + '1-4.4/1-4.4.1/1-4.4.1:1.0', '0c72', '0011', 0, True),
    ('can1', USB_ROOT + '1-4.4/1-4.4.1/1-4.4.1:1.0', '0c72', '0011', 1, True),
    ('can2', USB_ROOT + '1-4.4/1-4.4.2/1-4.4.2:1.0', '0c72', '0011', 0, True),
    ('can3', USB_ROOT + '1-4.4/1-4.4.2/1-4.4.2:1.0', '0c72', '0011', 1, True),
    ('can_gimbal', USB_ROOT + '1-4.1/1-4.1:1.0', '0c72', '000c', 0, False),
)


class MissingAdapter(RuntimeError):
    pass


@dataclass(frozen=True)
class Interface:
    name: str
    ifindex: int
    up: bool
    identity: tuple | None


def read_interfaces(net_root=Path('/sys/class/net'), devices_root=Path('/sys/devices')):
    """Read all network names, including non-CAN occupants of target names."""
    interfaces = []
    for path in sorted(net_root.iterdir()):
        identity = None
        kind = int((path / 'type').read_text().strip(), 0)
        if kind == 280:  # ARPHRD_CAN
            usb_interface = path.resolve().parent.parent
            usb_device = usb_interface.parent
            try:
                identity = (
                    str(usb_interface.relative_to(devices_root)),
                    (usb_device / 'idVendor').read_text().strip().lower(),
                    (usb_device / 'idProduct').read_text().strip().lower(),
                    int((path / 'dev_id').read_text().strip(), 0),
                )
            except (ValueError, FileNotFoundError):
                # E.g. virtual CAN: still occupies its name, but cannot match.
                pass
        interfaces.append(Interface(
            path.name, int((path / 'ifindex').read_text().strip()),
            bool(int((path / 'flags').read_text().strip(), 0) & 1), identity))
    return interfaces


def plan_mapping(interfaces):
    """Validate every identity and destination before returning any changes."""
    by_name = {item.name: item for item in interfaces}
    if len(by_name) != len(interfaces):
        raise RuntimeError('Duplicate interface names in inventory')
    mapping = []
    for target, usb, vendor, product, channel, required in EXPECTED:
        identity = (usb, vendor, product, channel)
        matches = [item for item in interfaces if item.identity == identity]
        if len(matches) > 1:
            raise RuntimeError(f'Ambiguous USB identity for {target}')
        if not matches:
            if required:
                raise MissingAdapter(f'Missing verified adapter channel for {target}: {identity}')
            continue
        mapping.append((matches[0], target))
    matched_names = {item.name for item, _ in mapping}
    for _, target in mapping:
        if target in by_name and target not in matched_names:
            raise RuntimeError(f'Target {target} is occupied by an unverified interface')
    return mapping


def plan_gimbal_mapping(interfaces):
    """Require the original robot mapping intact before isolating the gimbal."""
    mapping = plan_mapping(interfaces)
    incorrect = [f'{item.name} -> {target}' for item, target in mapping
                 if target != 'can_gimbal' and item.name != target]
    if incorrect:
        raise RuntimeError('--gimbal-only requires original can0-can3 names unchanged: '
                           + ', '.join(incorrect))
    if not any(target == 'can_gimbal' for _, target in mapping):
        raise MissingAdapter('Missing verified gimbal adapter for --gimbal-only')
    return mapping


def apply_gimbal_mapping(mapping, inventory=read_interfaces, run=subprocess.run):
    """Rename only the gimbal; never stage, configure, or change other links."""
    current = plan_gimbal_mapping(inventory())
    if current != mapping:
        raise RuntimeError('Interface inventory changed; no names changed')
    item = next(item for item, target in current if target == 'can_gimbal')
    if item.name == 'can_gimbal':
        return 0
    if item.up:
        raise RuntimeError('Gimbal interface must be DOWN before renaming: ' + item.name)
    run(['/usr/sbin/ip', 'link', 'set', 'dev', item.name, 'name', 'can_gimbal'], check=True)
    final = plan_gimbal_mapping(inventory())
    expected = [(Interface('can_gimbal', entry.ifindex, entry.up, entry.identity)
                 if target == 'can_gimbal' else entry, target)
                for entry, target in current]
    if final != expected:
        raise RuntimeError('Final gimbal name verification failed')
    return 1


def apply_mapping(mapping, inventory=read_interfaces, run=subprocess.run):
    changes = [(item, target) for item, target in mapping if item.name != target]
    if not changes:
        return 0
    # Revalidate the whole snapshot immediately before the first mutation.
    current = inventory()
    if plan_mapping(current) != mapping:
        raise RuntimeError('Interface inventory changed; no names changed')
    active = [item.name for item, _ in mapping if item.up]
    if active:
        raise RuntimeError('All matched interfaces must be DOWN before renaming: ' + ', '.join(active))
    used = {item.name for item in current}
    staged = []
    candidate = 0
    for item, target in changes:
        while f'svttmp{candidate}' in used:
            candidate += 1
        temporary = f'svttmp{candidate}'
        used.add(temporary)
        staged.append((item, temporary, target))

    def rename(item, source, destination):
        fresh = {entry.name: entry for entry in inventory()}
        actual = fresh.get(source)
        if (actual is None or actual.identity != item.identity
                or actual.ifindex != item.ifindex or actual.up):
            raise RuntimeError(f'{source} identity/state changed; refusing further renames')
        if destination in fresh:
            raise RuntimeError(f'{destination} became occupied; refusing further renames')
        run(['/usr/sbin/ip', 'link', 'set', 'dev', source, 'name', destination], check=True)

    # All participants move out of the canN namespace before assigning names.
    # A failed run leaves interfaces DOWN; the next run resolves temporary names
    # by physical identity and can finish the mapping without guessing.
    for item, temporary, _ in staged:
        rename(item, item.name, temporary)
    for item, temporary, target in staged:
        rename(item, temporary, target)
    final = plan_mapping(inventory())
    if any(item.name != target for item, target in final):
        raise RuntimeError('Final CAN name verification failed')
    return len(changes)


@contextmanager
def apply_lock():
    with open('/run/lock/svtrobo-can-names.lock', 'a', encoding='utf-8') as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Another CAN name restore is running') from exc
        yield


def get_mapping(wait_seconds, gimbal_only=False):
    planner = plan_gimbal_mapping if gimbal_only else plan_mapping
    deadline = time.monotonic() + wait_seconds
    while True:
        try:
            return planner(read_interfaces())
        except MissingAdapter:
            if time.monotonic() >= deadline:
                raise
            time.sleep(min(0.2, max(0.0, deadline - time.monotonic())))


def show_mapping(mapping):
    for item, target in mapping:
        print(f'{item.name} -> {target} [{"UP" if item.up else "DOWN"}]')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='validate and print only (default)')
    mode.add_argument('--apply', action='store_true', help='rename verified DOWN interfaces')
    parser.add_argument('--gimbal-only', action='store_true',
                        help='require correct can0-can3 names; rename only the DOWN gimbal')
    parser.add_argument('--wait-seconds', type=float, default=0.0,
                        help='wait for required adapters, e.g. 30 during boot')
    args = parser.parse_args(argv)
    if not 0 <= args.wait_seconds <= 300:
        parser.error('--wait-seconds must be between 0 and 300')
    try:
        if args.apply:
            if os.geteuid() != 0:
                raise RuntimeError('--apply requires root')
            with apply_lock():
                mapping = get_mapping(args.wait_seconds, args.gimbal_only)
                show_mapping(mapping)
                apply = apply_gimbal_mapping if args.gimbal_only else apply_mapping
                count = apply(mapping)
                print(f'Verified mapping; {count} interfaces renamed. No CAN configuration or frames sent.')
        else:
            mapping = get_mapping(args.wait_seconds, args.gimbal_only)
            show_mapping(mapping)
            if args.gimbal_only:
                print('Dry run; --apply renames only the DOWN gimbal; can0-can3 must already be correct.')
            else:
                print('Dry run; --apply requires all matched interfaces DOWN if any name must change.')
        return 0
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f'CAN name restore failed: {exc}. Run --check to inspect; no interfaces were brought UP.',
              file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
