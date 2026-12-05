"""Offline tests: fake inventories and rename command runner, no hardware I/O."""
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import restore_can_names as adapter


def fixture(shifted=True, gimbal=True, up=()):
    result = []
    for index, spec in enumerate(adapter.EXPECTED):
        target, usb, vendor, product, channel, required = spec
        if not required and not gimbal:
            continue
        name = ('can0' if index == 4 else f'can{index + 1}') if shifted else target
        result.append(adapter.Interface(name, index + 3, name in up, (usb, vendor, product, channel)))
    return result


def hotplug_fixture(gimbal_up=False):
    interfaces = fixture(shifted=False, up=('can0', 'can1'))
    interfaces[-1] = replace(interfaces[-1], name='can4', up=gimbal_up)
    return interfaces


class FakeNetwork:
    def __init__(self, interfaces):
        self.interfaces = {item.name: item for item in interfaces}
        self.calls = []

    def inventory(self):
        return sorted(self.interfaces.values(), key=lambda item: item.name)

    def run(self, command, check):
        self.calls.append(command)
        assert check is True
        assert command[:4] == ['/usr/sbin/ip', 'link', 'set', 'dev']
        assert command[5] == 'name' and len(command) == 7
        source, target = command[4], command[6]
        assert target not in self.interfaces
        item = self.interfaces.pop(source)
        assert not item.up
        self.interfaces[target] = replace(item, name=target)


class RestoreNamesTests(unittest.TestCase):
    def setUp(self):
        guard = patch.object(adapter.subprocess, 'run', side_effect=AssertionError('real commands forbidden'))
        guard.start()
        self.addCleanup(guard.stop)

    def test_shifted_identity_mapping(self):
        mapping = adapter.plan_mapping(fixture())
        self.assertEqual([(item.name, target) for item, target in mapping],
                         [('can1', 'can0'), ('can2', 'can1'), ('can3', 'can2'),
                          ('can4', 'can3'), ('can0', 'can_gimbal')])

    def test_optional_gimbal_can_be_absent(self):
        mapping = adapter.plan_mapping(fixture(shifted=False, gimbal=False))
        self.assertEqual(len(mapping), 4)

    def test_missing_wrong_identity_and_ambiguity_are_rejected(self):
        good = fixture()
        variants = [good[1:], good + [replace(good[0], name='can9')]]
        for field, value in ((0, 'different/usb/path'), (1, '1234'), (2, '000c'), (3, 9)):
            identity = list(good[0].identity)
            identity[field] = value
            variants.append([replace(good[0], identity=tuple(identity))] + good[1:])
        for inventory in variants:
            with self.subTest(inventory=inventory), self.assertRaises(RuntimeError):
                adapter.plan_mapping(inventory)

    def test_unknown_target_occupant_rejected_before_mutation(self):
        interfaces = fixture() + [adapter.Interface('can_gimbal', 90, False, None)]
        with self.assertRaisesRegex(RuntimeError, 'unverified'):
            adapter.plan_mapping(interfaces)

    def test_correct_names_are_idempotent_while_up(self):
        interfaces = fixture(shifted=False, up=('can0', 'can1', 'can2', 'can3', 'can_gimbal'))
        fake = FakeNetwork(interfaces)
        self.assertEqual(adapter.apply_mapping(adapter.plan_mapping(interfaces), fake.inventory, fake.run), 0)
        self.assertEqual(fake.calls, [])

    def test_any_matched_up_blocks_entire_rename(self):
        fake = FakeNetwork(fixture(up=('can0',)))
        with self.assertRaisesRegex(RuntimeError, 'DOWN'):
            adapter.apply_mapping(adapter.plan_mapping(fake.inventory()), fake.inventory, fake.run)
        self.assertEqual(fake.calls, [])

    def test_gimbal_only_renames_once_and_preserves_active_originals(self):
        fake = FakeNetwork(hotplug_fixture())
        originals = {name: fake.interfaces[name] for name in ('can0', 'can1', 'can2', 'can3')}
        unrelated = adapter.Interface('eth0', 100, True, None)
        fake.interfaces[unrelated.name] = unrelated
        mapping = adapter.plan_gimbal_mapping(fake.inventory())
        self.assertEqual(adapter.apply_gimbal_mapping(mapping, fake.inventory, fake.run), 1)
        self.assertEqual(fake.calls,
                         [['/usr/sbin/ip', 'link', 'set', 'dev', 'can4', 'name', 'can_gimbal']])
        self.assertEqual({name: fake.interfaces[name] for name in originals}, originals)
        self.assertEqual(fake.interfaces['eth0'], unrelated)
        self.assertEqual(fake.interfaces['can_gimbal'].identity, hotplug_fixture()[-1].identity)

    def test_full_restore_still_rejects_gimbal_hotplug_while_originals_up(self):
        fake = FakeNetwork(hotplug_fixture())
        with self.assertRaisesRegex(RuntimeError, 'All matched interfaces must be DOWN'):
            adapter.apply_mapping(adapter.plan_mapping(fake.inventory()), fake.inventory, fake.run)
        self.assertEqual(fake.calls, [])

    def test_gimbal_only_is_idempotent_when_already_named_and_up(self):
        fake = FakeNetwork(fixture(shifted=False, up=('can0', 'can1', 'can_gimbal')))
        self.assertEqual(adapter.apply_gimbal_mapping(
            adapter.plan_gimbal_mapping(fake.inventory()), fake.inventory, fake.run), 0)
        self.assertEqual(fake.calls, [])

    def test_gimbal_only_requires_gimbal_down_for_rename(self):
        fake = FakeNetwork(hotplug_fixture(gimbal_up=True))
        with self.assertRaisesRegex(RuntimeError, 'Gimbal interface must be DOWN'):
            adapter.apply_gimbal_mapping(
                adapter.plan_gimbal_mapping(fake.inventory()), fake.inventory, fake.run)
        self.assertEqual(fake.calls, [])

    def test_gimbal_only_refuses_to_repair_shifted_original_names(self):
        fake = FakeNetwork(fixture())
        with self.assertRaisesRegex(RuntimeError, 'original can0-can3 names unchanged'):
            adapter.plan_gimbal_mapping(fake.inventory())
        with self.assertRaisesRegex(RuntimeError, 'original can0-can3 names unchanged'):
            adapter.apply_gimbal_mapping(adapter.plan_mapping(fake.inventory()), fake.inventory, fake.run)
        self.assertEqual(fake.calls, [])

    def test_gimbal_only_requires_verified_originals_and_present_gimbal(self):
        good = hotplug_fixture()
        variants = [good[1:], good[:-1]]
        for index in (0, 4):
            for field, value in ((0, 'different/usb/path'), (1, '1234'), (2, 'ffff'), (3, 9)):
                identity = list(good[index].identity)
                identity[field] = value
                changed = list(good)
                changed[index] = replace(good[index], identity=tuple(identity))
                variants.append(changed)
        for interfaces in variants:
            with self.subTest(interfaces=interfaces), self.assertRaises(adapter.MissingAdapter):
                adapter.plan_gimbal_mapping(interfaces)

    def test_gimbal_only_rejects_ambiguity_and_occupied_destination(self):
        good = hotplug_fixture()
        variants = [good + [replace(good[-1], name='can9')],
                    good + [adapter.Interface('can_gimbal', 100, False, None)]]
        for interfaces in variants:
            with self.subTest(interfaces=interfaces), self.assertRaises(RuntimeError):
                adapter.plan_gimbal_mapping(interfaces)

    def test_gimbal_only_revalidates_before_mutation(self):
        for name, changes in (('can4', {'up': True}), ('can4', {'ifindex': 99}),
                              ('can0', {'ifindex': 99}), ('can0', {'identity': None})):
            with self.subTest(name=name, changes=changes):
                fake = FakeNetwork(hotplug_fixture())
                mapping = adapter.plan_gimbal_mapping(fake.inventory())
                fake.interfaces[name] = replace(fake.interfaces[name], **changes)
                with self.assertRaises(RuntimeError):
                    adapter.apply_gimbal_mapping(mapping, fake.inventory, fake.run)
                self.assertEqual(fake.calls, [])

    def test_gimbal_only_failure_never_changes_originals(self):
        fake = FakeNetwork(hotplug_fixture())
        before = fake.inventory()

        def fail_rename(command, check):
            raise subprocess.CalledProcessError(1, command)

        with self.assertRaises(subprocess.CalledProcessError):
            adapter.apply_gimbal_mapping(
                adapter.plan_gimbal_mapping(before), fake.inventory, fail_rename)
        self.assertEqual(fake.inventory(), before)

    def test_gimbal_only_detects_failed_final_verification(self):
        fake = FakeNetwork(hotplug_fixture())
        with self.assertRaisesRegex(RuntimeError, 'Final gimbal name verification failed'):
            adapter.apply_gimbal_mapping(
                adapter.plan_gimbal_mapping(fake.inventory()), fake.inventory, lambda *args, **kwargs: None)

    def test_two_phase_rename_and_existing_temporary_name_collision(self):
        unrelated = adapter.Interface('svttmp0', 100, True, None)
        fake = FakeNetwork(fixture() + [unrelated])
        changed = adapter.apply_mapping(adapter.plan_mapping(fake.inventory()), fake.inventory, fake.run)
        self.assertEqual(changed, 5)
        self.assertEqual(len(fake.calls), 10)
        self.assertTrue(all(call[6].startswith('svttmp') for call in fake.calls[:5]))
        self.assertNotIn('svttmp0', [call[6] for call in fake.calls])
        self.assertEqual(fake.interfaces['svttmp0'], unrelated)
        self.assertTrue(all(item.name == target for item, target in adapter.plan_mapping(fake.inventory())))

    def test_inventory_change_before_apply_makes_no_changes(self):
        fake = FakeNetwork(fixture())
        mapping = adapter.plan_mapping(fake.inventory())
        fake.interfaces['can4'] = replace(fake.interfaces['can4'], ifindex=99)
        with self.assertRaisesRegex(RuntimeError, 'inventory changed'):
            adapter.apply_mapping(mapping, fake.inventory, fake.run)
        self.assertEqual(fake.calls, [])

    def test_interface_becoming_up_before_rename_is_rejected(self):
        fake = FakeNetwork(fixture())
        mapping = adapter.plan_mapping(fake.inventory())
        calls = 0

        def inventory():
            nonlocal calls
            calls += 1
            if calls == 2:
                fake.interfaces['can1'] = replace(fake.interfaces['can1'], up=True)
            return fake.inventory()

        with self.assertRaisesRegex(RuntimeError, 'identity/state changed'):
            adapter.apply_mapping(mapping, inventory, fake.run)
        self.assertEqual(fake.calls, [])

    def test_interrupted_rename_is_recoverable_by_identity(self):
        fake = FakeNetwork(fixture())

        def fail_second(command, check):
            if len(fake.calls) == 1:
                raise subprocess.CalledProcessError(1, command)
            fake.run(command, check)

        with self.assertRaises(subprocess.CalledProcessError):
            adapter.apply_mapping(adapter.plan_mapping(fake.inventory()), fake.inventory, fail_second)
        adapter.apply_mapping(adapter.plan_mapping(fake.inventory()), fake.inventory, fake.run)
        self.assertTrue(all(item.name == target for item, target in adapter.plan_mapping(fake.inventory())))

    def test_read_sysfs_uses_full_usb_path_channel_and_admin_up_flag(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            devices = root / 'devices'
            net = root / 'class/net'
            net.mkdir(parents=True)
            _, usb, vendor, product, channel, _ = adapter.EXPECTED[0]
            interface = devices / usb
            node = interface / 'net/can7'
            node.mkdir(parents=True)
            for name, value in {'type': '280', 'dev_id': hex(channel), 'ifindex': '42', 'flags': '0x40081'}.items():
                (node / name).write_text(value)
            (interface.parent / 'idVendor').write_text(vendor)
            (interface.parent / 'idProduct').write_text(product)
            (net / 'can7').symlink_to(node, target_is_directory=True)
            observed = adapter.read_interfaces(net, devices)
            self.assertEqual(observed, [adapter.Interface('can7', 42, True, (usb, vendor, product, channel))])

    def test_cli_default_is_read_only(self):
        with patch.object(adapter, 'read_interfaces', return_value=fixture()), \
                patch.object(adapter, 'apply_mapping', side_effect=AssertionError('must remain dry')), \
                patch('builtins.print'):
            self.assertEqual(adapter.main([]), 0)
            self.assertEqual(adapter.main(['--check']), 0)

    def test_cli_gimbal_only_default_is_read_only(self):
        with patch.object(adapter, 'read_interfaces', return_value=hotplug_fixture()), \
                patch.object(adapter, 'apply_mapping', side_effect=AssertionError('must remain dry')), \
                patch.object(adapter, 'apply_gimbal_mapping', side_effect=AssertionError('must remain dry')), \
                patch('builtins.print'):
            self.assertEqual(adapter.main(['--gimbal-only']), 0)
            self.assertEqual(adapter.main(['--gimbal-only', '--check']), 0)

    def test_cli_gimbal_only_apply_uses_only_scoped_renamer(self):
        with patch.object(adapter, 'read_interfaces', return_value=hotplug_fixture()), \
                patch.object(adapter.os, 'geteuid', return_value=0), \
                patch.object(adapter, 'apply_lock', return_value=nullcontext()), \
                patch.object(adapter, 'apply_mapping', side_effect=AssertionError('full rename forbidden')), \
                patch.object(adapter, 'apply_gimbal_mapping', return_value=1) as apply, \
                patch('builtins.print'):
            self.assertEqual(adapter.main(['--gimbal-only', '--apply']), 0)
            apply.assert_called_once_with(adapter.plan_gimbal_mapping(hotplug_fixture()))

    def test_gimbal_only_waits_for_gimbal_without_changing_full_boot_optional_behavior(self):
        with patch.object(adapter, 'read_interfaces', side_effect=[fixture(shifted=False, gimbal=False),
                                                                 hotplug_fixture()]), \
                patch.object(adapter.time, 'monotonic', return_value=10), \
                patch.object(adapter.time, 'sleep') as sleep:
            self.assertEqual(len(adapter.get_mapping(30, gimbal_only=True)), 5)
            sleep.assert_called_once_with(0.2)

    def test_boot_wait_retries_only_missing_required_adapter(self):
        with patch.object(adapter, 'read_interfaces', side_effect=[fixture()[1:], fixture()]), \
                patch.object(adapter.time, 'monotonic', return_value=10), \
                patch.object(adapter.time, 'sleep') as sleep:
            self.assertEqual(len(adapter.get_mapping(30)), 5)
            sleep.assert_called_once_with(0.2)
        invalid = fixture() + [adapter.Interface('can_gimbal', 90, False, None)]
        with patch.object(adapter, 'read_interfaces', return_value=invalid), \
                patch.object(adapter.time, 'sleep') as sleep:
            with self.assertRaisesRegex(RuntimeError, 'unverified'):
                adapter.get_mapping(30)
            sleep.assert_not_called()

    def test_boot_wait_stops_at_deadline(self):
        with patch.object(adapter, 'read_interfaces', return_value=fixture()[1:]), \
                patch.object(adapter.time, 'monotonic', side_effect=[10, 40]), \
                patch.object(adapter.time, 'sleep') as sleep:
            with self.assertRaises(adapter.MissingAdapter):
                adapter.get_mapping(30)
            sleep.assert_not_called()


if __name__ == '__main__':
    unittest.main()
