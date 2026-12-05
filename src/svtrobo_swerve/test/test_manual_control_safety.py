"""Offline regressions. No ROS nodes, sockets or real input devices are opened."""
import importlib.util
from pathlib import Path
import struct
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE = PACKAGE.parents[1]


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


Gate = module(PACKAGE / 'teleop/f710/f710_safety.py', 'gate').ArmingGate
State = module(PACKAGE / 'scripts/base_session_guard.py', 'guard').SessionState
stop_hubs = module(PACKAGE / 'scripts/hub_stop.py', 'stop').stop_hubs
installer = module(WORKSPACE / 'scripts/install_base_autostart.py', 'installer')


class GateTests(unittest.TestCase):
    def arm(self, gate):
        self.assertFalse(gate.update(True, 1, 0, 0, True))
        self.assertFalse(gate.update(True, 1, 0, 0, True))
        self.assertFalse(gate.update(True, 1, 1, 0, True))
        self.assertTrue(gate.armed)

    def test_single_a_stays_armed_after_release(self):
        gate = Gate()
        self.arm(gate)
        self.assertTrue(gate.update(True, 1, 0, 0, False))
        self.assertTrue(gate.update(True, 1, 0, 0, False))

    def test_held_a_at_boot_never_arms(self):
        gate = Gate()
        for _ in range(20):
            self.assertFalse(gate.update(True, 1, 1, 0, True))
        self.assertFalse(gate.armed)
        self.assertFalse(gate.update(True, 1, 0, 0, True))
        self.assertFalse(gate.update(True, 1, 1, 0, True))
        self.assertTrue(gate.update(True, 1, 0, 0, False))

    def test_deflected_stick_cannot_arm(self):
        gate = Gate()
        gate.update(True, 1, 0, 0, True)
        gate.update(True, 1, 0, 0, True)
        self.assertFalse(gate.update(True, 1, 1, 0, False))
        self.assertFalse(gate.armed)

    def test_b_wins_and_requires_neutral_then_new_a(self):
        gate = Gate()
        self.arm(gate)
        self.assertFalse(gate.update(True, 1, 1, 1, True))
        self.assertFalse(gate.update(True, 1, 1, 0, True))
        self.assertFalse(gate.update(True, 1, 0, 0, False))
        self.assertFalse(gate.update(True, 1, 1, 0, False))
        self.assertFalse(gate.update(True, 1, 0, 0, True))
        self.assertFalse(gate.update(True, 1, 1, 0, True))
        self.assertTrue(gate.update(True, 1, 0, 0, False))

    def test_disconnect_and_reconnect_do_not_resume(self):
        gate = Gate()
        self.arm(gate)
        self.assertFalse(gate.update(False, 1, 1, 0, False))
        self.assertFalse(gate.update(True, 2, 1, 0, False))
        self.assertFalse(gate.update(True, 2, 1, 0, True))
        self.assertFalse(gate.update(True, 2, 0, 0, True))
        self.assertFalse(gate.update(True, 2, 1, 0, True))
        self.assertTrue(gate.update(True, 2, 0, 0, False))

    def test_deadman_mode_still_requires_a(self):
        gate = Gate(require_deadman=True)
        self.arm(gate)
        self.assertFalse(gate.update(True, 1, 0, 0, False))
        self.assertTrue(gate.update(True, 1, 1, 0, False))


class GuardTests(unittest.TestCase):
    def healthy(self, now=10):
        s = State(0)
        s.faults = {1: 0, 2: 0}
        s.currents = {1: [0, 0], 2: [0, 0]}
        s.last_hub = {1: now, 2: now}
        s.last_current = {1: now, 2: now}
        s.last_steer = dict.fromkeys((101, 102, 103, 104), now)
        s.last_teleop = s.last_command = now
        return s

    def test_idle_and_unlimited_session(self):
        s = self.healthy(36000)
        self.assertIsNone(s.reason(36000))

    def test_stale_commands_stop_motion(self):
        s = self.healthy()
        s.command = [0.2, 0, 0]
        s.last_command = 9
        self.assertEqual(s.reason(10), 'COMMAND_STREAM_TIMEOUT')

    def test_faults_and_stale_hardware(self):
        for key, value, expected in (
            ('faults', {1: 8, 2: 0}, 'HUB_FAULT'),
            ('steer_fault', {101: 1}, 'STEERING_FAULT'),
            ('last_hub', {1: 8, 2: 10}, 'HUB_FEEDBACK_TIMEOUT'),
            ('last_steer', {101: 8, 102: 10, 103: 10, 104: 10}, 'STEERING_FEEDBACK_TIMEOUT'),
            ('last_teleop', 7, 'TELEOP_HEARTBEAT_TIMEOUT'),
        ):
            with self.subTest(key=key):
                s = self.healthy()
                setattr(s, key, value)
                self.assertEqual(s.reason(10), expected)

    def test_current_limits_with_transient_recovery(self):
        s = self.healthy()
        s.currents[2] = [7, 0]
        self.assertIsNone(s.reason(10))
        s.currents[2] = [1, 0]
        self.assertIsNone(s.reason(10.3))
        s.currents[2] = [7, 0]
        self.assertIsNone(s.reason(10.4))
        self.assertEqual(s.reason(10.91), 'CURRENT_AT_LEAST_6A_FOR_0.5S')
        s = self.healthy()
        s.currents[1] = [-12, 0]
        self.assertEqual(s.reason(10), 'CURRENT_AT_LEAST_12A')

    def test_stop_attempts_both_hubs_after_partial_failure(self):
        writes = []
        def sdo(n, index, sub, value=None):
            if value is not None:
                writes.append((n, index, value))
                self.assertFalse(any(value))
                if n == 1 and index == 0x60ff:
                    raise RuntimeError('simulated bus error')
            return struct.pack('<hh', 0, 0)
        self.assertTrue(stop_hubs(sdo, sleep=lambda _: None))
        self.assertEqual([(n, i) for n, i, _ in writes],
                         [(1, 0x60ff), (2, 0x60ff), (1, 0x6040), (2, 0x6040)])


class DeploymentTests(unittest.TestCase):
    def test_user_migration_backs_up_and_does_not_start_services(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder) / 'home'
            workspace = Path(folder) / 'ws'
            (home / '.config/autostart').mkdir(parents=True)
            (home / '.config/svtrobo').mkdir(parents=True)
            inhibit = home / '.config/svtrobo/boot-inhibit'
            inhibit.write_text('Previous maintenance session\n')
            (workspace / 'deploy/systemd').mkdir(parents=True)
            for p in (WORKSPACE / 'deploy/systemd').glob('*.in'):
                (workspace / 'deploy/systemd' / p.name).write_bytes(p.read_bytes())
            legacy = '#!/bin/bash\necho old-control\n'
            (home / 't_launch.sh').write_text(legacy)
            (home / '.bashrc').write_text('source ~/svtrobo_ws/install/setup.bash\n')
            (home / '.config/autostart/t_launch.sh.desktop').write_text(
                '[Desktop Entry]\nHidden=false\nX-GNOME-Autostart-enabled=true\n')
            account = SimpleNamespace(pw_name='robot', pw_dir=str(home), pw_uid=12345, pw_gid=12345)
            with patch.object(installer.pwd, 'getpwnam', return_value=account), \
                 patch.object(installer.grp, 'getgrgid', return_value=SimpleNamespace(gr_name='robot')), \
                 patch.object(installer.os, 'geteuid', return_value=12345), \
                 patch.object(installer.subprocess, 'run') as run, \
                 patch('sys.argv', ['installer', '--user-only', '--workspace', str(workspace)]):
                installer.main()
                self.assertFalse(inhibit.exists())
                installer.main()
                run.assert_not_called()
            self.assertFalse(inhibit.exists())
            self.assertNotIn('echo old-control', (home / 't_launch.sh').read_text())
            self.assertIn('Hidden=true', (home / '.config/autostart/t_launch.sh.desktop').read_text())
            self.assertNotIn('source ~/svtrobo_ws', (home / '.bashrc').read_text())
            backups = list((workspace / 'log').glob('autostart_backup_*/*t_launch.sh'))
            self.assertTrue(any(p.read_text() == legacy for p in backups))
            backups = list((workspace / 'log').glob('autostart_backup_*/*boot-inhibit'))
            self.assertEqual([p.read_text() for p in backups], ['Previous maintenance session\n'])
            unit = (workspace / 'deploy/generated/svtrobo-base.service').read_text()
            self.assertIn('Restart=no', unit)
            self.assertIn('ExecStopPost=', unit)
            for unit in (workspace / 'deploy/generated').glob('*.service'):
                self.assertNotIn('boot-inhibit', unit.read_text())

    def test_system_install_enables_without_restarting_or_replaying_input(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder)
            account = SimpleNamespace(pw_name='robot', pw_dir=str(home), pw_uid=0, pw_gid=0)
            with patch.object(installer.pwd, 'getpwnam', return_value=account), \
                 patch.object(installer.grp, 'getgrgid', return_value=SimpleNamespace(gr_name='robot')), \
                 patch.object(installer.os, 'geteuid', return_value=0), \
                 patch.object(installer.Path, 'write_text'), \
                 patch.object(installer.Path, 'chmod'), \
                 patch.object(installer.Path, 'mkdir'), \
                 patch.object(installer.Path, 'is_file', return_value=False), \
                 patch.object(installer.shutil, 'copyfile'), \
                 patch.object(installer.subprocess, 'run') as run, \
                 patch('sys.argv', ['installer', '--workspace', str(WORKSPACE)]):
                installer.main()
            self.assertEqual([c.args[0] for c in run.call_args_list], [
                ['udevadm', 'control', '--reload-rules'],
                ['systemctl', 'daemon-reload'],
                ['systemctl', 'enable', 'svtrobo-base.service'],
            ])


if __name__ == '__main__':
    unittest.main()
