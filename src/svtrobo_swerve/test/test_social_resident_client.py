"""Resident ownership/lifecycle tests: temporary locks, fake clock/processes only.

Real socket construction and the hardware guardian are forbidden. Temporary
flock files retain actual kernel locking semantics without touching robot locks.
"""
from contextlib import ExitStack
import builtins
import copy
import fcntl
import json
import math
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import social_resident_client as resident


class Clock:
    def __init__(self):
        self.value = 1000.
        self.on_sleep = lambda: None

    def now(self):
        return self.value

    def sleep(self, delay):
        self.value += max(delay, .000001)
        self.on_sleep()


class Process:
    def __init__(self):
        self.done = False
        self.signals = []
        self.killed = False
        self.exit_on_signal = False
        self.exit_on_kill = True
        self.waits = []

    def poll(self):
        return 0 if self.done else None

    def send_signal(self, value):
        self.signals.append(value)
        self.done = self.done or self.exit_on_signal

    def kill(self):
        self.killed = True
        self.done = self.done or self.exit_on_kill

    def wait(self, timeout):
        self.waits.append(timeout)
        if not self.done:
            raise subprocess.TimeoutExpired('offline-resident', timeout)
        return 0


class ResidentClientTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.clock = Clock()
        self.input = self.root / 'input.json'
        self.action = self.root / 'first-action'
        self.action.mkdir()
        self.processes, self.launches = [], []
        self.guardian_calls = []
        self.lock_paths = {f'/tmp/svtrobo-{name}.lock': self.root / f'{name}.lock'
                           for name in ('arm-microtrial', 'upper-query')}
        real_open = builtins.open

        def temporary_open(path, *args, **kwargs):
            return real_open(self.lock_paths.get(str(path), path), *args, **kwargs)

        def spawn(*args, **kwargs):
            process = Process()
            self.processes.append(process)
            self.launches.append((args, kwargs))
            return process

        self.stack.enter_context(patch.object(resident.time, 'monotonic', self.clock.now))
        self.stack.enter_context(patch.object(resident.time, 'sleep', self.clock.sleep))
        self.stack.enter_context(patch.object(resident.ipc, 'INPUT', self.input))
        # check_request's default argument captured INPUT at module import;
        # route it explicitly while retaining its real freshness/armed guards.
        check_request = resident.ipc.check_request
        self.stack.enter_context(patch.object(resident.ipc, 'check_request',
            side_effect=lambda request_id: check_request(request_id, input_path=self.input)))
        self.stack.enter_context(patch.object(builtins, 'open', temporary_open))
        self.stack.enter_context(patch.object(resident.subprocess, 'Popen', side_effect=spawn))
        self.stack.enter_context(patch.object(socket, 'socket', side_effect=AssertionError(
            'Hardware/network sockets forbidden in resident client unit tests')))
        self.client = resident.ResidentArmClient(self.root, self.root / 'resident-log')
        self.addCleanup(self.close_client_files)
        self.stack.enter_context(patch.object(self.client, '_guardian', side_effect=AssertionError(
            'Hardware guardian forbidden unless replaced with explicit fake proof')))
        self.write_input()

    def close_client_files(self):
        if self.client.log_handle:
            self.client.log_handle.close()
        self.client.locks.close()

    def write_input(self, **changes):
        values = dict(armed=True, active=True, neutral=True, request_id='first',
                      arm_resident={'owner_id': self.client.owner_id})
        values.update(changes)
        resident.ipc.write(self.input, resident.ipc.stamped(**values))

    def state_record(self, **changes):
        states = {key: dict(status_nibble=1, time=self.clock.value, position_rad=.01,
                            velocity_rad_s=0., reported_torque_Nm=0.,
                            mos_temperature_C=28., rotor_temperature_C=28.)
                  for key in resident.KEYS}
        values = dict(owner_id=self.client.owner_id, phase='holding', holding_confirmed=True,
                      states=states, baseline_rad={key: .01 for key in resident.KEYS},
                      targets_rad={key: .01 for key in resident.KEYS},
                      current_request_id=self.client.command.get('request_id'),
                      request_id=self.client.command.get('request_id'))
        values.update(changes)
        return resident.ipc.stamped(**values)

    def write_state(self, **changes):
        record = self.state_record(**changes)
        resident.ipc.write(self.client.folder / 'state.json', record)
        return record

    def refresh(self):
        self.write_input()
        if self.client.folder:
            self.write_state()

    def start(self, *, state=True):
        self.client.reserve('first', self.write_input)
        process = self.client.begin(self.action, 'first', 'left')
        self.write_input()
        if state:
            self.write_state()
            self.client.require_healthy()
        return process

    def control(self):
        return resident.ipc.read(self.client.folder / 'control.json')

    def before_and_disabled(self):
        before = dict(owner_id=self.client.owner_id,
                      original_watchdogs={key: 0 for key in resident.KEYS},
                      limits={key: [12.5, 10., 28.] for key in resident.KEYS})
        result = dict(owner_id=self.client.owner_id, disabled_confirmed=True,
                      disabled_states={key: dict(status_nibble=0) for key in resident.KEYS},
                      restored_watchdogs=dict(before['original_watchdogs']))
        resident.ipc.write(self.client.folder / 'before.json', before)
        return before, result

    def assert_locked(self):
        for path in self.lock_paths.values():
            for operation in (fcntl.LOCK_SH, fcntl.LOCK_EX):
                with path.open('a') as other:
                    with self.assertRaises(BlockingIOError):
                        fcntl.flock(other, operation | fcntl.LOCK_NB)

    def assert_unlocked(self):
        for path in self.lock_paths.values():
            with path.open('a') as other:
                fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
                fcntl.flock(other, fcntl.LOCK_UN)

    def test_disabled_proof_requires_all_states_originals_and_exact_restoration(self):
        self.start()
        before, good = self.before_and_disabled()
        self.assertTrue(resident.disabled_proof(good, before))
        cases = []
        for field in ('disabled_states', 'restored_watchdogs'):
            bad = copy.deepcopy(good)
            bad[field].pop('can1:7')
            cases.append((bad, before))
        bad = copy.deepcopy(good)
        bad['disabled_states']['can0:1']['status_nibble'] = 1
        cases.append((bad, before))
        bad = copy.deepcopy(good)
        bad['restored_watchdogs']['can0:1'] = 10000
        cases.append((bad, before))
        cases.append((dict(good, cleanup_error='readback failed'), before))
        cases.append((dict(good, disabled_confirmed=False), before))
        incomplete = copy.deepcopy(before)
        incomplete['original_watchdogs'].pop('can0:2')
        cases.append((good, incomplete))
        for result, original in cases:
            with self.subTest(result=result, original=original):
                self.assertFalse(resident.disabled_proof(result, original))

    def test_begin_without_ownership_cannot_launch(self):
        with self.assertRaisesRegex(RuntimeError, 'locks missing'):
            self.client.begin(self.action, 'first', 'left')
        self.assertFalse(self.launches)

    def test_initial_missing_state_has_two_second_grace_only(self):
        self.start(state=False)
        for elapsed in (0., 1.99, 2.):
            self.clock.value = 1000.+elapsed
            self.write_input()
            self.client.require_healthy()
            self.assertFalse(self.client.holding())
        self.clock.value = 1002.001
        self.write_input()
        with self.assertRaises(RuntimeError):
            self.client.require_healthy()
        self.assertIsNotNone(self.client.failure)

    def test_heartbeat_grace_does_not_restart_after_first_valid_state(self):
        self.start()
        (self.client.folder / 'state.json').unlink()
        self.clock.value += .01
        self.write_input()
        with self.assertRaises(RuntimeError):
            self.client.require_healthy()

    def test_wrong_owner_or_stale_state_latches_and_writes_stop_same_tick(self):
        for change in ({'owner_id': 'another-owner'}, {'monotonic_s': 999.7},
                       {'boot_id': 'another-boot'}, {'monotonic_s': 1000.01}):
            with self.subTest(change=change):
                if self.client.proc is None:
                    self.start()
                self.client.failure = None
                self.client.command['mode'] = 'run'
                record = self.state_record()
                record.update(change)
                resident.ipc.write(self.client.folder / 'state.json', record)
                self.client.tick()
                self.assertIsNotNone(self.client.failure)
                self.assertEqual(self.control()['mode'], 'stop')

    def test_fault_state_stops_in_same_tick(self):
        self.start()
        self.client.set_mode('run', 1000.3)
        self.write_state(phase='fault', error='motor fault', holding_confirmed=False)
        self.client.tick()
        self.assertIn('motor fault', self.client.failure)
        self.assertEqual(self.control()['mode'], 'stop')

    def test_stale_f710_disarm_and_missing_input_fail_closed(self):
        self.start()
        for kind in ('stale', 'disarm', 'missing'):
            with self.subTest(kind=kind):
                self.client.failure = None
                self.client.command['mode'] = 'run'
                self.write_input(armed=kind != 'disarm')
                if kind == 'stale':
                    record = resident.ipc.read(self.input)
                    record['monotonic_s'] -= .251
                    resident.ipc.write(self.input, record)
                elif kind == 'missing':
                    self.input.unlink()
                self.client.tick()
                self.assertIsNotNone(self.client.failure)
                self.assertEqual(self.control()['mode'], 'stop')

    def test_matching_stop_token_is_latched_but_not_publicly_acked_before_disable(self):
        self.start()
        self.write_input(arm_resident=dict(owner_id=self.client.owner_id,
                                          stop_token='stop-1', stop_reason='B'))
        self.client.tick()
        self.assertEqual(self.client.stop_token_ack, 'stop-1')
        self.assertEqual(self.control()['mode'], 'stop')
        self.assertIsNone(self.client.public()['stop_token_ack'])
        self.assertFalse(self.client.public()['disabled_confirmed'])

    def test_token_for_other_owner_is_never_acknowledged(self):
        self.start()
        self.write_input(arm_resident=dict(owner_id='old-owner', stop_token='old-token'))
        self.client.tick()
        self.assertIsNone(self.client.stop_token_ack)
        self.assertIsNone(self.client.public()['stop_token_ack'])

    def test_latched_failure_does_not_resume_after_good_heartbeats(self):
        self.start()
        self.write_input(armed=False)
        self.client.tick()
        first_failure = self.client.failure
        self.refresh()
        self.client.tick()
        self.assertEqual(self.client.failure, first_failure)
        self.assertEqual(self.control()['mode'], 'stop')

    def test_dead_process_is_never_considered_healthy(self):
        process = self.start()
        process.done = True
        with self.assertRaisesRegex(RuntimeError, 'exited|not running'):
            self.client.require_healthy()

    def test_holding_requires_fourteen_enabled_joints(self):
        self.start()
        self.assertTrue(self.client.holding())
        for variant in ('missing', 'disabled', 'flag', 'phase'):
            record = self.state_record()
            if variant == 'missing':
                record['states'].pop('can0:2')
            elif variant == 'disabled':
                record['states']['can1:4']['status_nibble'] = 0
            elif variant == 'flag':
                record['holding_confirmed'] = False
            else:
                record['phase'] = 'ready'
            resident.ipc.write(self.client.folder / 'state.json', record)
            with self.subTest(variant=variant):
                self.assertFalse(self.client.holding())

    def test_begin_reuse_requires_hold_proof_not_just_phase_flag(self):
        self.start()
        second = self.root / 'second-action'
        second.mkdir()
        self.write_state(states={})
        previous = self.control()
        with self.assertRaises(RuntimeError):
            self.client.begin(second, 'second', 'right')
        self.assertEqual(self.control()['request_id'], previous['request_id'])
        self.assertEqual(len(self.launches), 1)

    def test_holding_rejects_stale_future_fast_or_displaced_individual_joint(self):
        self.start()
        for key in ('can0:1', 'can0:4', 'can1:7'):
            for field, value in (('time', self.clock.value-.151),
                                 ('time', self.clock.value+.001),
                                 ('velocity_rad_s', .050001),
                                 ('velocity_rad_s', -.050001),
                                 ('position_rad', .01+math.radians(2.001)),
                                 ('position_rad', .01-math.radians(2.001))):
                record = self.state_record()
                record['states'][key][field] = value
                resident.ipc.write(self.client.folder / 'state.json', record)
                with self.subTest(joint=key, field=field, value=value):
                    self.assertFalse(self.client.holding())

    def test_holding_rejects_nonfinite_bool_or_missing_native_velocity(self):
        self.start()
        for field in ('time', 'position_rad', 'velocity_rad_s'):
            for value in (float('nan'), float('inf'), True, None):
                record = self.state_record()
                record['states']['can0:4'][field] = value
                # Deliberately malformed external JSON; production write rejects
                # nonfinite values, but a consumer must also reject them.
                (self.client.folder / 'state.json').write_text(json.dumps(record))
                with self.subTest(field=field, value=value):
                    self.assertFalse(self.client.holding())
        record = self.state_record()
        record['states']['can0:4']['speed_rad_s'] = 0.
        del record['states']['can0:4']['velocity_rad_s']
        resident.ipc.write(self.client.folder / 'state.json', record)
        self.assertFalse(self.client.holding())

    def test_holding_requires_complete_finite_fixed_baseline(self):
        self.start()
        for variant in ('missing', 'nan', 'bool'):
            record = self.state_record()
            if variant == 'missing':
                record['baseline_rad'].pop('can0:4')
            else:
                record['baseline_rad']['can0:4'] = float('nan') if variant == 'nan' else True
            (self.client.folder / 'state.json').write_text(json.dumps(record))
            with self.subTest(variant=variant):
                self.assertFalse(self.client.holding())

    def test_two_actions_reuse_process_owner_and_locks_without_stop(self):
        process = self.start()
        handles = tuple(self.client.lock_handles)
        owner, folder = self.client.owner_id, self.client.folder
        self.assert_locked()
        self.client.set_mode('run', 1000.3)
        self.client.set_mode('hold')
        self.write_state()
        self.assertTrue(self.client.holding())
        self.assert_locked()
        second = self.root / 'second-action'
        second.mkdir()
        self.write_input(request_id='second')
        self.client.reserve('second', self.write_input)
        returned = self.client.begin(second, 'second', 'right')
        self.assertIs(returned, process)
        self.assertEqual(len(self.launches), 1)
        self.assertEqual(self.client.owner_id, owner)
        self.assertEqual(self.client.folder, folder)
        self.assertEqual(tuple(self.client.lock_handles), handles)
        self.assertEqual(self.control()['request_id'], 'second')
        self.assertEqual(self.control()['direction'], 'right')
        self.assertEqual(self.control()['mode'], 'prepare')
        self.assertFalse(process.signals or process.killed or process.waits)
        self.assertEqual(self.launches[0][1]['pass_fds'], tuple(h.fileno() for h in handles))
        self.assert_locked()

    def test_repeated_run_cannot_change_run_start(self):
        self.start()
        self.client.set_mode('run', 1000.3)
        self.client.set_mode('run', 1000.3)
        with self.assertRaisesRegex(RuntimeError, 'run time changed'):
            self.client.set_mode('run', 1000.4)
        self.assertEqual(self.control()['run_start'], 1000.3)

    def test_reservation_timeout_closes_partially_acquired_lock(self):
        real_flock = fcntl.flock

        def busy(handle, operation):
            if getattr(handle, 'name', '') == str(self.lock_paths['/tmp/svtrobo-upper-query.lock']):
                raise BlockingIOError('Offline competing reader')
            return real_flock(handle, operation)

        with patch.object(resident.fcntl, 'flock', side_effect=busy):
            with self.assertRaisesRegex(RuntimeError, 'lock busy'):
                self.client.reserve('first', self.write_input)
        self.assertFalse(self.client.lock_handles)
        self.assert_unlocked()

    def test_stop_without_spawn_proves_no_write_and_releases_reservation(self):
        self.client.reserve('first', self.write_input)
        result = self.client.stop(self.write_input)
        self.assertTrue(result['disabled_confirmed'])
        self.assertTrue(result['no_write'])
        self.assert_unlocked()

    def test_dead_worker_valid_disable_proof_avoids_guardian_and_releases_once(self):
        process = self.start()
        _, proof = self.before_and_disabled()
        resident.ipc.write(self.client.folder / 'result.json', proof)
        process.done = True
        self.write_input(arm_resident=dict(owner_id=self.client.owner_id, stop_token='stop-final'))
        result = self.client.stop(self.write_input)
        self.assertTrue(result['disabled_confirmed'])
        self.assertIsNone(self.client.proc)
        self.assert_unlocked()
        self.assertEqual(self.client.public()['stop_token_ack'], 'stop-final')
        self.assertEqual(self.client.stop(self.write_input), result)
        self.assertFalse(process.signals or process.killed)

    def test_guardian_runs_only_after_kill_wait_proves_writer_dead_with_locks_held(self):
        process = self.start()
        _, proof = self.before_and_disabled()
        self.clock.on_sleep = self.refresh

        def guardian(before):
            self.assertIsNotNone(process.poll())
            self.assertTrue(process.killed)
            self.assertEqual(process.waits, [1.])
            self.assert_locked()
            self.guardian_calls.append(before)
            return proof

        with patch.object(self.client, '_guardian', side_effect=guardian):
            result = self.client.stop(self.write_input)
        self.assertTrue(result['disabled_confirmed'])
        self.assertEqual(len(self.guardian_calls), 1)
        self.assertEqual(process.signals, [signal.SIGTERM])
        self.assert_unlocked()

    def test_wait_timeout_never_allows_guardian_or_releases_locks(self):
        process = self.start()
        self.before_and_disabled()
        process.exit_on_kill = False
        self.clock.on_sleep = self.refresh
        with self.assertRaises(subprocess.TimeoutExpired):
            self.client.stop(self.write_input)
        self.assertFalse(self.client.disabled_confirmed)
        self.assertIsNone(process.poll())
        self.assert_locked()

    def test_invalid_old_owner_result_uses_guardian_after_writer_exit(self):
        process = self.start()
        _, proof = self.before_and_disabled()
        resident.ipc.write(self.client.folder / 'result.json', dict(proof, owner_id='old-owner'))
        process.done = True
        with patch.object(self.client, '_guardian', return_value=proof) as guardian:
            result = self.client.stop(self.write_input)
        guardian.assert_called_once()
        self.assertTrue(result['disabled_confirmed'])

    def test_missing_before_file_only_dead_writer_can_use_no_write_proof(self):
        process = self.start()
        process.done = True
        result = self.client.stop(self.write_input)
        self.assertTrue(result['disabled_confirmed'])
        self.assertTrue(result['no_write'])
        self.assert_unlocked()

    def test_guardian_failure_latches_and_keeps_exclusive_locks(self):
        process = self.start()
        self.before_and_disabled()
        process.done = True
        with patch.object(self.client, '_guardian', side_effect=RuntimeError('watchdog restore failed')):
            result = self.client.stop(self.write_input)
        self.assertFalse(result['disabled_confirmed'])
        self.assertIn('watchdog restore failed', result['cleanup_error'])
        self.assertFalse(self.client.disabled_confirmed)
        self.assertIs(self.client.proc, process)
        self.assert_locked()
        self.assertFalse(self.client.public()['disabled_confirmed'])
        self.assertIsNone(self.client.public()['stop_token_ack'])
        with self.assertRaises(RuntimeError):
            self.client.require_healthy()

    def test_guardian_boolean_without_full_state_restore_evidence_is_rejected(self):
        process = self.start()
        self.before_and_disabled()
        process.done = True
        with patch.object(self.client, '_guardian', return_value={'disabled_confirmed': True}):
            result = self.client.stop(self.write_input)
        self.assertFalse(result['disabled_confirmed'])
        self.assertIn('unconfirmed', result['cleanup_error'])
        self.assert_locked()

    def test_guardian_entry_rejects_live_writer_before_any_hardware_constructor(self):
        self.start()
        before, _ = self.before_and_disabled()
        with self.assertRaisesRegex(RuntimeError, 'dead resident'):
            resident.ResidentArmClient._guardian(self.client, before)

    def test_guardian_entry_rejects_absent_retained_locks(self):
        process = self.start()
        before, _ = self.before_and_disabled()
        process.done = True
        self.client.locks.close()
        self.client.lock_handles = []
        with self.assertRaisesRegex(RuntimeError, 'ownership locks'):
            resident.ResidentArmClient._guardian(self.client, before)

    def test_abort_new_reservation_after_previous_disable_releases_unused_locks(self):
        process = self.start()
        _, proof = self.before_and_disabled()
        resident.ipc.write(self.client.folder / 'result.json', proof)
        process.done = True
        self.assertTrue(self.client.stop(self.write_input)['disabled_confirmed'])
        self.assert_unlocked()
        self.write_input(request_id='second')
        self.client.reserve('second', lambda: self.write_input(request_id='second'))
        self.assert_locked()
        # B/cancel before begin(): no new resident or hardware write exists.
        result = self.client.stop(self.write_input)
        self.assertTrue(result['disabled_confirmed'])
        self.assertEqual(len(self.launches), 1)
        self.assertFalse(self.client.lock_handles)
        self.assert_unlocked()

    def test_tick_lease_write_error_latches_failure_and_stop_without_unlocking(self):
        self.start()
        self.client.set_mode('run', 1000.3)
        with patch.object(self.client, '_write_control', side_effect=OSError('disk full')):
            self.client.tick()
            self.assertIn('lease write failed', self.client.failure)
            self.assertIn('disk full', self.client.failure)
            self.assertEqual(self.client.command['mode'], 'stop')
            self.assertFalse(self.client.public()['disabled_confirmed'])
            self.assertIsNone(self.client.public()['stop_token_ack'])
            self.assert_locked()
            with self.assertRaisesRegex(RuntimeError, 'lease write failed'):
                self.client.require_healthy()
        # Restored storage may publish the stop, but cannot clear the fault or
        # resume the preceding trajectory merely because a write now succeeds.
        self.client.tick()
        self.assertEqual(self.control()['mode'], 'stop')
        self.assertIn('disk full', self.client.failure)
        self.assert_locked()

    def test_stop_lease_write_failure_still_kills_and_keeps_unproved_locks(self):
        process = self.start()
        self.before_and_disabled()
        self.clock.on_sleep = self.refresh

        def incomplete_guardian(before):
            self.assertIsNotNone(process.poll())
            self.assertTrue(process.killed)
            self.assertEqual(process.waits, [1.])
            self.assert_locked()
            return {'disabled_confirmed': True}  # No all-joint/restore proof.

        with patch.object(self.client, '_write_control', side_effect=OSError('read-only filesystem')):
            with patch.object(self.client, '_guardian', side_effect=incomplete_guardian) as guardian:
                result = self.client.stop(self.write_input)
        guardian.assert_called_once()
        self.assertEqual(process.signals, [signal.SIGTERM])
        self.assertTrue(process.killed)
        self.assertEqual(self.client.command['mode'], 'stop')
        self.assertIn('stop lease write failed', self.client.failure)
        self.assertFalse(result['disabled_confirmed'])
        self.assertIn('unconfirmed', result['cleanup_error'])
        self.assertFalse(self.client.disabled_confirmed)
        self.assert_locked()

    def test_stop_heartbeat_error_cannot_interrupt_worker_disable_proof_cleanup(self):
        process = self.start()
        _, proof = self.before_and_disabled()
        began = self.clock.value
        pulses = []

        def failing_heartbeat():
            pulses.append(self.clock.value)
            self.assert_locked()
            raise OSError('public heartbeat output unavailable')

        def progress_worker():
            self.refresh()
            if self.clock.value-began >= .08:
                resident.ipc.write(self.client.folder / 'result.json', proof)
                process.done = True

        self.clock.on_sleep = progress_worker
        result = self.client.stop(failing_heartbeat)
        self.assertGreaterEqual(len(pulses), 3)
        self.assertTrue(result['disabled_confirmed'])
        self.assertTrue(resident.disabled_proof(result, resident.ipc.read(self.client.folder / 'before.json')))
        self.assertTrue(process.done)
        self.assertFalse(process.signals or process.killed)
        self.assertIsNone(self.client.proc)
        self.assertTrue(self.client.public()['disabled_confirmed'])
        self.assert_unlocked()


if __name__ == '__main__':
    unittest.main()
