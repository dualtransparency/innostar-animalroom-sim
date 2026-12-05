"""Resident coordinator orchestration; no sockets, real processes or service I/O."""
from contextlib import ExitStack
import builtins
from pathlib import Path
import signal
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import social_motion_coordinator as coordinator
import social_session as ipc
from test_social_coordinator import DistanceFeedback, distance_odometry


class Process:
    def __init__(self):
        self.done = False
        self.signals = []
        self.killed = False

    def poll(self):
        return 0 if self.done else None

    def send_signal(self, sig):
        self.signals.append(sig)
        self.done = True

    def kill(self):
        self.killed = self.done = True

    def wait(self, timeout):
        return self.poll()


class Resident:
    """Process/IPC boundary double; coordinator itself runs its real event loop."""
    def __init__(self, events):
        self.events = events
        self.proc = None
        self.folder = None
        self.lock_handles = []
        self.owner_id = 'resident-owner'
        self.failure = None
        self.disabled_confirmed = False
        self.phase = 'holding'
        self.command = {'mode': 'hold'}
        self.spawn_count = self.stop_count = self.tick_count = self.hold_count = 0
        self.fail_hold_at = None
        self.stop_confirmed = True

    def reserve(self, request_id, heartbeat):
        self.events.append(('reserve', request_id))
        heartbeat()

    def begin(self, folder, request_id, direction):
        if self.proc is None:
            self.proc = Process()
            self.spawn_count += 1
        self.phase = 'ready'
        self.command = {'mode': 'prepare'}
        self.events.append(('begin', request_id, self.proc))
        ipc.write(folder/'arms_state.json', ipc.stamped(phase='ready'))
        return self.proc

    def tick(self):
        self.tick_count += 1
        self.events.append(('tick', self.tick_count))

    def require_healthy(self):
        if self.failure:
            raise RuntimeError(self.failure)

    def set_mode(self, mode, run_start=None):
        self.events.append(('mode', mode))
        self.command = {'mode': mode, 'run_start': run_start}
        self.phase = 'holding' if mode == 'hold' else mode

    def holding(self):
        self.hold_count += 1
        self.events.append(('holding', self.hold_count))
        if self.fail_hold_at is not None and self.hold_count >= self.fail_hold_at:
            raise RuntimeError('Resident heartbeat stale or wrong owner')
        self.require_healthy()
        return self.phase == 'holding'

    def public(self):
        return dict(owner_id=self.owner_id, phase=self.phase,
                    feedback_monotonic_s=coordinator.time.monotonic(),
                    disabled_confirmed=self.disabled_confirmed, stop_token_ack=None)

    def stop(self, heartbeat):
        self.stop_count += 1
        self.events.append(('resident_stop', self.stop_count))
        heartbeat()
        if self.proc is not None:
            self.proc.done = True
        self.disabled_confirmed = self.stop_confirmed
        self.phase = 'disabled' if self.stop_confirmed else 'fault'
        self.failure = None
        self.proc = None
        return dict(disabled_confirmed=self.stop_confirmed)


class ResidentCoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.folder = Path(self.temp.name)
        self.patches = ExitStack()
        self.patches.enter_context(patch.object(coordinator, 'STOPPED', False))
        self.patches.enter_context(patch.object(coordinator, 'RESIDENT', None))
        self.patches.enter_context(patch.object(socket, 'socket', side_effect=AssertionError('Hardware forbidden')))
        self.patches.enter_context(patch.object(coordinator.subprocess, 'Popen',
                                              side_effect=AssertionError('Real process forbidden')))
        self.patches.enter_context(patch.object(coordinator, 'BaseMotionMonitor',
                                              side_effect=AssertionError('Real CAN monitor forbidden')))
        self.patches.enter_context(patch.object(coordinator, 'recover_arm',
                                              side_effect=AssertionError('Real disable forbidden')))
        self.patches.enter_context(patch.object(coordinator.ResidentArmClient, '_guardian',
                                              side_effect=AssertionError('Real guardian forbidden')))

    def tearDown(self):
        for owner in coordinator.FAULT_OWNERS:
            owner.close()
        coordinator.FAULT_OWNERS.clear()
        self.patches.close()
        self.temp.cleanup()

    @staticmethod
    def harmless_open(path, *args, **kwargs):
        if str(path).startswith('/tmp/svtrobo-'):
            return tempfile.TemporaryFile(mode='w+')
        return builtins.open(path, *args, **kwargs)

    def run_session(self, *, count=1, hand_freeze=True, final_base_stop=True,
                    fail_hold_at=None, cancelled=False, resident_stop=True,
                    distance_reached_at=.08, distance_failure_at=None, missing_odometry=False):
        events, processes, clock = [], {}, [100.]
        resident = Resident(events)
        resident.fail_hold_at, resident.stop_confirmed = fail_hold_at, resident_stop
        original_read, original_write = ipc.read, ipc.write

        class Monitor:
            error = None
            def open(self):
                return self
            def close(self):
                pass
            def poll(self):
                pass
            def snapshot(self):
                return dict(distance_estimate_m=.26, observed_wheel_travel_min_m=.25)
            def health(self, stationary=False):
                events.append(('health', stationary))
                return self.snapshot()
            def reset_distance(self):
                pass

        def popen(argv, **kwargs):
            part = argv[argv.index('--part')+1]
            self.assertEqual(part, 'hands', 'Resident mode must never launch transient arm writer')
            path = Path(argv[argv.index('--folder')+1])
            process = processes[str(path)] = Process()
            original_write(path/'hands_state.json', ipc.stamped(phase='ready'))
            original_write(path/'hands_before.json', {'origins_raw': {}})
            # Abort tests model the hand worker's SIGTERM handler freeze proof.
            original_write(path/'hands_result.json', {'freeze': {'confirmed': hand_freeze}})
            events.append(('spawn', part))
            return process

        def read(path):
            path = Path(path)
            if path.name in ('arms_state.json', 'hands_state.json'):
                part = path.name.split('_')[0]
                lease = original_read(path.parent/'lease.json')
                phase = lease['phase']
                if phase == 'finishing':
                    if part == 'hands':
                        phase = 'finished'
                        processes[str(path.parent)].done = True
                        events.append(('hand_finished', hand_freeze))
                    else:
                        if resident.command['mode'] == 'hold':
                            phase = 'finished'
                            original_write(path.parent/'arms_result.json',
                                           {'holding_confirmed': True, 'disabled_confirmed': False})
                        else:
                            phase = 'motion_complete'
                            events.append(('arm_waiting_hands', resident.command['mode']))
                elif phase == 'running':
                    phase = 'motion_complete' if clock[0] >= lease['run_start']+.08 else 'running'
                else:
                    phase = 'ready'
                return ipc.stamped(phase=phase)
            return original_read(path)

        def write(path, value):
            if Path(path).name == 'lease.json':
                events.append(('lease', value['phase'], value['continue']))
            original_write(path, value)

        def check_request(_):
            if cancelled and processes:
                raise RuntimeError('F710 cancelled/disarmed/manual takeover')
            return {'sent_twist': [0., 0., 0.]}

        def base_stop(*_):
            events.append(('base_stop', final_base_stop))
            return {'confirmed': final_base_stop}

        def read_odometry():
            if missing_odometry:
                raise OSError('Wheel odometry unavailable before start')
            return distance_odometry(clock[0])

        with ExitStack() as stack:
            stack.enter_context(patch.object(coordinator, 'read_distance_odometry', side_effect=read_odometry))
            stack.enter_context(patch.object(coordinator, 'check_distance_source', return_value=None))
            stack.enter_context(patch.object(coordinator, 'make_distance_controller', side_effect=lambda direction:
                                            DistanceFeedback(direction, events, distance_reached_at, distance_failure_at)))
            stack.enter_context(patch.object(coordinator, 'BaseMotionMonitor', Monitor))
            stack.enter_context(patch.object(coordinator, 'prepare_steering', return_value=0.))
            stack.enter_context(patch.object(coordinator, 'verify_base_stopped', side_effect=base_stop))
            stack.enter_context(patch.object(coordinator, 'lock', return_value=None))
            stack.enter_context(patch.object(coordinator, 'open', self.harmless_open, create=True))
            stack.enter_context(patch.object(coordinator.subprocess, 'Popen', side_effect=popen))
            stack.enter_context(patch.object(coordinator, 'output', side_effect=lambda *a, **k:
                                            events.append(('output', a[1], k))))
            stack.enter_context(patch.object(coordinator, 'duration', return_value=.08))
            stack.enter_context(patch.object(coordinator, 'sample', side_effect=lambda _, t:
                                            {'done': t >= .08, 'base_velocity': [0., 0., 0.]}))
            stack.enter_context(patch.object(ipc, 'check_request', side_effect=check_request))
            stack.enter_context(patch.object(ipc, 'read', side_effect=read))
            stack.enter_context(patch.object(ipc, 'write', side_effect=write))
            stack.enter_context(patch.object(coordinator.time, 'monotonic', side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(coordinator.time, 'sleep', side_effect=lambda dt:
                                            clock.__setitem__(0, clock[0]+max(dt, .001))))
            results = [coordinator.execute_request(dict(request_id=f'{i:08d}-request', direction='up'),
                                                   self.folder, resident) for i in range(count)]
        return results, resident, events, processes

    def test_completed_action_keeps_resident_alive_without_signal(self):
        results, resident, events, processes = self.run_session()
        result = results[0]
        self.assertTrue(result['completed'])
        self.assertTrue(result['stop_confirmed'])
        self.assertEqual(resident.stop_count, 0)
        self.assertIsNone(resident.proc.poll())
        self.assertEqual(resident.proc.signals, [])
        self.assertFalse(resident.proc.killed)
        self.assertTrue(all(p.poll() == 0 for p in processes.values()))
        self.assertTrue(result['cleanup']['arms_holding_confirmed'])
        self.assertFalse(result['cleanup']['arms_disabled_confirmed'])
        hold = events.index(('mode', 'hold'))
        self.assertEqual(events[hold-1], ('health', True))
        finishing = next(i for i, e in enumerate(events) if e[:2] == ('lease', 'finishing'))
        self.assertEqual(events[finishing-1], ('health', True))
        self.assertEqual(events[finishing-2][2]['stage'], 'waiting_for_stationary')
        self.assertLess(events.index(('hand_finished', True)), hold)
        self.assertIn(('arm_waiting_hands', 'run'), events[:hold])
        final = events[-1]
        self.assertEqual(final[:2], ('output', 'finished'))
        self.assertTrue(final[2]['stop_confirmed'])
        for required in ('hand_finished', 'base_stop', 'holding'):
            self.assertTrue(any(e[0] == required for e in events[:-1]))
        self.assertGreaterEqual(resident.hold_count, 3, 'Hold must be rechecked after independent base stop')

    def test_next_action_reuses_same_resident_and_only_spawns_new_hand_worker(self):
        results, resident, events, _ = self.run_session(count=2)
        self.assertTrue(all(r['completed'] and r['stop_confirmed'] for r in results))
        self.assertEqual(resident.spawn_count, 1)
        self.assertEqual(resident.stop_count, 0)
        starts = [e for e in events if e[0] == 'begin']
        self.assertEqual(len(starts), 2)
        self.assertIs(starts[0][2], starts[1][2])
        self.assertEqual([e[1] for e in events if e[0] == 'spawn'], ['hands', 'hands'])

    def test_late_distance_keeps_resident_running_until_base_arrives(self):
        results, resident, events, _ = self.run_session(distance_reached_at=.30)
        self.assertTrue(results[0]['completed'])
        self.assertEqual(resident.stop_count, 0)
        waiting = [e for e in events if e[0] == 'output' and e[2].get('stage') == 'running'
                   and .08 < e[2].get('profile_t', 0.) < .30]
        self.assertTrue(waiting)
        self.assertTrue(all(e[1] == 'running' and e[2]['base_velocity'][0] > 0 for e in waiting))
        reached = next(i for i, e in enumerate(events) if e[0] == 'distance' and e[2])
        hold = events.index(('mode', 'hold'))
        self.assertGreater(hold, reached)
        self.assertGreater(hold, events.index(('hand_finished', True)))

    def test_early_distance_stops_base_while_resident_finishes_original_action(self):
        results, resident, events, _ = self.run_session(distance_reached_at=.02)
        self.assertTrue(results[0]['completed'])
        after = [e for e in events if e[0] == 'output' and e[2].get('profile_t', -1.) >= .02]
        self.assertTrue(after)
        self.assertTrue(all(e[2].get('base_velocity', [0., 0., 0.]) == [0., 0., 0.] for e in after))
        finish = next(e for e in after if e[2].get('stage') == 'finishing')
        self.assertGreaterEqual(finish[2]['profile_t'], .08)
        self.assertEqual(resident.stop_count, 0)

    def test_missing_distance_feedback_never_reserves_or_enables_resident(self):
        results, resident, events, processes = self.run_session(missing_odometry=True)
        self.assertFalse(results[0]['completed'])
        self.assertEqual(resident.spawn_count, 0)
        self.assertFalse(processes)
        self.assertFalse(any(e[0] in ('reserve', 'begin') for e in events))
        self.assertIn('odometry unavailable', results[0]['error'])

    def test_distance_feedback_loss_stops_resident_instead_of_finishing_by_time(self):
        results, resident, events, _ = self.run_session(distance_reached_at=.30, distance_failure_at=.10)
        self.assertFalse(results[0]['completed'])
        self.assertEqual(results[0]['error'], 'injected_odometry_loss')
        self.assertGreaterEqual(resident.stop_count, 1)
        self.assertFalse(any(e[:2] == ('output', 'finished') for e in events))

    def test_missing_hand_freeze_stops_resident_and_latches_nonterminal(self):
        results, resident, events, _ = self.run_session(hand_freeze=False)
        self.assertFalse(results[0]['completed'])
        self.assertFalse(results[0]['stop_confirmed'])
        self.assertTrue(results[0]['fault_latched'])
        self.assertGreaterEqual(resident.stop_count, 1)
        self.assertEqual(events[-1][:2], ('output', 'preparing'))
        self.assertFalse(events[-1][2]['stop_confirmed'])

    def test_unconfirmed_base_stop_disables_held_arms_and_never_acknowledges(self):
        results, resident, events, _ = self.run_session(final_base_stop=False)
        self.assertFalse(results[0]['stop_confirmed'])
        self.assertFalse(results[0]['completed'])
        self.assertGreaterEqual(resident.stop_count, 1)
        self.assertEqual(events[-1][:2], ('output', 'preparing'))

    def test_stale_hold_before_or_after_base_verification_never_finishes(self):
        for call in (1, 2, 3):
            with self.subTest(holding_call=call):
                # Each subtest gets a unique log root despite identical request IDs.
                self.folder = Path(self.temp.name)/str(call)
                self.folder.mkdir()
                results, resident, events, _ = self.run_session(fail_hold_at=call)
                self.assertFalse(results[0]['completed'])
                self.assertIn('stale', results[0]['error'])
                self.assertGreaterEqual(resident.stop_count, 1)
                self.assertFalse(any(e[0:2] == ('output', 'finished') for e in events))

    def test_B_cancellation_stops_resident_and_freezes_hand_before_ack(self):
        results, resident, events, processes = self.run_session(cancelled=True)
        self.assertFalse(results[0]['completed'])
        self.assertTrue(results[0]['stop_confirmed'])
        self.assertIn('cancelled', results[0]['error'])
        self.assertEqual(resident.stop_count, 1)
        self.assertTrue(all(p.signals == [signal.SIGTERM] for p in processes.values()))
        self.assertEqual(events[-1][:2], ('output', 'aborted'))

    def test_failed_resident_disable_keeps_cancellation_nonterminal(self):
        results, resident, events, _ = self.run_session(cancelled=True, resident_stop=False)
        self.assertFalse(results[0]['stop_confirmed'])
        self.assertTrue(results[0]['fault_latched'])
        self.assertGreaterEqual(resident.stop_count, 1)
        self.assertEqual(events[-1][:2], ('output', 'preparing'))

    def test_restart_with_known_resident_requires_recovery_even_without_pending_macro(self):
        phase, fields = coordinator.startup_status(ipc.stamped(
            request_id=None, active=False, awaiting_terminal=False,
            arm_resident={'owner_id': 'previous-owner'}))
        self.assertEqual(phase, 'preparing')
        self.assertTrue(fields['fault_latched'])
        self.assertFalse(fields['stop_confirmed'])

    def test_output_renews_resident_lease_and_publishes_ownership_during_idle(self):
        resident = Resident([])
        with patch.object(coordinator, 'RESIDENT', resident), patch.object(ipc, 'write') as write:
            for _ in range(3):
                coordinator.output('previous-action', 'finished', stop_confirmed=True)
        self.assertEqual(resident.tick_count, 3)
        rows = [call.args[1] for call in write.call_args_list]
        self.assertTrue(all(r['base_velocity'] == [0., 0., 0.] for r in rows))
        self.assertTrue(all(r['arm_resident']['owner_id'] == resident.owner_id for r in rows))
        self.assertTrue(all(r['arm_resident']['phase'] == 'holding' for r in rows))

    def run_main(self, *, transient_read_error=False, resident_failure=False):
        events, clock, sleeps = [], [100.], [0]
        resident = Resident(events)
        resident.proc = Process()
        initial = dict(request_id=None, active=False, awaiting_terminal=False)
        active = dict(request_id='new', active=True, armed=True, neutral=True, direction='up')
        reads = [initial, active]
        if transient_read_error:
            reads += [OSError('transient input read failed'), active, active]
        else:
            reads += [active, active, active]

        def read(_):
            item = reads.pop(0) if reads else active
            if isinstance(item, BaseException):
                raise item
            return ipc.stamped(**item)

        def execute(*_):
            events.append(('execute',))
            if resident_failure:
                resident.failure = 'F710 resident stop: B'
            return dict(completed=True, stop_confirmed=True)

        def output(*args, **kwargs):
            resident.tick()
            events.append(('output', args[1], kwargs))

        def sleep(dt):
            clock[0] += dt
            sleeps[0] += 1
            if sleeps[0] >= 3:
                coordinator.STOPPED = True

        with ExitStack() as stack:
            stack.enter_context(patch.object(sys, 'argv', ['coordinator', '--execute', '--resident-arms',
                                                         '--log-root', str(self.folder)]))
            stack.enter_context(patch.object(coordinator, 'ResidentArmClient', return_value=resident))
            stack.enter_context(patch.object(coordinator, 'open', self.harmless_open, create=True))
            stack.enter_context(patch.object(coordinator.fcntl, 'flock', return_value=None))
            stack.enter_context(patch.object(coordinator.signal, 'signal', return_value=None))
            stack.enter_context(patch.object(coordinator, 'execute_request', side_effect=execute))
            stack.enter_context(patch.object(coordinator, 'verify_base_stopped', return_value={'confirmed': True}))
            stack.enter_context(patch.object(coordinator, 'output', side_effect=output))
            stack.enter_context(patch.object(ipc, 'read', side_effect=read))
            stack.enter_context(patch.object(coordinator.time, 'monotonic', side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(coordinator.time, 'sleep', side_effect=sleep))
            coordinator.main()
        return resident, events

    def test_main_idle_renews_lease_without_replaying_last_request(self):
        resident, events = self.run_main()
        self.assertEqual(sum(e[0] == 'execute' for e in events), 1)
        self.assertGreaterEqual(resident.tick_count, 6)
        self.assertEqual(resident.stop_count, 1, 'Only coordinator shutdown should stop healthy idle arms')
        stop = next(i for i, e in enumerate(events) if e[0] == 'resident_stop')
        self.assertGreaterEqual(sum(e[:2] == ('output', 'finished') for e in events[:stop]), 3)

    def test_idle_B_failure_stops_resident_before_any_new_macro(self):
        resident, events = self.run_main(resident_failure=True)
        self.assertEqual(sum(e[0] == 'execute' for e in events), 1)
        self.assertEqual(resident.stop_count, 1)
        stop = next(i for i, e in enumerate(events) if e[0] == 'resident_stop')
        self.assertFalse(any(e[:2] == ('output', 'finished') for e in events[stop:]))
        self.assertTrue(any(e[:2] == ('output', 'aborted') and e[2]['stop_confirmed']
                            for e in events[stop:]))

    def test_idle_read_error_cannot_resume_previous_safe_finished_ack(self):
        resident, events = self.run_main(transient_read_error=True)
        invalid = next(i for i, e in enumerate(events)
                       if e[0] == 'output' and e[2].get('stop_confirmed') is False)
        self.assertFalse(any(e[:2] == ('output', 'finished') for e in events[invalid+1:]))
        self.assertGreaterEqual(resident.stop_count, 1)

    def test_IPC_output_failure_does_not_prevent_resident_stop(self):
        resident = Resident([])
        resident.proc = Process()
        with patch.object(coordinator, 'output', side_effect=OSError('IPC filesystem unavailable')), \
                patch.object(coordinator, 'verify_base_stopped', return_value={'confirmed': True}):
            try:
                result = coordinator.stop_resident('request', resident, 'B')
            except OSError:
                result = None
        self.assertGreaterEqual(resident.stop_count, 1, 'IPC publication is not a prerequisite for disabling')
        if result is not None:
            self.assertFalse(result.get('completed'))
            self.assertFalse(result.get('stop_confirmed'), 'Failed stop publication must remain a fault')


if __name__ == '__main__':
    unittest.main()
