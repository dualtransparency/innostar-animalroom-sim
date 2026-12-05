"""Resident writer integration with real wire guards, fake CAN/time/leases only."""
from contextlib import ExitStack
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import social_resident_arm as resident


class Clock:
    def __init__(self):
        self.value, self.calls = 1000., 0

    def now(self):
        self.calls += 1
        if self.calls > 150000:
            raise AssertionError('Resident mock exceeded bounded iteration count')
        return self.value

    def sleep(self, seconds):
        self.value += max(seconds, .000001)


class Sink:
    def __init__(self):
        self.frames = []

    def send(self, data):
        self.frames.append(data)
        return len(data)

    def close(self):
        pass


class ResidentTests(unittest.TestCase):
    def setUp(self):
        resident.STOPPED = False
        self.addCleanup(resident.arm.configure_profile, 'reach')
        self.owner = '43a6ce4b-0731-46d7-a78d-010292964710'
        self.baseline = {f'{b}:{m}': .01 for b, m in resident.hold.JOINTS}
        self.baseline.update({'can0:4': -.006675822, 'can1:4': .0799})
        self.limits = {f'{b}:{m}': (12.5, 45., 54.) if m < 3 else
                       (12.5, 10., 28.) if m < 5 else (12.5, 30., 10.)
                       for b, m in resident.hold.JOINTS}

    def session(self, *, trigger='b_token', actions=2, delayed_output=False, real_preflight=False):
        clock, wires, archived = Clock(), [], []
        baseline, limits, owner = dict(self.baseline), self.limits, self.owner
        original_read = resident.ipc.read
        original_wire = resident.arm.GestureWire
        original_preflight = resident.common.preflight
        controller = {'index': 0, 'mode': 'prepare', 'start': None, 'held_at': None,
                      'last_global': {}, 'manual_hold_seen': False, 'active_fault': False}

        with tempfile.TemporaryDirectory() as name, ExitStack() as stack:
            root = Path(name)
            folder = root/'resident'
            folder.mkdir()
            action_folders = [root/'first', root/'second']
            for p in action_folders:
                p.mkdir()
            mirror, input_path = root/'mirror.json', root/'input.json'

            def global_state():
                path = folder/'state.json'
                return original_read(path) if path.exists() else {}

            def advance():
                state = global_state()
                controller['last_global'] = state
                phase = state.get('phase')
                if phase == 'ready' and controller['mode'] == 'prepare':
                    controller.update(mode='run', start=clock.value+.30)
                elif phase == 'motion_complete' and controller['mode'] == 'run':
                    controller['mode'] = 'hold'
                elif phase == 'holding' and controller['held_at'] is None:
                    controller['held_at'] = clock.value
                    p = action_folders[controller['index']]/'arms_result.json'
                    if p.exists():
                        archived.append((p, p.read_bytes(), len(wires[0].specials)))
                if phase == 'holding' and controller['held_at'] is not None:
                    elapsed = clock.value-controller['held_at']
                    if elapsed >= .10:
                        controller['active_fault'] = True
                    if elapsed >= .20 and controller['index']+1 < actions:
                        controller.update(index=controller['index']+1, mode='prepare', start=None,
                                          held_at=None, active_fault=False)

            def read(path):
                path = Path(path)
                if path in (folder/'control.json', input_path):
                    advance()
                    i = controller['index']
                    active_fault = controller['active_fault'] and i+1 >= actions
                    if path == folder/'control.json':
                        value = resident.ipc.stamped(owner_id=owner, parent_pid=4242,
                            mode=controller['mode'], request_id=f'action-{i}',
                            action_folder=str(action_folders[i]), direction=('left', 'right')[i],
                            stationary=controller['mode'] == 'prepare', run_start=controller['start'])
                        if active_fault and trigger == 'lease_stale':
                            value['monotonic_s'] -= .30
                        if active_fault and trigger == 'owner_change':
                            value['owner_id'] = 'wrong-owner'
                        if active_fault and trigger == 'stop_mode':
                            value['mode'] = 'stop'
                        if active_fault and trigger == 'replay':
                            value['mode'], value['stationary'] = 'prepare', True
                        if (trigger == 'early_hold' and controller['mode'] == 'run'
                                and clock.value > controller['start']+.5):
                            value['mode'] = 'hold'
                        if (trigger == 'changed_run_start' and controller['mode'] == 'run'
                                and clock.value > controller['start']+.5):
                            value['run_start'] += .1
                        return value
                    holding = controller['mode'] == 'hold' and not (active_fault and trigger == 'replay')
                    controller['manual_hold_seen'] |= holding
                    token = 'physical-b-event' if active_fault and trigger == 'b_token' else None
                    record = resident.ipc.stamped(armed=not (active_fault and trigger == 'disarm'),
                        active=not holding, neutral=not holding, request_id=f'action-{i}',
                        arm_resident={'owner_id': owner, 'stop_token': token})
                    if active_fault and trigger == 'input_stale':
                        record['monotonic_s'] -= .30
                    return record
                return original_read(path)

            class FakeWire(original_wire):
                def __init__(self):
                    self.target_bus = 'can1'
                    self.sockets = {b: Sink() for b in ('can0', 'can1')}
                    self.states = {k: {'time': clock.value, 'status_nibble': 0,
                        'position_rad': q, 'velocity_rad_s': 0., 'reported_torque_Nm': 0.,
                        'mos_temperature_C': 28., 'rotor_temperature_C': 28.} for k, q in baseline.items()}
                    self.limits, self.origins, self.params = dict(limits), {}, {}
                    self.desired, self.allow_commands = dict(baseline), False
                    self.specials, self.commands, self.timeouts = [], [], []
                    self.created, self.closed = clock.value, False
                    wires.append(self)

                def assert_committed(self):
                    assert (folder/'before.json').exists()
                    assert (action_folders[0]/'arms_before.json').exists()

                def parameter(self, bus, motor, rid):
                    if rid == 10:
                        return 1
                    if rid in (21, 22, 23):
                        return limits[f'{bus}:{motor}'][rid-21]
                    return 0

                def timeout(self, bus, motor, value):
                    self.assert_committed()
                    self.timeouts.append((bus, motor, value))

                def refresh(self):
                    for key, state in self.states.items():
                        actual = self.desired[key]
                        # A repeatable small measured residual must never become
                        # the next action's captured origin or fixed target.
                        if controller['mode'] == 'hold' and key == 'can1:7':
                            actual += math.radians(.3)
                        state.update(time=clock.value, position_rad=actual, velocity_rad_s=0.)
                    if (trigger == 'running_fault' and controller['mode'] == 'run'
                            and clock.value > controller['start']+.5):
                        self.states['can0:4']['reported_torque_Nm'] = 3.1

                def receive(self, *_args, **_kwargs):
                    self.refresh()

                def query(self, bus, motor, rid=None):
                    if rid == 81:
                        if delayed_output and bus == 'can1' and clock.value-self.created < .06:
                            return
                        value = self.states[f'{bus}:{motor}']['position_rad']
                        stamp = clock.value
                        if trigger == 'output_fault' and controller['active_fault']:
                            value += math.radians(3)
                        if trigger == 'output_stale' and controller['active_fault']:
                            stamp -= 1.
                        self.params[(bus, motor, rid)] = (value, stamp)

                def special(self, bus, motor, code):
                    self.assert_committed()
                    if trigger == 'cleanup_failure' and code == 0xfd:
                        raise RuntimeError('Injected FD failure')
                    self.specials.append((bus, motor, code))
                    self.states[f'{bus}:{motor}'].update(status_nibble=1 if code == 0xfc else 0,
                                                       time=clock.value)

                def command(self, desired, gain):
                    self.assert_committed()
                    # Exercise the real final encoded position/gain wire guard.
                    super().command(desired, gain)
                    self.desired = dict(desired)
                    self.commands.append((clock.value, dict(desired), gain, tuple(resident.arm.ACTIVE_TARGETS),
                                          copy.deepcopy(resident.arm.GAINS)))

                def close(self):
                    self.closed = True

            def preflight(wire, **kwargs):
                self.assertEqual(kwargs['pose_windows'], {'can0:3': .50, 'can1:5': .96,
                    'can0:4': math.nextafter(2.443461, math.inf),
                    'can1:4': math.nextafter(2.443461, math.inf)})
                if real_preflight:
                    return original_preflight(wire, **kwargs)
                kwargs['coordinated_check']()
                return dict(baseline)

            def getppid():
                return 1 if trigger == 'parent_loss' and controller['active_fault'] else 4242

            # Stop after an action for tests whose fault is otherwise injected
            # by transport code; cleanup_failure uses an explicit stop request.
            original_advance = advance
            def advance():
                original_advance()
                if (trigger == 'cleanup_failure' and controller['active_fault']):
                    resident.STOPPED = True

            stack.enter_context(patch.object(resident.time, 'monotonic', clock.now))
            stack.enter_context(patch.object(resident.time, 'sleep', clock.sleep))
            stack.enter_context(patch.object(resident.os, 'getppid', getppid))
            stack.enter_context(patch.object(resident, 'MIRROR', mirror))
            stack.enter_context(patch.object(resident.ipc, 'INPUT', input_path))
            stack.enter_context(patch.object(resident.ipc, 'read', side_effect=read))
            stack.enter_context(patch.object(resident, 'validate_lock_fds', return_value=None))
            stack.enter_context(patch.object(resident.common.socket, 'socket',
                                             side_effect=AssertionError('No hardware in resident tests')))
            stack.enter_context(patch.object(resident.arm, 'GestureWire', FakeWire))
            preflight_mock = stack.enter_context(patch.object(resident.common, 'preflight', side_effect=preflight))
            runner = resident.ResidentArm(folder, owner, 4242)
            result = runner.run()
            files = {p.name: original_read(p/'arms_result.json') for p in action_folders
                     if (p/'arms_result.json').exists()}
            before = {p.name: original_read(p/'arms_before.json') for p in action_folders
                      if (p/'arms_before.json').exists()}
            unchanged = all(p.read_bytes() == contents for p, contents, _ in archived)
            return dict(result=result, wire=wires[0] if wires else None, files=files, before=before,
                        archived=archived, unchanged=unchanged, controller=controller,
                        global_state=original_read(folder/'state.json'),
                        mirror=original_read(mirror), preflight_calls=preflight_mock.call_count,
                        output_origins=dict(runner.output_origins))

    def test_two_actions_one_enable_fixed_baseline_manual_hold_and_b_disable(self):
        r = self.session()
        self.assertTrue(r['result']['disabled_confirmed'], r['result'])
        self.assertIn('stop token', r['result']['error'])
        self.assertEqual(r['preflight_calls'], 1)
        self.assertEqual(set(r['files']), {'first', 'second'})
        self.assertTrue(r['unchanged'], 'Later B must not overwrite a completed action result')
        self.assertTrue(r['controller']['manual_hold_seen'])
        w = r['wire']
        self.assertEqual(w.specials[:14], [(b, m, 0xfc) for b, m in resident.hold.JOINTS])
        self.assertEqual(w.specials[14:], [(b, m, 0xfd) for b, m in resident.hold.JOINTS])
        self.assertTrue(all(count == 14 for _, _, count in r['archived']))
        self.assertEqual(len(w.timeouts), 28)
        self.assertEqual(w.timeouts[-14:], [(b, m, 0) for b, m in resident.hold.JOINTS])
        self.assertEqual(r['output_origins'], {key: self.baseline[key] for key in resident.ELBOWS})
        for name, value in r['files'].items():
            self.assertTrue(value['completed'] and value['holding_confirmed'], value)
            self.assertFalse(value['disabled_confirmed'])
            self.assertEqual(r['before'][name]['baseline_rad'], self.baseline)
        for _, desired, gain, active, gains in w.commands:
            for key in resident.ELBOWS:
                self.assertEqual(gains[key], (45., 3.))
            for key in desired:
                if key not in active:
                    self.assertEqual(desired[key], self.baseline[key])
            self.assertTrue(0. <= gain <= 1.)
        self.assertEqual(r['global_state']['phase'], 'disabled')
        self.assertEqual(r['global_state'], r['mirror'])

    def test_first_rid81_replies_can_arrive_on_separate_ticks_before_enable(self):
        r = self.session(actions=1, delayed_output=True)
        self.assertTrue(r['files']['first']['completed'], r['result'])
        self.assertTrue(r['result']['disabled_confirmed'])

    def test_verified_right_forearm_pose_runs_both_actions_without_moving_j5(self):
        for captured in (-.6460288395513842, -.9317540245670255):
            with self.subTest(captured=captured):
                self.baseline.update({'can1:4':.19131, 'can1:5':captured})
                r = self.session(real_preflight=True)
                self.assertTrue(r['result']['disabled_confirmed'], r['result'])
                self.assertTrue(all(value['completed'] for value in r['files'].values()))
                self.assertEqual(r['preflight_calls'], 1)
                self.assertTrue(r['result']['capture_evidence']['alternate_interval_used'])
                for before in r['before'].values():
                    self.assertEqual(before['baseline_rad'], self.baseline)
                    self.assertEqual(before['capture_evidence']['measured_position_rad'], captured)
                self.assertTrue(r['wire'].commands)
                for _, desired, _, active, _ in r['wire'].commands:
                    self.assertNotIn('can1:5', active)
                    self.assertEqual(desired['can1:5'], captured)
                self.assertEqual(r['wire'].specials[:14], [(b, m, 0xfc) for b, m in resident.hold.JOINTS])
                self.assertEqual(r['wire'].specials[14:], [(b, m, 0xfd) for b, m in resident.hold.JOINTS])

    def test_unverified_capture_angles_abort_before_enable_watchdog_or_position_write(self):
        center, radius = -.9317540245670255, math.radians(1)
        cases = [('can1:5', q) for q in (-.8001, -.4999, -.4, .35, .5, .8, -.90,
                                         center-radius-1e-6, center+radius+1e-6)]
        cases += [('can1:6', .3501), ('can1:4', 2.443462), ('can1:1', .2001), ('can0:3', .5001)]
        for key, q in cases:
            with self.subTest(key=key, q=q):
                saved = dict(self.baseline)
                self.baseline[key] = q
                r = self.session(actions=1, real_preflight=True)
                self.baseline = saved
                self.assertFalse(r['files']['first']['completed'])
                self.assertTrue(r['result']['no_write'], r['result'])
                self.assertFalse(r['wire'].specials)
                self.assertFalse(r['wire'].timeouts)
                self.assertFalse(r['wire'].commands)

    def test_shared_capture_union_keeps_old_region_and_exact_verified_boundaries(self):
        center, radius = -.9317540245670255, math.radians(1)
        for q in (-.8, -.646, -.5, -.3499, 0., .3499, center-radius, center, center+radius):
            with self.subTest(q=q):
                baseline = dict(self.baseline, **{'can1:5': q})
                self.assertTrue(resident.baseline_region_valid(baseline))
        for q in (-.80001, -.49999, -.35, .35, .8, -.90, float('nan'),
                  center-radius-1e-6, center+radius+1e-6):
            with self.subTest(q=q):
                baseline = dict(self.baseline, **{'can1:5': q})
                self.assertFalse(resident.baseline_region_valid(baseline))

    def test_resident_captures_nonzero_elbow_without_changing_other_joint_targets(self):
        self.baseline['can1:4'] = math.radians(15.8)
        r = self.session(real_preflight=True)
        self.assertTrue(r['result']['disabled_confirmed'], r['result'])
        self.assertTrue(all(value['completed'] for value in r['files'].values()))
        self.assertTrue(r['result']['capture_evidence']['start_pose_warnings'])
        for _, desired, _, active, _ in r['wire'].commands:
            for key, value in self.baseline.items():
                if key not in active:
                    self.assertEqual(desired[key], value)
            self.assertLessEqual(desired['can1:4'], resident.arm.ELBOW_NATIVE_LIMITS[1])

    def test_idle_lease_input_disarm_parent_or_owner_loss_disables_without_replaying(self):
        for trigger in ('lease_stale', 'input_stale', 'disarm', 'parent_loss', 'owner_change', 'stop_mode'):
            with self.subTest(trigger=trigger):
                r = self.session(actions=1, trigger=trigger)
                self.assertTrue(r['result']['disabled_confirmed'], r['result'])
                self.assertTrue(r['files']['first']['completed'])
                self.assertTrue(r['unchanged'])
                self.assertEqual(len(r['wire'].specials), 28)

    def test_both_output_encoders_remain_checked_during_idle_hold(self):
        for trigger in ('output_fault', 'output_stale'):
            with self.subTest(trigger=trigger):
                r = self.session(actions=1, trigger=trigger)
                self.assertIn('output encoder', r['result']['error'])
                self.assertTrue(r['result']['disabled_confirmed'])
                self.assertTrue(r['unchanged'])

    def test_cleanup_failure_cannot_claim_disabled_global_phase(self):
        r = self.session(actions=1, trigger='cleanup_failure')
        self.assertFalse(r['result']['disabled_confirmed'])
        self.assertIn('FD failure', r['result']['cleanup_error'])
        self.assertEqual(r['global_state']['phase'], 'fault')
        self.assertTrue(r['unchanged'])

    def test_running_fault_or_phase_tampering_aborts_current_action_and_disables(self):
        for trigger, reason in (('running_fault', 'Torque'), ('early_hold', 'before action completion'),
                                ('changed_run_start', 'replay/regression')):
            with self.subTest(trigger=trigger):
                r = self.session(actions=1, trigger=trigger)
                self.assertTrue(r['result']['disabled_confirmed'], r['result'])
                self.assertIn(reason, r['result']['error'])
                self.assertFalse(r['files']['first']['completed'])
                self.assertFalse(r['files']['first']['holding_confirmed'])
                self.assertTrue(r['files']['first']['disabled_confirmed'])

    def test_completed_request_cannot_be_replayed_in_same_resident(self):
        r = self.session(actions=1, trigger='replay')
        self.assertTrue(r['result']['disabled_confirmed'])
        self.assertIn('regression', r['result']['error'])
        self.assertTrue(r['unchanged'])
        self.assertEqual(len(r['wire'].specials), 28)

    def test_idle_configuration_restores_tight_hold_without_reducing_elbow_gains(self):
        for direction in ('left', None, 'right', None):
            resident.configure(direction)
            expected = () if direction is None else resident.active_joints(direction)
            self.assertEqual(resident.arm.ACTIVE_TARGETS, expected)
            for key in resident.arm.GAINS:
                if key in resident.ELBOWS:
                    self.assertEqual(resident.arm.GAINS[key], (45., 3.))
                    self.assertEqual(resident.arm.TORQUES[key], 3.)
                self.assertEqual(resident.arm.SPEEDS[key], .50 if key in expected else .20)

    def test_default_cli_never_constructs_wire_or_reads_control(self):
        with patch.object(resident.arm, 'GestureWire', side_effect=AssertionError('No hardware')), \
                patch.object(resident.ipc, 'read', side_effect=AssertionError('No IPC')):
            self.assertEqual(resident.main([]), 0)


if __name__ == '__main__':
    unittest.main()
