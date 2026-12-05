"""Offline social worker integration: fake transport, clock and session lease.

Real arm state guards and O6 position-envelope/rate/freeze logic remain active.
The coordinator test supplies fake subprocesses and wheel feedback only.
"""
from contextlib import ExitStack
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import social_limb_worker as worker
import social_motion_profile as profile


class Clock:
    def __init__(self):
        self.value = 1000.
        self.calls = 0
        self.on_sleep = lambda: None

    def now(self):
        self.calls += 1
        if self.calls > 100000:
            raise AssertionError('Offline worker failed to finish in bounded iterations')
        return self.value

    def sleep(self, seconds):
        self.value += max(seconds, .000001)
        self.on_sleep()


class Sink:
    def __init__(self):
        self.frames = []

    def send(self, frame):
        self.frames.append(frame)
        return len(frame)

    def close(self):
        pass


class SocialLimbWorkerTests(unittest.TestCase):
    def setUp(self):
        self.addCleanup(worker.arm.configure_profile, 'reach')
        self.baseline = {f'{b}:{m}': .01 for b, m in worker.hold.JOINTS}
        self.baseline['can0:4'] = -.006675822
        self.baseline['can1:4'] = .0799
        self.limits = {f'{b}:{m}': (12.5, 45., 54.) if m < 3 else
                       (12.5, 10., 28.) if m < 5 else (12.5, 30., 10.)
                       for b, m in worker.hold.JOINTS}

    def patch_clock(self, stack, clock):
        stack.enter_context(patch.object(worker.time, 'monotonic', clock.now))
        stack.enter_context(patch.object(worker.time, 'sleep', clock.sleep))
        stack.enter_context(patch.object(worker.common.socket, 'socket',
                                       side_effect=AssertionError('Hardware socket forbidden in offline test')))

    def run_arms(self, direction='left', trigger=None, baseline=None, program_context=None, real_preflight=False):
        clock, wires, rows, leases = Clock(), [], [], []
        baseline = dict(self.baseline if baseline is None else baseline)
        limits = self.limits
        run_start = [None]
        original_preflight = worker.common.preflight

        class FakeWire:
            def __init__(self):
                self.target_bus = 'can1'
                self.sockets = {b: Sink() for b in ('can0', 'can1')}
                self.states = {key: {'time': clock.value, 'status_nibble': 0,
                    'position_rad': q, 'velocity_rad_s': 0., 'reported_torque_Nm': 0.,
                    'mos_temperature_C': 28., 'rotor_temperature_C': 28.}
                    for key, q in baseline.items()}
                self.desired = dict(baseline)
                self.origins, self.limits = {}, dict(limits)
                self.allow_commands = False
                self.params, self.commands, self.specials, self.timeouts = {}, [], [], []
                self.closed = False
                wires.append(self)

            def parameter(self, bus, motor, rid):
                if rid == 10:
                    return 1
                if rid in (21, 22, 23):
                    return limits[f'{bus}:{motor}'][rid-21]
                return 0

            def timeout(self, bus, motor, value):
                self.timeouts.append((bus, motor, value))

            def refresh(self):
                for key, state in self.states.items():
                    state.update(time=clock.value, position_rad=self.desired[key])
                if trigger == 'torque' and run_start[0] and clock.value > run_start[0]+1.:
                    self.states['can0:4']['reported_torque_Nm'] = 3.1
                if trigger == 'return_bias' and run_start[0] and clock.value > run_start[0]+profile.duration(direction)-1.:
                    self.states['can0:4']['position_rad'] += math.radians(.5)

            def receive(self, *_args, **_kwargs):
                pass

            def query(self, bus, motor, rid=None):
                key = f'{bus}:{motor}'
                self.states[key]['time'] = clock.value
                if rid == 81:
                    value = self.states[key]['position_rad']
                    stamp = clock.value
                    if trigger == 'output_stale_preload':
                        stamp -= 1.
                    if trigger == 'output_disagreement' and run_start[0] and clock.value > run_start[0]+1.:
                        value += math.radians(3)
                    self.params[(bus, motor, rid)] = (value, stamp)

            def special(self, bus, motor, code):
                self.specials.append((bus, motor, code))
                self.states[f'{bus}:{motor}'].update(status_nibble=1 if code == 0xfc else 0, time=clock.value)

            def send(self, *_args, **_kwargs):
                pass

            def command(self, desired, gain_fraction):
                self.desired = dict(desired)
                self.commands.append((clock.value, dict(desired), gain_fraction))

            def close(self):
                self.closed = True

        with tempfile.TemporaryDirectory() as name, ExitStack() as stack:
            folder = Path(name)
            self.patch_clock(stack, clock)
            stack.enter_context(patch.object(worker.arm, 'GestureWire', FakeWire))

            def preflight(wire, **kwargs):
                self.assertEqual(kwargs['pose_windows'], {'can0:3': .50, 'can1:5': .96,
                    'can0:4': math.nextafter(2.443461, math.inf),
                    'can1:4': math.nextafter(2.443461, math.inf)})
                if real_preflight:
                    return original_preflight(wire, **kwargs)
                kwargs['coordinated_check']()
                if trigger == 'preflight_reject':
                    raise RuntimeError('Injected read-only preflight rejection')
                return dict(baseline)

            def alive(_folder, _request):
                if (trigger == 'cancel_ramp' and wires and wires[0].commands
                        and 0. < wires[0].commands[-1][2] < 1.):
                    raise RuntimeError('Injected cancellation during gain ramp')
                if rows and rows[-1]['phase'] == 'ready' and run_start[0] is None:
                    run_start[0] = clock.value+.30
                phase = 'preparing' if run_start[0] is None else 'running'
                if rows and rows[-1]['phase'] == 'motion_complete' and clock.value > run_start[0]+profile.duration(direction)+.12:
                    phase = 'finishing'
                lease = {'phase': phase, 'stationary': phase == 'preparing', 'run_start': run_start[0]}
                leases.append((clock.value, copy.deepcopy(lease)))
                return lease

            if program_context is not None:
                from test_social_program_timeline import WorkerLeaseDriver
                driver = WorkerLeaseDriver(program_context, clock, rows, trigger=trigger)
                def alive(_folder, _request, **_kwargs):
                    if trigger == 'cancel_ramp' and wires and wires[0].commands and 0. < wires[0].commands[-1][2] < 1.:
                        raise RuntimeError('Injected cancellation during gain ramp')
                    lease = driver.lease(_folder, _request)
                    if lease['phase'] == 'running' and run_start[0] is None:
                        run_start[0] = clock.value
                    leases.append((clock.value, copy.deepcopy(lease)))
                    return lease

            def state(_folder, part, **fields):
                fields['_test_time'] = clock.value
                rows.append(copy.deepcopy(fields))
                worker.ipc.write(folder/f'{part}_state.json', worker.ipc.stamped(**fields))

            stack.enter_context(patch.object(worker.common, 'preflight', preflight))
            stack.enter_context(patch.object(worker, 'alive', alive))
            stack.enter_context(patch.object(worker, 'state', state))
            worker.arms(folder, 'offline-request', direction, context=program_context)
            result = worker.ipc.read(folder/'arms_result.json')
        return result, wires[0], rows, leases, run_start[0]

    def test_arm_worker_completes_shared_profile_freezes_other_13_and_disables_14(self):
        result, wire, rows, leases, started = self.run_arms('left')
        self.assertTrue(result['completed'], result)
        self.assertTrue(result['disabled_confirmed'], result)
        self.assertIsNone(result['error'])
        self.assertFalse(result['no_write'])
        self.assertEqual(wire.specials[-14:], [(b, m, 0xfd) for b, m in worker.hold.JOINTS])
        self.assertEqual(wire.timeouts[-14:], [(b, m, 0) for b, m in worker.hold.JOINTS])
        self.assertTrue(wire.closed)
        peak = 0.
        for at, desired, gain in wire.commands:
            for key, q in desired.items():
                if key != 'can0:4':
                    self.assertEqual(q, self.baseline[key])
            delta = desired['can0:4']-self.baseline['can0:4']
            peak = max(peak, delta)
            if at < started:
                self.assertEqual(desired, self.baseline)
            self.assertGreaterEqual(gain, 0.)
            self.assertLessEqual(gain, 1.)
        self.assertAlmostEqual(peak, math.radians(25))
        self.assertEqual(wire.commands[-1][1], self.baseline)
        self.assertGreaterEqual(wire.commands[-1][0], started+profile.duration('left'))
        first_running = next(at for at, lease in leases if lease['phase'] == 'running')
        self.assertAlmostEqual(started-first_running, .30)

    def test_arm_preflight_failure_has_no_enable_timeout_or_command(self):
        result, wire, *_ = self.run_arms(trigger='preflight_reject')
        self.assertTrue(result['no_write'])
        self.assertFalse(result['completed'])
        self.assertFalse(wire.specials or wire.commands or wire.timeouts)

    def test_direction_worker_uses_verified_forearm_capture_without_moving_j5(self):
        for captured in (-.6460288395, -.9317540245670255):
            with self.subTest(captured=captured):
                baseline = dict(self.baseline, **{'can1:4':.19131,'can1:5':captured})
                result, wire, *_ = self.run_arms('right', baseline=baseline, real_preflight=True)
                self.assertTrue(result['completed'], result)
                self.assertTrue(result['disabled_confirmed'], result)
                self.assertEqual(result['capture_evidence']['measured_position_rad'], captured)
                self.assertTrue(result['capture_evidence']['alternate_interval_used'])
                self.assertTrue(all(q['can1:5'] == captured for _, q, _ in wire.commands))
                self.assertGreater(max(q['can1:4'] for _, q, _ in wire.commands), baseline['can1:4']+.3)

    def test_direction_worker_rejects_gap_between_capture_intervals_before_any_write(self):
        center, radius = -.9317540245670255, math.radians(1)
        for captured in (-.4, -.81, -.9, center-radius-1e-6, center+radius+1e-6):
            with self.subTest(captured=captured):
                baseline = dict(self.baseline, **{'can1:5':captured})
                result, wire, *_ = self.run_arms(baseline=baseline, real_preflight=True)
                self.assertFalse(result['completed'], result)
                self.assertTrue(result['no_write'], result)
                self.assertIn('Outside verified captured pose region', result['error'])
                self.assertFalse(wire.specials or wire.commands or wire.timeouts)

    def test_elbow_15deg_start_is_advisory_and_other_targets_stay_captured(self):
        from test_social_program_timeline import real_context
        baseline = dict(self.baseline, **{'can1:4': math.radians(15.8)})
        for context in (None, real_context(baseline, cues=(('right', 'right'),))):
            with self.subTest(gui_program=context is not None):
                result, wire, *_ = self.run_arms('right', baseline=baseline, real_preflight=True,
                                               program_context=context)
                self.assertTrue(result['completed'], result)
                self.assertTrue(result['capture_evidence']['start_pose_warnings'])
                self.assertEqual(wire.commands[0][1], baseline)
                self.assertEqual(wire.commands[-1][1], baseline)
                for _, desired, _ in wire.commands:
                    for key, value in baseline.items():
                        if key != 'can1:4':
                            self.assertEqual(desired[key], value)
                    self.assertLessEqual(desired['can1:4'], worker.arm.ELBOW_NATIVE_LIMITS[1])

    def test_elbow_target_above_native_limit_is_rejected_before_any_write(self):
        baseline = dict(self.baseline, **{'can1:4': 2.3})
        result, wire, *_ = self.run_arms('right', baseline=baseline, real_preflight=True)
        self.assertFalse(result['completed'])
        self.assertTrue(result['no_write'], result)
        self.assertIn('native envelope', result['error'])
        self.assertFalse(wire.specials or wire.commands or wire.timeouts)

    def test_passive_negative_elbow_keeps_old_capture_but_cannot_be_selected_to_move(self):
        for key, angle, passive_direction, active_direction in (
                ('can1:4', -.001, 'left', 'right'), ('can0:4', -.1, 'right', 'left')):
            with self.subTest(key=key):
                baseline = dict(self.baseline, **{key:angle})
                result, wire, *_ = self.run_arms(passive_direction, baseline=baseline, real_preflight=True)
                self.assertTrue(result['completed'], result)
                self.assertTrue(all(q[key] == angle for _,q,_ in wire.commands))
                result, wire, *_ = self.run_arms(active_direction, baseline=baseline, real_preflight=True)
                self.assertFalse(result['completed'])
                self.assertTrue(result['no_write'], result)
                self.assertFalse(wire.specials or wire.commands or wire.timeouts)

    def test_shorter_prepare_establishes_full_gain_before_ready_and_preserves_initial_pose(self):
        result, wire, rows, leases, started = self.run_arms('up')
        self.assertTrue(result['completed'], result)
        ready = next(row for row in rows if row['phase'] == 'ready')
        first_command = wire.commands[0][0]
        self.assertGreaterEqual(ready['_test_time']-first_command, 1.6)
        self.assertLess(ready['_test_time']-first_command, 2.)
        before_ready = [(at, q, gain) for at, q, gain in wire.commands if at <= ready['_test_time']]
        self.assertEqual(before_ready[-1][2], 1.)
        self.assertEqual([gain for _, _, gain in before_ready], sorted(gain for _, _, gain in before_ready))
        for at, q, _ in wire.commands:
            if at < started:
                self.assertEqual(q, self.baseline)

    def test_cancel_during_shortened_gain_ramp_disables_and_restores_all_fourteen(self):
        result, wire, *_ = self.run_arms(trigger='cancel_ramp')
        self.assertFalse(result['completed'])
        self.assertIn('cancellation during gain ramp', result['error'])
        self.assertTrue(result['disabled_confirmed'])
        self.assertEqual(wire.specials[-14:], [(b, m, 0xfd) for b, m in worker.hold.JOINTS])
        self.assertEqual(wire.timeouts[-14:], [(b, m, 0) for b, m in worker.hold.JOINTS])

    def test_reported_arm_return_uses_feedback_separately_from_planned_origin(self):
        result, wire, *_ = self.run_arms(trigger='return_bias')
        self.assertTrue(result['completed'], result)
        self.assertEqual(wire.commands[-1][1], self.baseline)
        self.assertAlmostEqual(result['return_error_deg']['can0:4'], .5)
        self.assertEqual(result['return_error_deg']['can1:4'], 0.)

    def test_arm_fault_or_output_disagreement_disables_all_and_never_reports_complete(self):
        for trigger in ('torque', 'output_disagreement'):
            with self.subTest(trigger=trigger):
                result, wire, *_ = self.run_arms(trigger=trigger)
                self.assertFalse(result['completed'], result)
                self.assertTrue(result['disabled_confirmed'], result)
                self.assertEqual(wire.specials[-14:], [(b, m, 0xfd) for b, m in worker.hold.JOINTS])

    def test_stale_output_encoder_cannot_enable_any_joint(self):
        result, wire, *_ = self.run_arms(trigger='output_stale_preload')
        self.assertFalse(result['completed'])
        self.assertFalse(any(code == 0xfc for _, _, code in wire.specials), wire.specials)

    def test_native_start_exception_is_limited_to_subdegree_captured_left_start(self):
        baseline = dict(self.baseline)
        baseline['can0:4'] = math.radians(-1.1)
        result, wire, *_ = self.run_arms(baseline=baseline)
        self.assertFalse(result['completed'])
        self.assertTrue(result['no_write'])
        self.assertFalse(wire.specials or wire.timeouts)

    def test_profile_configuration_changes_only_selected_axes_and_resets_previous_selection(self):
        worker.arm.configure_profile('duet_fast')
        original_gains, original_torques = dict(worker.arm.GAINS), dict(worker.arm.TORQUES)
        for direction, moving in (('up', ('can0:4', 'can1:4')),
                                  ('left', ('can0:4',)), ('down', ('can0:4', 'can1:4')),
                                  ('right', ('can1:4',))):
            worker.configure_arm(direction)
            self.assertEqual(worker.arm.ACTIVE_TARGETS, moving)
            self.assertAlmostEqual(worker.arm.AMPLITUDE, math.radians(25))
            for key in worker.arm.GAINS:
                self.assertEqual(worker.arm.GAINS[key], (45., 3.) if key in moving else original_gains[key])
                self.assertEqual(worker.arm.TORQUES[key], 3. if key in moving else original_torques[key])
                self.assertEqual(worker.arm.SPEEDS[key], .50 if key in moving else .20)

    def test_wire_enforces_native_upper_limit_and_unselected_elbow_hold(self):
        worker.configure_arm('left')
        wire = worker.arm.GestureWire.__new__(worker.arm.GestureWire)
        wire.allow_commands, wire.origins = True, dict(self.baseline)
        wire.sockets, wire.limits = {'can0': Sink(), 'can1': Sink()}, self.limits
        for key, goal in (('can1:4', self.baseline['can1:4']+.01),
                          ('can0:4', self.baseline['can0:4']-.01),
                          ('can0:4', self.baseline['can0:4']+math.radians(31))):
            bus, motor = key.split(':')
            kp, kd = worker.arm.GAINS[key]
            with self.subTest(key=key, goal=goal), self.assertRaises(RuntimeError):
                wire.send(bus, int(motor), worker.common.mit(goal, kp, kd, wire.limits[key]), kind='mit')
        wire.origins['can0:4'] = 2.2
        with self.assertRaisesRegex(RuntimeError, 'Native'):
            wire.command(dict(wire.origins), 1.)

    def run_hands(self, direction='up', trigger=None, program_context=None):
        clock, wires, rows, phases = Clock(), [], [], []
        cancelled_during_poll = [False]
        run_start = 1000.80
        real_read = worker.ipc.read

        class FakeHandWire(worker.hand.HandWire):
            def __init__(self, *, motion_limits=None):
                # Do not invoke the real constructor: it opens hardware sockets.
                self._motion_limits = (worker.hand.DEFAULT_MOTION_LIMITS
                                       if motion_limits is None else motion_limits)
                self.sockets = {bus: Sink() for bus in worker.hand.HANDS}
                self.samples, self.origins, self.previous, self.last_write, self.last_tx = {}, {}, {}, {}, {}
                self.positions = {bus: [254, 255, 254, 254, 254, 254] for bus in worker.hand.HANDS}
                self.writes, self.freeze_calls, self.closed = [], 0, False
                self.measured_at_write = []
                self.next_position = {bus: -math.inf for bus in worker.hand.HANDS}
                wires.append(self)

            def poll(self):
                if trigger == 'cancel_during_poll' and self.origins and clock.value >= 1000.5:
                    cancelled_during_poll[0] = True
                for bus in worker.hand.HANDS:
                    actual = list(self.previous.get(bus, self.positions[bus]))
                    if trigger == 'finger_tracking':
                        actual = list(self.positions[bus])  # Live replies, mechanically stalled fingers.
                    if trigger == 'thumb_before_write' and self.origins:
                        actual[0] -= 3
                    if trigger == 'terminal_return_lag' and clock.value >= run_start+profile.duration(direction):
                        actual[2:] = [v-3 for v in self.origins[bus][2:]]
                    if trigger != 'delayed_feedback' or clock.value >= self.next_position[bus]:
                        self.samples[(bus, 1)] = (actual, clock.value)
                        self.next_position[bus] = clock.value+.10
                    self.samples[(bus, 0x33)] = ([28]*6, clock.value)
                    self.samples[(bus, 0x35)] = ([0]*6, clock.value)

            def send(self, bus, payload):
                super().send(bus, payload)
                if len(payload) == 7:
                    self.writes.append((clock.value, bus, list(payload[1:])))
                    self.measured_at_write.append((bus, list(payload[1:]), list(self.health(bus))))

            def freeze(self):
                self.freeze_calls += 1
                return super().freeze()

            def close(self):
                self.closed = True

        with tempfile.TemporaryDirectory() as name, ExitStack() as stack:
            folder = Path(name)
            self.patch_clock(stack, clock)
            stack.enter_context(patch.object(worker.hand, 'HandWire', FakeHandWire))

            def alive(_folder, _request):
                if cancelled_during_poll[0]:
                    raise RuntimeError('F710 cancelled during hand poll')
                if trigger == 'cancel_before_run' and clock.value >= 1000.3:
                    raise RuntimeError('F710 cancelled before run')
                phase = 'preparing' if clock.value < 1000.5 else 'running'
                if rows and rows[-1]['phase'] == 'motion_complete':
                    phase = 'finishing'
                phases.append((clock.value, phase))
                return {'phase': phase, 'run_start': run_start, 'stationary': phase == 'preparing'}

            def read(path):
                if Path(path).name == 'arms_state.json':
                    phase = 'ready' if clock.value < run_start else 'running'
                    if trigger == 'arms_not_running':
                        phase = 'ready'
                    states = {f'{b}:{m}': {'status_nibble': 1} for b, m in worker.hold.JOINTS}
                    if trigger == 'arm_disabled':
                        states['can0:1']['status_nibble'] = 0
                    if program_context:
                        phase = ('ready' if trigger == 'program_arms_stays_ready' or
                                 trigger == 'program_arms_ready_at_zero' and program_context.elapsed == 0.
                                 else 'running')
                        metadata = program_context.metadata()
                        if trigger == 'program_arm_old_segment' and metadata['segment_index'] > 0:
                            metadata['segment_index'] -= 1
                        return worker.ipc.stamped(phase=phase, states=states, **metadata)
                    return worker.ipc.stamped(phase=phase, states=states)
                return real_read(path)

            if program_context is not None:
                from test_social_program_timeline import WorkerLeaseDriver
                driver = WorkerLeaseDriver(program_context, clock, rows, trigger=trigger)
                def alive(_folder, _request, **_kwargs):
                    if cancelled_during_poll[0]:
                        raise RuntimeError('F710 cancelled during hand poll')
                    lease = driver.lease(_folder, _request)
                    phases.append((clock.value, lease['phase']))
                    return lease

            def state(_folder, part, **fields):
                rows.append(copy.deepcopy(fields))
                worker.ipc.write(folder/f'{part}_state.json', worker.ipc.stamped(**fields))

            stack.enter_context(patch.object(worker, 'alive', alive))
            stack.enter_context(patch.object(worker.ipc, 'read', read))
            stack.enter_context(patch.object(worker, 'state', state))
            worker.hands(folder, 'offline-request', direction, context=program_context)
            result = real_read(folder/'hands_result.json')
        return result, wires[0], rows, phases, run_start

    def test_hand_worker_completes_two_shared_cycles_with_real_rate_and_freeze_guards(self):
        result, wire, rows, phases, started = self.run_hands()
        self.assertTrue(result['completed'], result)
        self.assertTrue(result['freeze']['confirmed'], result)
        self.assertFalse(result['freeze']['hardware_disabled'])
        self.assertFalse(result['no_write'])
        self.assertEqual(wire.freeze_calls, 1)
        self.assertTrue(wire.closed)
        self.assertEqual(wire.motion_limits, worker.hand.HandMotionLimits(3, 6))
        self.assertEqual(worker.hand.DEFAULT_MOTION_LIMITS, worker.hand.HandMotionLimits(1, 2))
        self.assertEqual(profile.HAND_RATE, 32.)
        self.assertAlmostEqual(profile.HAND_CYCLE_S, 2.2)
        for bus in worker.hand.HANDS:
            writes = [(at, q) for at, b, q in wire.writes if b == bus]
            self.assertEqual(min(q[2] for _, q in writes), 222)
            self.assertEqual(writes[-1][1], wire.origins[bus])
            for (t0, q0), (t1, q1) in zip(writes, writes[1:]):
                self.assertGreaterEqual(t1-t0, .05-1e-6)
                self.assertLessEqual(max(abs(a-b) for a, b in zip(q0, q1)), 3)
                self.assertEqual(q1[:2], wire.origins[bus][:2])
            self.assertGreater(max(abs(q1[2]-q0[2]) for (_, q0), (_, q1) in zip(writes, writes[1:])), 1)
            for cycle_start in profile.PROFILES['up']['hand_starts'][bus]:
                closed = [q[2] for at, q in writes
                          if started+cycle_start+1. <= at <= started+cycle_start+1.2]
                returned = [q[2] for at, q in writes
                            if started+cycle_start+2.2 <= at <= started+cycle_start+2.4]
                self.assertIn(222, closed)
                self.assertIn(254, returned)
            for at, q in writes:
                if at < started:
                    self.assertEqual(q, wire.origins[bus])
        self.assertEqual(rows[-1]['phase'], 'finished')
        self.assertIn('finishing', [p for _, p in phases])

    def test_fast_hands_tolerate_ten_hz_position_feedback_without_exceeding_lead(self):
        result, wire, rows, *_ = self.run_hands(trigger='delayed_feedback')
        self.assertTrue(result['completed'], result)
        self.assertTrue(result['freeze']['confirmed'], result)
        for bus, target, measured in wire.measured_at_write:
            self.assertLessEqual(max(abs(a-b) for a, b in zip(target, measured)), 6)
            self.assertEqual(target[:2], wire.origins[bus][:2])
        for bus in worker.hand.HANDS:
            self.assertEqual(min(row['actual_raw'][bus][2] for row in rows
                                 if 'actual_raw' in row), 222)

    def test_cancellation_during_poll_prevents_both_pending_position_writes(self):
        result, wire, *_ = self.run_hands(trigger='cancel_during_poll')
        self.assertFalse(result['completed'])
        self.assertIn('cancelled during hand poll', result['error'])
        self.assertTrue(result['no_write'])
        self.assertEqual(wire.writes, [])

    def test_fast_hands_stalled_feedback_fails_tracking_and_freezes_measured_position(self):
        result, wire, *_ = self.run_hands(trigger='finger_tracking')
        self.assertFalse(result['completed'], result)
        self.assertIn('Finger tracking error', result['error'])
        self.assertEqual(wire.freeze_calls, 1)
        self.assertTrue(result['freeze']['confirmed'], result)
        self.assertEqual(worker.HAND_TRACKING_ERROR_RAW, 8.)
        for bus in worker.hand.HANDS:
            targets = [q for _, b, q in wire.writes if b == bus]
            self.assertGreaterEqual(min(q[2] for q in targets), 248)
            self.assertEqual(targets[-1], wire.origins[bus])

    def test_hands_cancel_or_thumb_fault_before_first_write_never_freeze(self):
        for trigger in ('cancel_before_run', 'thumb_before_write', 'arm_disabled'):
            with self.subTest(trigger=trigger):
                result, wire, *_ = self.run_hands(trigger=trigger)
                self.assertFalse(result['completed'])
                self.assertTrue(result['no_write'])
                self.assertFalse(wire.writes)
                self.assertEqual(wire.freeze_calls, 0)

    def test_hand_planned_return_without_measured_return_cannot_complete(self):
        result, wire, *_ = self.run_hands('left', trigger='terminal_return_lag')
        self.assertFalse(result['completed'])
        self.assertIn('Hand return not reached', result['error'])
        self.assertEqual(wire.freeze_calls, 1)
        self.assertTrue(result['freeze']['confirmed'], result)

    def test_hands_allow_future_arm_ready_but_reject_ready_after_start_and_freeze(self):
        result, wire, rows, _, started = self.run_hands(trigger='arms_not_running')
        self.assertFalse(result['completed'])
        self.assertIn('Arm motion feedback unavailable', result['error'])
        self.assertTrue(any(at < started for at, _, _ in wire.writes))
        self.assertEqual(wire.freeze_calls, 1)

    def test_single_hand_action_holds_other_hand_at_captured_position(self):
        result, wire, *_ = self.run_hands('left')
        self.assertTrue(result['completed'], result)
        self.assertTrue(all(q == wire.origins['can1'] for _, bus, q in wire.writes if bus == 'can1'))


if __name__ == '__main__':
    unittest.main()
