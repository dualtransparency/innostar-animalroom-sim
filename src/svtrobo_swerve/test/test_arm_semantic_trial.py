"""Offline gesture checks; CAN, joystick and the worker clock are replaced."""
import copy
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import arm_semantic_trial as trial


class Sink:
    def __init__(self):
        self.sent = []

    def send(self, frame):
        self.sent.append(frame)
        return len(frame)


class SemanticTrialTests(unittest.TestCase):
    def setUp(self):
        trial.configure_profile('reach')
        self.addCleanup(trial.configure_profile, 'reach')
        self.baseline = {f'{bus}:{m}': .01*m for bus, m in trial.hold.JOINTS}
        self.baseline['can1:4'] = .055886167696650446
        self.w = trial.GestureWire.__new__(trial.GestureWire)
        self.w.allow_commands = True
        self.w.origins = dict(self.baseline)
        self.w.sockets = {'can0': Sink(), 'can1': Sink()}
        self.w.limits = {f'{bus}:{m}': (12.5, 45., 54.) if m < 3 else
                         ((12.5, 10., 28.) if m < 5 else (12.5, 30., 10.))
                         for bus, m in trial.hold.JOINTS}
        self.w.states = {key: {'time': time.monotonic(), 'status_nibble': 1,
                         'position_rad': q, 'velocity_rad_s': 0.,
                         'reported_torque_Nm': 0., 'mos_temperature_C': 28,
                         'rotor_temperature_C': 28}
                         for key, q in self.baseline.items()}

    def send_target(self, key, q, kp=None, kd=None):
        bus, m = key.split(':')
        default_kp, default_kd = trial.GAINS[key]
        return self.w.send(bus, int(m), trial.common.mit(
            q, default_kp if kp is None else kp,
            default_kd if kd is None else kd, self.w.limits[key]), kind='mit')

    def test_profile_only_moves_right_elbow_with_bounded_speed_and_return(self):
        self.assertEqual(trial.TARGET, 'can1:4')
        self.assertAlmostEqual(trial.AMPLITUDE, math.radians(20))
        self.assertEqual(trial.ELBOW_NATIVE_LIMITS, (0., 2.443461))
        self.assertEqual((trial.RAMP_END, trial.OUT_END, trial.PAUSE_END,
                          trial.RETURN_END, trial.ACCEPT_AT), (5., 13., 16., 24., 26.))
        previous = self.baseline
        peak_speed = 0.
        for i in range(2801):
            q = trial.goals(i*.01, self.baseline)
            self.assertEqual(set(q), set(self.baseline))
            for key in q:
                if key != trial.TARGET:
                    self.assertEqual(q[key], self.baseline[key])
            delta = q[trial.TARGET]-self.baseline[trial.TARGET]
            self.assertGreaterEqual(delta, min(0., trial.AMPLITUDE)-1e-12)
            self.assertLessEqual(delta, max(0., trial.AMPLITUDE)+1e-12)
            peak_speed = max(peak_speed, abs(q[trial.TARGET]-previous[trial.TARGET])/.01)
            self.w.command(q, 1.)
            previous = q
        self.assertLessEqual(peak_speed, .082)
        self.assertGreater(peak_speed, .08)
        self.assertEqual(previous, self.baseline)
        self.assertEqual(self.baseline, self.w.origins)
        self.assertEqual(trial.goals(1000., self.baseline), self.baseline)
        for t in (13., 14., 16.):
            self.assertAlmostEqual(trial.goals(t, self.baseline)[trial.TARGET],
                                   self.baseline[trial.TARGET]+trial.AMPLITUDE)

    def test_only_right_shoulder_and_elbow_have_increased_limits(self):
        raised = {'can1:1', 'can1:2', 'can1:4'}
        self.assertEqual({k for k, g in trial.GAINS.items() if g != (15., 1.5)}, raised)
        self.assertEqual({k for k, t in trial.TORQUES.items() if t != .6}, raised)
        for key in self.baseline:
            expected = (30., 2.5) if key in raised else (15., 1.5)
            self.assertEqual(trial.GAINS[key], expected)
            self.assertEqual(trial.TORQUES[key], 2. if key in raised else .6)
            self.send_target(key, self.baseline[key])
            with self.assertRaises(RuntimeError):
                self.send_target(key, self.baseline[key], kp=expected[0]+1.)
            with self.assertRaises(RuntimeError):
                self.send_target(key, self.baseline[key], kd=0.)

    def test_other_joints_reverse_and_excess_elbow_goals_are_rejected(self):
        for key, q in self.baseline.items():
            for delta in ((-.01, trial.AMPLITUDE+.01) if key == trial.TARGET else (-.01, .01)):
                with self.subTest(key=key, delta=delta), self.assertRaises(RuntimeError):
                    self.send_target(key, q+delta)
        self.assertFalse(any(s.sent for s in self.w.sockets.values()))

    def test_native_elbow_limits_reject_targets_even_inside_relative_envelope(self):
        for origin, target in ((-.02, -.01), (2.4, 2.5)):
            self.w.origins[trial.TARGET] = origin
            with self.subTest(origin=origin), self.assertRaisesRegex(RuntimeError, 'Native'):
                self.send_target(trial.TARGET, target)
        self.assertFalse(any(s.sent for s in self.w.sockets.values()))

    def test_native_feedback_limit_is_checked_independently_of_relative_limits(self):
        for origin, actual in ((.01, -.001), (2.44, 2.444)):
            baseline = dict(self.baseline)
            baseline[trial.TARGET] = origin
            desired = dict(baseline)
            desired[trial.TARGET] = actual
            self.w.states[trial.TARGET]['position_rad'] = actual
            with self.subTest(actual=actual), self.assertRaisesRegex(RuntimeError, 'Native'):
                trial.check(self.w, baseline, desired, {1})

    def test_wrong_destinations_reset_flash_and_watchdog_changes_rejected(self):
        for bus, motor, code in (('can0', 8, 0xfc), ('can1', 0x27, 0xfc),
                                ('can2', 4, 0xfc), ('can1', 4, 0xfe), ('can0', 1, 0xfb)):
            with self.subTest(bus=bus, motor=motor, code=code), self.assertRaises(RuntimeError):
                self.w.send(bus, motor, b'\xff'*7+bytes((code,)), kind='special')
        for op, rid, count in ((0xaa, 9, 0), (0x55, 10, 0), (0x55, 9, 50000)):
            with self.assertRaises(RuntimeError):
                self.w.send('can1', 0x7ff, bytes((4, 0, op, rid))+struct.pack('<I', count),
                            kind='timeout')
        frame = trial.common.mit(0., 0., 1.5, self.w.limits[trial.TARGET])
        with self.assertRaises(RuntimeError):
            self.w.send('can2', 4, frame, kind='mit')
        self.w.allow_commands = False
        with self.assertRaises(RuntimeError):
            self.send_target(trial.TARGET, self.baseline[trial.TARGET])
        self.assertFalse(any(s.sent for s in self.w.sockets.values()))

    def test_target_tracking_and_actual_excursion_are_independent_guards(self):
        baseline = self.baseline[trial.TARGET]
        for actual_delta, requested_delta, message in (
                (math.radians(6), 0., 'tracking'),
                (math.radians(24), trial.AMPLITUDE, 'excursion'),
                (math.radians(-3.1), 0., 'excursion')):
            self.w.states[trial.TARGET]['position_rad'] = baseline+actual_delta
            desired = dict(self.baseline)
            desired[trial.TARGET] += requested_delta
            with self.subTest(message=message), self.assertRaisesRegex(RuntimeError, message):
                trial.check(self.w, self.baseline, desired, {1})

    def test_status_stale_speed_hold_drift_torque_and_temperature_abort(self):
        original = copy.deepcopy(self.w.states)
        trial.check(self.w, self.baseline, self.baseline, {1})
        for key in self.baseline:
            cases = [('status_nibble', 0), ('status_nibble', 9), ('time', -1.),
                     ('velocity_rad_s', .201), ('velocity_rad_s', -.201),
                     ('reported_torque_Nm', trial.TORQUES[key]+.01),
                     ('mos_temperature_C', 50), ('position_rad', math.nan)]
            if key != trial.TARGET:
                cases.append(('position_rad', self.baseline[key]+math.radians(2.1)))
            for field, value in cases:
                self.w.states = copy.deepcopy(original)
                self.w.states[key][field] = value
                with self.subTest(key=key, field=field), self.assertRaises(RuntimeError):
                    trial.check(self.w, self.baseline, self.baseline, {1})
        self.w.states = copy.deepcopy(original)
        self.w.states.pop('can0:1')
        with self.assertRaisesRegex(RuntimeError, 'Missing'):
            trial.check(self.w, self.baseline, self.baseline, {1})

    def run_fake_worker(self, trigger):
        clock, calls, wires, live = [0.], [0], [], []
        outer = self

        def now():
            calls[0] += 1
            if calls[0] > 50000:
                raise AssertionError('Fake worker exceeded bounded test iterations')
            return clock[0]

        def sleep(duration):
            clock[0] += max(duration, .000001)

        class FakeWire:
            def __init__(self):
                self.states = copy.deepcopy(outer.w.states)
                self.desired = dict(outer.baseline)
                for state in self.states.values():
                    state['status_nibble'] = 0
                self.params, self.specials, self.cycles = {}, [], 0
                self.command_history = []
                wires.append(self)

            def refresh(self):
                if all(s['status_nibble'] == 1 for s in self.states.values()):
                    self.cycles += 1
                self.states = {key: {**state, 'time': clock[0],
                                    'position_rad': self.desired[key]}
                               for key, state in self.states.items()}
                if trigger == 'torque' and self.cycles >= 3:
                    self.states[trial.TARGET]['reported_torque_Nm'] = 2.01

            def query(self, bus, motor, rid=None):
                key = f'{bus}:{motor}'
                self.states[key] = {**self.states[key], 'time': clock[0]}
                if rid == 81:
                    value = self.states[key]['position_rad']
                    if trigger == 'output_mismatch' and self.cycles >= 3:
                        value += math.radians(3)
                    if trigger == 'output_mismatch_left' and bus == 'can0' and self.cycles >= 3:
                        value += math.radians(3)
                    stamp = clock[0]
                    if trigger == 'output_stale_left' and bus == 'can0' and self.cycles >= 3:
                        stamp -= 1.
                    self.params[(bus, motor, rid)] = (value, stamp)

            def receive(self, *_args, **_kwargs):
                pass

            def special(self, bus, motor, code):
                self.specials.append((bus, motor, code, clock[0]))
                key = f'{bus}:{motor}'
                self.states[key] = {**self.states[key], 'status_nibble': 1 if code == 0xfc else 0}

            def send(self, *_args, **_kwargs):
                pass

            def command(self, desired, gain_fraction):
                self.desired = dict(desired)
                self.command_history.append((clock[0], dict(desired), gain_fraction))

            def close(self):
                pass

        class FakeIO:
            def poll(self):
                if trigger == 'B' and wires and wires[0].cycles >= 3:
                    raise RuntimeError('F710 B stop')
                if trigger == 'complete' and clock[0] >= max(28., trial.ACCEPT_AT+2.):
                    raise RuntimeError('F710 B stop after completed hold')

            def close(self):
                pass

            def send_bytes(self, _):
                pass

        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            with patch.object(trial, 'GestureWire', FakeWire), \
                    patch.object(trial.common, 'StopInput', FakeIO), \
                    patch.object(trial.time, 'monotonic', now), \
                    patch.object(trial.time, 'sleep', sleep), \
                    patch.object(trial.signal, 'signal'), \
                    patch.object(trial.hold, 'write_live', lambda row: live.append(copy.deepcopy(row))), \
                    patch.object(trial.common.socket, 'socket', side_effect=AssertionError('No hardware sockets')), \
                    patch('builtins.print'):
                trial.worker(self.baseline, self.w.limits, folder, FakeIO())
            result = json.loads((folder/'worker_result.json').read_text())
            tracking = json.loads((folder/'tracking.json').read_text()) if (folder/'tracking.json').exists() else None
        self.assertTrue(result['enabled_confirmed'], result)
        self.assertEqual([(bus, motor, code) for bus, motor, code, _ in wires[0].specials[-14:]],
                         [(bus, motor, 0xfd) for bus, motor in trial.hold.JOINTS])
        self.assertEqual(set(result['disabled_states']), set(self.baseline))
        self.assertEqual({s['status_nibble'] for s in result['disabled_states'].values()}, {0})
        return result, tracking, wires[0], live

    def test_torque_fault_disables_all_fourteen(self):
        result, tracking, _, _ = self.run_fake_worker('torque')
        self.assertEqual(result['stop_reason'], 'Torque: can1:4')
        self.assertFalse(result['gesture_completed'])
        self.assertIsNone(tracking)

    def test_b_stop_disables_all_fourteen(self):
        result, tracking, _, _ = self.run_fake_worker('B')
        self.assertEqual(result['stop_reason'], 'F710 B stop')
        self.assertFalse(result['gesture_completed'])
        self.assertIsNone(tracking)

    def test_independent_output_mismatch_disables_all_fourteen(self):
        result, tracking, _, _ = self.run_fake_worker('output_mismatch')
        self.assertEqual(result['stop_reason'], 'Elbow output encoder mismatch')
        self.assertFalse(result['gesture_completed'])
        self.assertIsNone(tracking)

    def test_completed_gesture_continues_enabled_hold_until_b(self):
        result, tracking, wire, live = self.run_fake_worker('complete')
        self.assertTrue(result['gesture_completed'])
        self.assertTrue(tracking['stream_completed'])
        self.assertTrue(tracking['tracking_accepted'])
        self.assertAlmostEqual(tracking['elbow_range_deg'][0], 0.)
        self.assertAlmostEqual(tracking['elbow_range_deg'][1], 20.)
        self.assertEqual(result['stop_reason'], 'F710 B stop after completed hold')
        held = [row for row in live if row['elapsed_s'] > 27.]
        self.assertTrue(held)
        for row in held:
            self.assertEqual(row['phase'], 'hold_after_gesture')
            self.assertEqual(row['commands_rad'], self.baseline)
            self.assertEqual({s['status_nibble'] for s in row['states'].values()}, {1})
        disables = [stamp for _, _, code, stamp in wire.specials if code == 0xfd]
        self.assertTrue(all(stamp >= 28. for stamp in disables))
        after_return = [(q, gain) for stamp, q, gain in wire.command_history if stamp >= 24.]
        self.assertTrue(after_return)
        self.assertTrue(all(q == self.baseline and gain == 1. for q, gain in after_return))

    def use_retract_profile(self, elbow=.237):
        trial.configure_profile('retract')
        self.baseline[trial.TARGET] = elbow
        self.w.origins[trial.TARGET] = elbow
        self.w.states[trial.TARGET]['position_rad'] = elbow

    def test_retract_moves_only_elbow_minus_ten_degrees_then_holds_final_pose(self):
        self.use_retract_profile()
        self.assertEqual(trial.PROFILE, 'retract')
        self.assertAlmostEqual(trial.AMPLITUDE, math.radians(-10))
        self.assertEqual(trial.ACCEPT_AT, 15.)
        previous = dict(self.baseline)
        peak_speed = 0.
        for i in range(1801):
            q = trial.goals(i*.01, self.baseline)
            self.assertEqual(set(q), set(self.baseline))
            for key in q:
                if key != trial.TARGET:
                    self.assertEqual(q[key], self.baseline[key])
            delta = q[trial.TARGET]-self.baseline[trial.TARGET]
            self.assertGreaterEqual(delta, math.radians(-10)-1e-12)
            self.assertLessEqual(delta, 1e-12)
            self.assertGreaterEqual(q[trial.TARGET], 0.)
            self.assertLessEqual(q[trial.TARGET], previous[trial.TARGET]+1e-12)
            peak_speed = max(peak_speed, abs(q[trial.TARGET]-previous[trial.TARGET])/.01)
            self.w.command(q, 1.)
            previous = q
        self.assertLess(peak_speed, .041)
        self.assertGreater(peak_speed, .04)
        final = dict(self.baseline)
        final[trial.TARGET] -= math.radians(10)
        for t in (13., 15., 26., 1000.):
            self.assertEqual(trial.goals(t, self.baseline), final)

    def test_retract_crossing_native_zero_rejected_before_any_motor_access(self):
        self.use_retract_profile(elbow=.1)
        with self.assertRaisesRegex(RuntimeError, 'Native'):
            self.send_target(trial.TARGET, self.baseline[trial.TARGET])
        self.assertFalse(any(s.sent for s in self.w.sockets.values()))
        class Heartbeat:
            def close(self):
                pass
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            with patch.object(trial, 'GestureWire') as wire_factory, \
                    patch.object(trial.common, 'StopInput') as joystick_factory, \
                    patch.object(trial.signal, 'signal'):
                trial.worker(self.baseline, self.w.limits, folder, Heartbeat())
            wire_factory.assert_not_called()
            joystick_factory.assert_not_called()
            result = json.loads((folder/'worker_result.json').read_text())
        self.assertEqual(result['stop_reason'], 'Elbow start outside native motion window')
        self.assertFalse(result['enabled_confirmed'])

    def test_retract_completed_then_holds_lower_pose_until_b_disables_fourteen(self):
        self.use_retract_profile()
        result, tracking, wire, live = self.run_fake_worker('complete')
        self.assertTrue(result['gesture_completed'])
        self.assertTrue(tracking['stream_completed'])
        self.assertTrue(tracking['tracking_accepted'])
        self.assertEqual(tracking['profile'], 'right_slow_retract')
        self.assertEqual(len(tracking['endpoints']), 1)
        self.assertAlmostEqual(tracking['elbow_range_deg'][0], -10.)
        self.assertAlmostEqual(tracking['elbow_range_deg'][1], 0.)
        self.assertEqual(result['stop_reason'], 'F710 B stop after completed hold')
        final = dict(self.baseline)
        final[trial.TARGET] -= math.radians(10)
        held = [row for row in live if row['elapsed_s'] > 16.]
        self.assertTrue(held)
        for row in held:
            self.assertEqual(row['phase'], 'hold_after_gesture')
            self.assertEqual(row['commands_rad'], final)
            self.assertEqual({s['status_nibble'] for s in row['states'].values()}, {1})
        after_retract = [(q, gain) for stamp, q, gain in wire.command_history if stamp >= 13.]
        self.assertTrue(after_retract)
        self.assertTrue(all(q == final and gain == 1. for q, gain in after_retract))
        self.assertTrue(all(stamp >= 28. for _, _, code, stamp in wire.specials if code == 0xfd))

    def test_wave20_has_fixed_timing_single_joint_path_and_bounded_speed(self):
        trial.configure_profile('wave20')
        self.assertEqual(trial.PROFILE, 'wave20')
        self.assertAlmostEqual(trial.AMPLITUDE, math.radians(20))
        self.assertEqual((trial.RAMP_END, trial.OUT_END, trial.PAUSE_END,
                          trial.RETURN_END, trial.ACCEPT_AT), (5., 13., 15., 23., 25.))
        previous = dict(self.baseline)
        peak_speed = 0.
        for i in range(2701):
            q = trial.goals(i*.01, self.baseline)
            for key in self.baseline:
                if key != trial.TARGET:
                    self.assertEqual(q[key], self.baseline[key])
            delta = q[trial.TARGET]-self.baseline[trial.TARGET]
            self.assertGreaterEqual(delta, -1e-12)
            self.assertLessEqual(delta, math.radians(20)+1e-12)
            peak_speed = max(peak_speed, abs(q[trial.TARGET]-previous[trial.TARGET])/.01)
            self.w.command(q, 1.)
            previous = q
        self.assertGreater(peak_speed, .081)
        self.assertLess(peak_speed, .082)
        for t in (0., 5., 23., 25., 1000.):
            self.assertEqual(trial.goals(t, self.baseline), self.baseline)
        for t in (13., 14., 15.):
            self.assertAlmostEqual(trial.goals(t, self.baseline)[trial.TARGET],
                                   self.baseline[trial.TARGET]+math.radians(20))

    def test_wave20_only_elbow_torque_threshold_changes_with_original_gains(self):
        gains, torques = dict(trial.GAINS), dict(trial.TORQUES)
        trial.configure_profile('wave20')
        self.assertEqual(trial.GAINS, gains)
        self.assertEqual({key for key in torques if trial.TORQUES[key] != torques[key]}, {trial.TARGET})
        self.assertEqual(trial.GAINS[trial.TARGET], (30., 2.5))
        self.assertEqual(trial.TORQUES[trial.TARGET], 2.5)
        self.send_target(trial.TARGET, self.baseline[trial.TARGET], kp=30., kd=2.5)
        with self.assertRaises(RuntimeError):
            self.send_target(trial.TARGET, self.baseline[trial.TARGET], kp=31., kd=2.5)
        self.w.states[trial.TARGET]['reported_torque_Nm'] = 2.49
        trial.check(self.w, self.baseline, self.baseline, {1})
        self.w.states[trial.TARGET]['reported_torque_Nm'] = 2.51
        with self.assertRaisesRegex(RuntimeError, 'Torque: can1:4'):
            trial.check(self.w, self.baseline, self.baseline, {1})

    def test_wave20_profile_switch_restores_original_reach_and_retract_settings(self):
        original_gains, original_torques = dict(trial.GAINS), dict(trial.TORQUES)
        for destination, amplitude, accept in (('reach', 20., 26.), ('retract', -10., 15.)):
            trial.configure_profile('wave20')
            trial.configure_profile(destination)
            self.assertEqual(trial.GAINS, original_gains)
            self.assertEqual(trial.TORQUES, original_torques)
            self.assertEqual((trial.RAMP_END, trial.OUT_END, trial.PAUSE_END, trial.RETURN_END),
                             (5., 13., 16., 24.))
            self.assertEqual(trial.ACCEPT_AT, accept)
            self.assertAlmostEqual(trial.AMPLITUDE, math.radians(amplitude))
        trial.configure_profile('reach')
        with self.assertRaisesRegex(RuntimeError, 'Unknown'):
            trial.configure_profile('arbitrary')
        self.assertEqual(trial.PROFILE, 'reach')

    def test_wave20_completed_then_holds_origin_until_b_disables_fourteen(self):
        trial.configure_profile('wave20')
        result, tracking, wire, live = self.run_fake_worker('complete')
        self.assertTrue(result['gesture_completed'])
        self.assertTrue(tracking['stream_completed'])
        self.assertTrue(tracking['tracking_accepted'])
        self.assertEqual(len(tracking['endpoints']), 2)
        self.assertGreaterEqual(tracking['endpoints'][0]['requested_t'], 13.)
        self.assertLessEqual(tracking['endpoints'][0]['requested_t'], 15.)
        self.assertEqual(tracking['endpoints'][1]['requested_t'], 25.)
        self.assertAlmostEqual(tracking['elbow_range_deg'][0], 0.)
        self.assertAlmostEqual(tracking['elbow_range_deg'][1], 20.)
        self.assertEqual(result['stop_reason'], 'F710 B stop after completed hold')
        held = [row for row in live if row['elapsed_s'] > 26.]
        self.assertTrue(held)
        for row in held:
            self.assertEqual(row['phase'], 'hold_after_gesture')
            self.assertEqual(row['commands_rad'], self.baseline)
            self.assertEqual({s['status_nibble'] for s in row['states'].values()}, {1})
        after_return = [(q, gain) for stamp, q, gain in wire.command_history if stamp >= 23.]
        self.assertTrue(after_return)
        self.assertTrue(all(q == self.baseline and gain == 1. for q, gain in after_return))
        self.assertTrue(all(stamp >= 28. for _, _, code, stamp in wire.specials if code == 0xfd))

    def use_duet_profile(self):
        trial.configure_profile('duet')
        self.baseline[trial.LEFT_TARGET] = -.006675822079804661
        self.w.origins[trial.LEFT_TARGET] = self.baseline[trial.LEFT_TARGET]
        self.w.states[trial.LEFT_TARGET]['position_rad'] = self.baseline[trial.LEFT_TARGET]

    def test_duet_only_two_elbows_follow_three_bounded_stages(self):
        self.use_duet_profile()
        self.assertEqual(set(trial.ACTIVE_TARGETS), {'can0:4', 'can1:4'})
        self.assertEqual(trial.ACCEPT_AT, 61.)
        previous = dict(self.baseline)
        peak = 0.
        for i in range(3151):
            q = trial.goals(i*.02, self.baseline)
            for key in self.baseline:
                if key in trial.ACTIVE_TARGETS:
                    delta = q[key]-self.baseline[key]
                    self.assertGreaterEqual(delta, -1e-12)
                    self.assertLessEqual(delta, math.radians(20)+1e-12)
                    peak = max(peak, abs(q[key]-previous[key])/.02)
                else:
                    self.assertEqual(q[key], self.baseline[key])
            self.w.command(q, 1.)
            previous = q
        self.assertLess(peak, .082)
        for t, moving in ((14., {'can0:4'}), (32., {'can1:4'}), (50., {'can0:4', 'can1:4'})):
            q = trial.goals(t, self.baseline)
            for key in trial.ACTIVE_TARGETS:
                self.assertAlmostEqual(q[key]-self.baseline[key], math.radians(20) if key in moving else 0.)
        for t in (5., 23., 41., 59., 61., 1000.):
            self.assertEqual(trial.goals(t, self.baseline), self.baseline)
        for key in self.baseline:
            if key not in trial.ACTIVE_TARGETS:
                with self.assertRaises(RuntimeError):
                    self.send_target(key, self.baseline[key]+.01)

    def test_duet_left_start_exception_is_local_and_never_commands_further_negative(self):
        self.use_duet_profile()
        key = trial.LEFT_TARGET
        origin = self.baseline[key]
        lsb = 25./65535
        self.assertEqual(trial.native_lower_bound(key, self.baseline), origin)
        self.send_target(key, origin)
        with self.assertRaises(RuntimeError):
            self.send_target(key, origin-2*lsb)
        self.w.states[key]['position_rad'] = origin-.5*lsb
        trial.check(self.w, self.baseline, self.baseline, {1})
        self.w.states[key]['position_rad'] = origin-1.1*lsb
        with self.assertRaisesRegex(RuntimeError, 'Native'):
            trial.check(self.w, self.baseline, self.baseline, {1})
        for bad_origin in (-math.radians(1), -.1):
            self.w.origins[key] = bad_origin
            with self.assertRaisesRegex(RuntimeError, 'temporary'):
                self.send_target(key, bad_origin)
        self.w.origins[trial.TARGET] = -.001
        with self.assertRaisesRegex(RuntimeError, 'Native'):
            self.send_target(trial.TARGET, -.001)

    def test_duet_symmetric_proximal_gains_and_reset_to_every_old_profile(self):
        default_gains, default_torques = dict(trial.GAINS), dict(trial.TORQUES)
        self.use_duet_profile()
        for bus, motor in trial.hold.JOINTS:
            key = f'{bus}:{motor}'
            self.assertEqual(trial.GAINS[key], (30., 2.5) if motor in (1, 2, 4) else (15., 1.5))
            self.assertEqual(trial.TORQUES[key], 2.5 if motor == 4 else (2. if motor in (1, 2) else .6))
        for destination, expected_times in (
                ('reach', (5., 13., 16., 24., 26.)),
                ('retract', (5., 13., 16., 24., 15.)),
                ('wave20', (5., 13., 15., 23., 25.))):
            trial.configure_profile('duet')
            trial.configure_profile(destination)
            self.assertEqual(trial.ACTIVE_TARGETS, (trial.TARGET,))
            self.assertEqual(trial.GAINS, default_gains)
            expected_torques = dict(default_torques)
            if destination == 'wave20':
                expected_torques[trial.TARGET] = 2.5
            self.assertEqual(trial.TORQUES, expected_torques)
            self.assertEqual((trial.RAMP_END, trial.OUT_END, trial.PAUSE_END,
                              trial.RETURN_END, trial.ACCEPT_AT), expected_times)
            self.assertEqual(trial.native_lower_bound(trial.LEFT_TARGET, self.baseline), 0.)

    def test_duet_left_independent_output_faults_disable_all_fourteen(self):
        self.use_duet_profile()
        for trigger, expected in (('output_mismatch_left', 'Elbow output encoder mismatch'),
                                  ('output_stale_left', 'Elbow output encoder stale/missing')):
            with self.subTest(trigger=trigger):
                result, tracking, _, _ = self.run_fake_worker(trigger)
                self.assertEqual(result['stop_reason'], expected)
                self.assertFalse(result['gesture_completed'])
                self.assertIsNone(tracking)

    def test_duet_full_worker_accepts_each_stage_and_holds_both_origins(self):
        self.use_duet_profile()
        result, tracking, wire, live = self.run_fake_worker('complete')
        self.assertTrue(result['gesture_completed'])
        self.assertTrue(tracking['tracking_accepted'])
        self.assertEqual(len(tracking['endpoints']), 8)
        self.assertEqual(set(tracking['elbows']), set(trial.ACTIVE_TARGETS))
        for key, report in tracking['elbows'].items():
            self.assertTrue(report['tracking_accepted'])
            self.assertEqual(len(report['endpoints']), 4)
            self.assertAlmostEqual(report['range_deg'][0], 0.)
            self.assertAlmostEqual(report['range_deg'][1], 20.)
            self.assertEqual(report['peak_torque_Nm'], 0.)
            self.assertEqual(report['peak_speed_rad_s'], 0.)
        self.assertFalse(tracking['left_start_exception']['zero_calibrated'])
        held = [row for row in live if row['elapsed_s'] > 62.]
        self.assertTrue(held)
        for row in held:
            self.assertEqual(row['phase'], 'hold_after_gesture')
            self.assertEqual(row['commands_rad'], self.baseline)
            self.assertEqual(set(row['output_delta_deg_by_joint']), set(trial.ACTIVE_TARGETS))
            self.assertEqual(row['output_delta_deg'], row['output_delta_deg_by_joint'][trial.TARGET])
            self.assertEqual({state['status_nibble'] for state in row['states'].values()}, {1})
        self.assertTrue(all(stamp >= 63. for _, _, code, stamp in wire.specials if code == 0xfd))

    def test_duet_fast_halves_movement_and_pause_time_without_other_joint_targets(self):
        self.use_duet_profile()
        trial.configure_profile('duet_fast')
        self.assertEqual((trial.RAMP_END, trial.OUT_END, trial.PAUSE_END,
                          trial.RETURN_END, trial.ACCEPT_AT), (5., 9., 10., 32., 34.))
        self.assertEqual(trial.DUET_STAGE_TIMES,
                         ((5., 9., 10., 14.), (14., 18., 19., 23.), (23., 27., 28., 32.)))
        self.assertAlmostEqual(trial.planned_peak_speed(), .16362461737446837)
        previous, peak = dict(self.baseline), 0.
        for i in range(1801):
            q = trial.goals(i*.02, self.baseline)
            for key in self.baseline:
                if key in trial.ACTIVE_TARGETS:
                    delta = q[key]-self.baseline[key]
                    self.assertGreaterEqual(delta, -1e-12)
                    self.assertLessEqual(delta, math.radians(20)+1e-12)
                    peak = max(peak, abs(q[key]-previous[key])/.02)
                else:
                    self.assertEqual(q[key], self.baseline[key])
            self.w.command(q, 1.)
            previous = q
        self.assertGreater(peak, .163)
        self.assertLessEqual(peak, trial.planned_peak_speed())
        for t, moving in ((9.5, {'can0:4'}), (18.5, {'can1:4'}), (27.5, {'can0:4', 'can1:4'})):
            q = trial.goals(t, self.baseline)
            for key in trial.ACTIVE_TARGETS:
                self.assertAlmostEqual(q[key]-self.baseline[key], math.radians(20) if key in moving else 0.)
        for t in (5., 14., 23., 32., 34., 1000.):
            self.assertEqual(trial.goals(t, self.baseline), self.baseline)

    def test_duet_fast_only_two_elbows_receive_higher_actual_speed_threshold(self):
        self.use_duet_profile()
        duet_gains, duet_torques = dict(trial.GAINS), dict(trial.TORQUES)
        trial.configure_profile('duet_fast')
        self.assertEqual(trial.GAINS, duet_gains)
        self.assertEqual(trial.TORQUES, duet_torques)
        self.assertEqual({k for k, limit in trial.SPEEDS.items() if limit != .20},
                         {trial.LEFT_TARGET, trial.TARGET})
        for key in self.baseline:
            self.assertEqual(trial.SPEEDS[key], .35 if key in trial.ACTIVE_TARGETS else .20)
            self.w.states[key]['velocity_rad_s'] = .349 if key in trial.ACTIVE_TARGETS else .199
        trial.check(self.w, self.baseline, self.baseline, {1})
        original = copy.deepcopy(self.w.states)
        for key in self.baseline:
            self.w.states = copy.deepcopy(original)
            self.w.states[key]['velocity_rad_s'] = trial.SPEEDS[key]+.001
            with self.subTest(key=key), self.assertRaisesRegex(RuntimeError, 'Speed: '+key):
                trial.check(self.w, self.baseline, self.baseline, {1})

    def test_duet_fast_switch_restores_every_nonfast_speed_and_duet_timing(self):
        for profile in ('reach', 'retract', 'wave20', 'duet'):
            trial.configure_profile('duet_fast')
            trial.configure_profile(profile)
            self.assertEqual(set(trial.SPEEDS.values()), {.20})
            if profile == 'duet':
                self.assertEqual(trial.DUET_STAGE_TIMES,
                                 ((5., 13., 15., 23.), (23., 31., 33., 41.), (41., 49., 51., 59.)))
                self.assertEqual(trial.ACCEPT_AT, 61.)
                self.assertAlmostEqual(trial.planned_peak_speed(), .08181230868723418)
                self.assertEqual(trial.GAINS[trial.TARGET], (30., 2.5))
                self.assertEqual(trial.TORQUES[trial.LEFT_TARGET], 2.5)

    def test_duet_fast_full_worker_keeps_independent_outputs_then_holds_once(self):
        self.use_duet_profile()
        trial.configure_profile('duet_fast')
        result, tracking, wire, live = self.run_fake_worker('complete')
        self.assertTrue(result['gesture_completed'])
        self.assertTrue(tracking['tracking_accepted'])
        self.assertTrue(tracking['stream_completed'])
        self.assertEqual(tracking['profile'], 'left_then_right_then_both_elbows20_return_fast')
        self.assertAlmostEqual(tracking['planned_peak_speed_rad_s'], .16362461737446837)
        self.assertEqual(tracking['host_speed_thresholds_rad_s'][trial.TARGET], .35)
        self.assertEqual({e['requested_t'] for e in tracking['endpoints']},
                         {9.5, 13.9, 18.5, 22.9, 27.5, 34.})
        self.assertEqual(set(tracking['elbows']), set(trial.ACTIVE_TARGETS))
        self.assertEqual(len(tracking['endpoints']), 8)
        for report in tracking['elbows'].values():
            self.assertAlmostEqual(report['range_deg'][1], 20.)
            self.assertTrue(report['tracking_accepted'])
            self.assertEqual(report['peak_speed_rad_s'], 0.)  # Fake measured values, not command speed.
        held = [row for row in live if row['elapsed_s'] > 35.]
        self.assertTrue(held)
        for row in held:
            self.assertEqual(row['phase'], 'hold_after_gesture')
            self.assertEqual(row['commands_rad'], self.baseline)
            self.assertEqual(set(row['output_delta_deg_by_joint']), set(trial.ACTIVE_TARGETS))
            self.assertEqual({state['status_nibble'] for state in row['states'].values()}, {1})
        self.assertTrue(all(stamp >= 36. for _, _, code, stamp in wire.specials if code == 0xfd))
        for trigger in ('output_mismatch_left', 'output_stale_left'):
            failed, failed_tracking, _, _ = self.run_fake_worker(trigger)
            self.assertIn('Elbow output encoder', failed['stop_reason'])
            self.assertFalse(failed['gesture_completed'])
            self.assertIsNone(failed_tracking)


if __name__ == '__main__':
    unittest.main()
