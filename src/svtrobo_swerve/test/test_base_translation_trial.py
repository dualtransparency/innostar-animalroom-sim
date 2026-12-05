"""Offline admission, lease, stop-proof and one-shot tests; all device IO faked."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import base_translation_trial as trial


def input_record(now=100., **changes):
    value = dict(boot_id=trial.ipc.BOOT, monotonic_s=now, request_id='previous',
        armed=False, active=False, awaiting_terminal=False, neutral=True,
        direction=None, sent_twist=[0., 0., 0.],
        arm_resident=dict(owner_id=None, stop_token=None))
    value.update(changes)
    return value


CONFIG = dict(wheel_perimeter_m=.647, calibration_id='calibration')


def odometry(now=100., x=0., speed=0.):
    return dict(boot_id=trial.ipc.BOOT, session_id='odom-session', calibration_id='calibration',
        config=dict(CONFIG), online=True, valid=True, monotonic_s=now, sample_time_s=now,
        x_m=x, y_m=0., yaw_rad=0., path_m=x, vx_m_s=speed, vy_m_s=0., wz_rad_s=0., gap_count=0,
        feedback=dict(valid=True, steering_rad=[0.]*4, source_times_s=[now]*8,
                      fault_codes=dict(steering=[0]*4)))


class FaultHeld(RuntimeError):
    pass


class Harness:
    def __init__(self, direction='up', stop_confirmed=True, cancel=False, signal_during_prepare=False):
        self.now, self.x, self.speed = 100., 0., 0.
        self.ready_count = 0
        self.commands = []
        self.terminal = False
        self.direction, self.stop_confirmed = direction, stop_confirmed
        self.cancel, self.signal_during_prepare = cancel, signal_during_prepare
        self.monitor_count = 0

    def sleep(self, dt):
        self.x += self.speed*dt
        self.now += dt

    def read(self, path):
        if path != trial.ipc.INPUT:
            raise AssertionError('Unexpected read '+str(path))
        if self.ready_count < 2:
            return input_record(self.now, armed=self.ready_count == 1)
        active = not self.terminal and not (self.cancel and self.x > .02)
        return input_record(self.now, request_id='new-physical-request', armed=active,
                            active=active, awaiting_terminal=not self.terminal,
                            direction=self.direction)

    def output(self, request_id, phase, **fields):
        self.commands.append(dict(request_id=request_id, phase=phase, **copy.deepcopy(fields)))
        if fields.get('reason') == 'base_trial_ready':
            self.ready_count += 1
        if fields.get('reason') == 'coordinator_stopped' and phase in ('finished', 'aborted'):
            self.terminal = True
        state = fields.get('distance_control') or {}
        self.speed = state.get('command_rpm', 0)*.647/60. if fields.get('base_velocity', [0.,0.,0.])[0] else 0.

    def odometry(self):
        return odometry(self.now, self.x, self.speed)

    def monitor(self, **kwargs):
        self.monitor_count += 1
        if kwargs.get('max_speed_m_s') != .06 or kwargs.get('distance_limit_m') != .30:
            raise AssertionError('Unexpected monitor limits')
        return self

    def open(self): return self
    def close(self): pass
    def poll(self): pass
    def reset_distance(self): pass
    def health(self, stationary=False): return dict(observed_wheel_travel_min_m=self.x)
    def snapshot(self): return self.health()
    def __enter__(self): return self
    def __exit__(self, *unused): pass

    def prepare(self, request_id, direction, monitor):
        if direction != 'up' or request_id != 'new-physical-request':
            raise AssertionError('Invalid prepare request')
        if self.signal_during_prepare:
            trial.stop_requested()
            trial.require_running()

    def install(self, stack):
        stack.enter_context(patch.object(trial.time, 'monotonic', lambda: self.now))
        stack.enter_context(patch.object(trial.time, 'sleep', self.sleep))
        stack.enter_context(patch.object(trial.ipc, 'read', self.read))
        stack.enter_context(patch.object(trial, 'BaseMotionMonitor', self.monitor))
        stack.enter_context(patch.object(trial.coordinator, 'output', self.output))
        stack.enter_context(patch.object(trial.coordinator, 'load_odometry_config', lambda: dict(CONFIG)))
        stack.enter_context(patch.object(trial.coordinator, 'read_distance_odometry', self.odometry))
        stack.enter_context(patch.object(trial.coordinator, 'prepare_steering', self.prepare))
        self.proof = stack.enter_context(patch.object(trial.coordinator, 'verify_base_stopped',
            return_value=dict(confirmed=self.stop_confirmed)))
        self.hold = stack.enter_context(patch.object(trial, 'fault_hold', side_effect=FaultHeld('held')))
        stack.enter_context(patch.object(trial.coordinator, 'STOPPED', False))
        stack.enter_context(patch.object(trial.coordinator, 'RESIDENT', None))


class TrialTests(unittest.TestCase):
    def test_default_main_only_prints_plan(self):
        with patch.object(trial, 'execute_once') as execute, \
                patch.object(trial, 'BaseMotionMonitor') as monitor, \
                patch.object(trial.coordinator, 'output') as output, \
                contextlib.redirect_stdout(io.StringIO()) as captured:
            self.assertEqual(trial.main([]), 0)
        self.assertEqual(json.loads(captured.getvalue())['target_distance_m'], .20)
        execute.assert_not_called(); monitor.assert_not_called(); output.assert_not_called()

    def test_invalid_startup_never_changes_ipc_or_verifies_others_stop(self):
        cases = [input_record(armed=True), input_record(active=True),
                 input_record(awaiting_terminal=True), input_record(neutral=False),
                 input_record(arm_resident={'owner_id':'other-owner'}),
                 input_record(99.), input_record(request_id={}), []]
        for initial in cases:
            with self.subTest(initial=initial), tempfile.TemporaryDirectory() as directory, \
                    patch.object(trial.time, 'monotonic', return_value=100.), \
                    patch.object(trial.ipc, 'read', return_value=initial), \
                    patch.object(trial.coordinator, 'STOPPED', False), \
                    patch.object(trial.coordinator, 'output') as output, \
                    patch.object(trial.coordinator, 'verify_base_stopped') as proof, \
                    patch.object(trial, 'BaseMotionMonitor') as monitor:
                self.assertEqual(trial.execute_once(Path(directory)), 1)
                result = json.loads((Path(directory)/'result.json').read_text())
                self.assertTrue(result['admission_rejected'])
                self.assertFalse(result['stop_confirmed'])
                output.assert_not_called(); proof.assert_not_called(); monitor.assert_not_called()

    def test_steering_uses_actual_four_source_times_and_fault_bits(self):
        trial.check_steering(odometry(), 100., aligned=True)
        cases = []
        for field, value in [('steering_rad', [.041, 0., 0., 0.]),
                             ('steering_rad', [float('nan')]*4),
                             ('source_times_s', [100.]*7),
                             ('source_times_s', [100.]*4+[99.84, 100., 100., 100.]),
                             ('source_times_s', [100.]*4+[100.001]*4),
                             ('fault_codes', {'steering':[0,0,1,0]}),
                             ('fault_codes', {'steering':[False,0,0,0]}),
                             ('valid', False)]:
            sample = odometry();sample['feedback'][field] = value;cases.append(sample)
        sample = odometry();sample['monotonic_s'] = 99.84;cases.append(sample)
        for sample in cases:
            with self.assertRaises(RuntimeError):
                trial.check_steering(sample, 100., aligned=True)
        sample = odometry();sample['feedback']['steering_rad']=[1.]*4
        trial.check_steering(sample, 100., aligned=False)

    def test_identity_or_gap_change_during_preparation_is_rejected(self):
        first = trial.make_controller(CONFIG);first.anchor(odometry(), 100.)
        for change in ({'session_id':'new'}, {'gap_count':1}):
            sample=odometry();sample.update(change)
            other=trial.make_controller(CONFIG);other.anchor(sample, 100.)
            with self.assertRaises(RuntimeError):trial.check_continuity(first,other)

    def run_harness(self, harness, *, result_write_failure=False):
        with tempfile.TemporaryDirectory() as directory, contextlib.ExitStack() as stack:
            harness.install(stack)
            folder=Path(directory)
            if result_write_failure:
                original_write=trial.ipc.write
                def write(path, record):
                    if path.name == 'result.json': raise OSError('simulated disk full')
                    return original_write(path, record)
                stack.enter_context(patch.object(trial.ipc, 'write', write))
            code=trial.execute_once(folder)
            return code, json.loads((folder/'result.json').read_text())

    def test_full_fake_trial_stops_acks_and_cannot_repeat(self):
        harness=Harness()
        code,result=self.run_harness(harness)
        self.assertEqual(code,0)
        self.assertTrue(result['completed']);self.assertTrue(result['stop_confirmed'])
        self.assertTrue(result['f710_terminal_ack'])
        self.assertLessEqual(abs(result['distance_control']['progress_m']-.20),.005)
        self.assertEqual(result['arm_hand_writes'],0)
        self.assertEqual(harness.monitor_count,2)
        positive=[s for s in harness.commands if s.get('base_velocity',[0])[0] > 0]
        self.assertTrue(positive)
        self.assertTrue(all(s['request_id']=='new-physical-request' and s['phase']=='running' for s in positive))
        self.assertTrue(all(s['base_velocity'][0] <= .05 for s in positive))
        self.assertEqual(harness.commands[-1]['reason'],'coordinator_stopped')
        harness.proof.assert_called_once();harness.hold.assert_not_called()

    def test_other_direction_consumes_trial_without_moving(self):
        harness=Harness(direction='left')
        code,result=self.run_harness(harness)
        self.assertEqual(code,1);self.assertFalse(result['completed'])
        self.assertIn('Only UP',result['error'])
        self.assertFalse(any(s.get('base_velocity',[0])[0] for s in harness.commands))
        self.assertTrue(result['f710_terminal_ack'])

    def test_disarm_during_action_produces_zero_then_stop_proof(self):
        harness=Harness(cancel=True)
        code,result=self.run_harness(harness)
        self.assertEqual(code,1);self.assertFalse(result['completed'])
        self.assertLess(harness.x,.20)
        self.assertTrue(result['stop_confirmed'])
        self.assertEqual(harness.speed,0.)
        harness.proof.assert_called_once()

    def test_signal_is_forwarded_into_shared_prepare_cancellation(self):
        harness=Harness(signal_during_prepare=True)
        code,result=self.run_harness(harness)
        self.assertEqual(code,1);self.assertIn('interrupted',result['error'])
        self.assertFalse(any(s.get('base_velocity',[0])[0] for s in harness.commands))
        harness.proof.assert_called_once()

    def test_unconfirmed_stop_and_failed_result_write_keep_fault_ownership(self):
        for harness,write_failure in [(Harness(stop_confirmed=False),False),(Harness(),True)]:
            with self.subTest(write_failure=write_failure):
                with self.assertRaises(FaultHeld):
                    self.run_harness(harness,result_write_failure=write_failure)
                harness.hold.assert_called_once()
                self.assertFalse(harness.terminal)
                self.assertEqual(harness.speed,0.)

    def test_malformed_terminal_input_cannot_be_mistaken_for_ack(self):
        harness=Harness()
        with tempfile.TemporaryDirectory() as directory, contextlib.ExitStack() as stack:
            harness.install(stack)
            stack.enter_context(patch.object(trial.ipc,'read',return_value=[]))
            with self.assertRaises(FaultHeld):
                trial.finish_ack('new-physical-request',dict(completed=True,stop_confirmed=True,error=None),Path(directory))
            harness.hold.assert_called_once()


if __name__ == '__main__':
    unittest.main()
