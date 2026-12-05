"""Safety regression tests use fake sockets only; never connect to hardware."""
import copy
import math
from pathlib import Path
import sys
import json
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import arm_microtrial as trial


class FakeSocket:
    def __init__(self):
        self.sent = []

    def send(self, data):
        self.sent.append(data)
        return len(data)


class MicrotrialSafety(unittest.TestCase):
    def setUp(self):
        self.w = trial.Wire.__new__(trial.Wire)
        self.w.target_bus = 'can1'
        self.w.allow_commands = True
        self.w.motion_center = .12
        self.w.limits = {'can1:5': (12.5, 30., 10.)}
        self.w.sockets = {'can0': FakeSocket(), 'can1': FakeSocket()}
        self.base = {f'{bus}:{m}': 0. for bus in ('can0', 'can1') for m in range(1, 8)}
        self.states = {k: {'time': 1., 'position_rad': 0., 'velocity_rad_s': 0.,
                      'reported_torque_Nm': 0., 'status_nibble': 1 if k == 'can1:5' else 0,
                      'mos_temperature_C': 28, 'rotor_temperature_C': 26} for k in self.base}

    def check(self, states):
        trial.check_state(states, self.base, 'can1:5', 1.02, True, 0.)

    def test_nominal_feedback(self):
        self.check(self.states)

    def test_feedback_faults_prevent_next_target(self):
        faults = [('can1:5', 'time', .5), ('can1:5', 'status_nibble', 9),
                  ('can1:5', 'position_rad', .08), ('can1:5', 'velocity_rad_s', .3),
                  ('can1:5', 'reported_torque_Nm', 1.), ('can1:5', 'position_rad', math.nan),
                  ('can0:4', 'position_rad', .03), ('can0:2', 'status_nibble', 1),
                  ('can0:1', 'mos_temperature_C', 70), ('can0:7', 'time', 3.)]
        for key, field, value in faults:
            with self.subTest(key=key, field=field, value=value):
                states = copy.deepcopy(self.states)
                states[key][field] = value
                with self.assertRaises(RuntimeError):
                    self.check(states)

    def test_missing_motor_rejected(self):
        del self.states['can0:1']
        with self.assertRaises(RuntimeError):
            self.check(self.states)

    def test_only_selected_joint_can_receive_enable(self):
        for bus, motor, code in [('can0', 5, 0xfc), ('can1', 1, 0xfc),
                                 ('can1', 5, 0xfe), ('can1', 0x27, 0xfc)]:
            with self.subTest(bus=bus, motor=motor, code=code):
                with self.assertRaises(RuntimeError):
                    self.w.send(bus, motor, b'\xff'*7+bytes((code,)), kind='special')
        self.assertFalse(self.w.sockets['can1'].sent)

    def test_far_goal_or_excessive_gains_rejected_at_wire(self):
        for q, kp, kd in [(0., trial.KP, trial.KD), (.12, 20., trial.KD),
                          (.12, trial.KP, 0.), (10., trial.KP, trial.KD)]:
            with self.assertRaises(RuntimeError):
                self.w.send('can1', 5, trial.mit(q, kp, kd, (12.5, 30., 10.)), kind='mit')
        self.assertFalse(self.w.sockets['can1'].sent)

    def test_enable_requires_explicit_write_unlock(self):
        self.w.allow_commands = False
        with self.assertRaises(RuntimeError):
            self.w.special(0xfc)

    def test_flash_and_other_parameter_writes_rejected(self):
        for d in [bytes.fromhex('0500aa0000000000'), bytes.fromhex('0500550a02000000'),
                  bytes.fromhex('0100550910270000')]:
            with self.assertRaises(RuntimeError):
                self.w.send('can1', 0x7ff, d, kind='timeout')

    def test_command_envelope_accepts_whole_smooth_path(self):
        last = 0.
        dt = .005
        speeds = []
        for i in range(3201):
            q = trial.waypoint(i*dt, trial.MAX_AMPLITUDE)
            self.assertLessEqual(abs(q), trial.MAX_AMPLITUDE+1e-12)
            self.w.send('can1', 5, trial.mit(.12+q, trial.KP, trial.KD, (12.5, 30., 10.)), kind='mit')
            if i:
                speeds.append((q-last)/dt)
            last = q
        self.assertLess(max(map(abs, speeds)), .0164)
        self.assertAlmostEqual(last, 0.)

    def test_invalid_amplitude_rejected(self):
        for a in (0., -.01, .04, math.nan, math.inf):
            with self.assertRaises(RuntimeError):
                trial.waypoint(0., a)

    def test_stream_completion_does_not_mean_motion_was_achieved(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            rows = [{'t': t, 'states': self.states} for t in (6., 10., 14., 19.8)]
            (folder/'samples.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            report = trial.analyze_samples(folder, self.base, 'can1:5', math.radians(2))
            self.assertFalse(report['tracking_accepted'])

    def test_worker_disables_after_uncommanded_joint_motion(self):
        clock = [0.]
        instances = []

        def now():
            clock[0] += .002
            return clock[0]

        class FakeWire:
            def __init__(self, bus):
                self.target_bus = bus
                self.states = copy.deepcopy(outer.states)
                self.states['can1:5']['status_nibble'] = 0
                self.commands = []
                self.enabled_cycles = 0
                instances.append(self)

            def refresh(self):
                if self.states['can1:5']['status_nibble']:
                    self.enabled_cycles += 1
                for s in self.states.values():
                    s['time'] = now()
                if self.enabled_cycles >= 3:
                    self.states['can1:2']['velocity_rad_s'] = .07

            def receive(self, *args, **kwargs):
                pass

            def send(self, bus, motor, data, **kwargs):
                self.commands.append((bus, motor, data))

            def special(self, code):
                self.commands.append(code)
                self.states['can1:5']['status_nibble'] = 1 if code == 0xfc else 0

            def query(self, *args):
                self.states['can1:5']['time'] = now()

            def close(self):
                pass

        class Noop:
            def poll(self):
                pass

            def close(self):
                pass

            def send_bytes(self, _):
                pass

        outer = self
        with tempfile.TemporaryDirectory() as d:
            with patch.object(trial, 'Wire', FakeWire), patch.object(trial, 'StopInput', Noop), \
                 patch.object(trial.time, 'monotonic', now), patch.object(trial.time, 'sleep'), \
                 patch.object(trial.signal, 'signal'):
                trial.worker('can1', self.base, self.w.limits, math.radians(2), Path(d), Noop())
            result = json.loads((Path(d)/'worker_result.json').read_text())
        self.assertFalse(result['completed'])
        self.assertEqual(result['stop_reason'], 'Uncommanded joint moving: can1:2')
        self.assertEqual(result['abort_feedback']['can1:2']['velocity_rad_s'], .07)
        self.assertIn(0xfc, instances[0].commands)
        self.assertEqual(instances[0].commands[-1], 0xfd)
        self.assertEqual(result['disabled_state']['status_nibble'], 0)


if __name__ == '__main__':
    unittest.main()
