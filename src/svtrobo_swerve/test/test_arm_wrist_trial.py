"""No hardware access: coordinated wrist command and feedback safety checks."""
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

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import arm_wrist_trial as trial
import arm_microtrial as single
from upper_body_telemetry import UpperBodyReader


class Sink:
    def __init__(self):
        self.sent = []

    def send(self, data):
        self.sent.append(data)
        return len(data)


class WristSafety(unittest.TestCase):
    def setUp(self):
        self.baseline = {f'{bus}:{m}': 0. for bus in ('can0', 'can1') for m in range(1, 8)}
        self.w = trial.WristWire.__new__(trial.WristWire)
        self.w.allow_commands = True
        self.w.origins = {5: 0., 6: 0., 7: 0.}
        self.w.limits = {k: (12.5, 30., 10.) for k in self.baseline}
        self.w.target_bus = 'can1'
        self.w.sockets = {'can0': Sink(), 'can1': Sink()}
        self.w.params = {}
        self.w.states = {k: {'time': time.monotonic(), 'position_rad': 0., 'velocity_rad_s': 0.,
                   'reported_torque_Nm': 0., 'mos_temperature_C': 28, 'rotor_temperature_C': 27,
                   'status_nibble': 1 if k in ('can1:5', 'can1:6', 'can1:7') else 0}
                         for k in self.baseline}

    def test_all_samples_respect_small_envelope_and_j7_hold(self):
        previous = trial.goals(0, self.baseline)
        for i in range(2201):
            q = trial.goals(i*.01, self.baseline)
            self.assertEqual(q[7], 0.)
            for m in trial.AMPLITUDES:
                self.w.command(m, q[m], trial.KP)
                self.assertLess(abs(q[m]-previous[m])/.01, .025)
            previous = q
        self.assertEqual(previous, {5: 0., 6: 0., 7: 0.})

    def test_other_joint_left_bus_and_reset_rejected(self):
        for bus, m, code in [('can1', 1, 0xfc), ('can0', 5, 0xfc),
                             ('can1', 7, 0xfe), ('can1', 0x27, 0xfc)]:
            with self.assertRaises(RuntimeError):
                self.w.send(bus, m, b'\xff'*7+bytes((code,)), kind='special')
        self.assertFalse(self.w.sockets['can1'].sent)

    def test_j7_or_reverse_or_large_goal_rejected(self):
        for m, q in ((7, .01), (6, .08), (5, .12), (5, -.01)):
            with self.assertRaises(RuntimeError):
                self.w.command(m, q, trial.KP)

    def test_actual_limits_and_nonselected_joints_still_stop(self):
        cases = [('can1:6', 'reported_torque_Nm', .61), ('can1:7', 'position_rad', .04),
                 ('can1:5', 'velocity_rad_s', .21), ('can0:5', 'velocity_rad_s', -.05128),
                 ('can1:2', 'position_rad', .02), ('can1:6', 'status_nibble', 9),
                 ('can1:5', 'time', -1.), ('can1:6', 'position_rad', math.nan)]
        original = copy.deepcopy(self.w.states)
        for key, field, value in cases:
            self.w.states = copy.deepcopy(original)
            self.w.states[key][field] = value
            with self.subTest(key=key, field=field):
                with self.assertRaises(RuntimeError):
                    trial.check(self.w, self.baseline, {5: 0., 6: 0., 7: 0.}, True)

    def test_output_encoder_disagreement_stops(self):
        origins = {5: 0., 6: 0., 7: 0.}
        self.w.params = {('can1', m, 81): (0., time.monotonic()) for m in origins}
        trial.check_output_encoders(self.w, self.baseline, origins)
        self.w.params[('can1', 6, 81)] = (.025, time.monotonic())
        with self.assertRaisesRegex(RuntimeError, 'mismatch'):
            trial.check_output_encoders(self.w, self.baseline, origins)

    def test_register_replies_are_never_telemetry_positions(self):
        reader = UpperBodyReader.__new__(UpperBodyReader)
        reader.parameters = {'can1': {}}
        reader.arms = {'can1': {}}
        for code, rid in ((0x33, 9), (0x33, 80), (0x33, 81), (0x55, 9)):
            data = bytes((5, 0, code, rid))+struct.pack('<f', .2)
            reader.receive('can1', struct.pack('=IBB2x64s', 0x15, 8, 1, data))
        self.assertEqual(reader.arms['can1'], {})

    def test_wire_parser_separates_output_parameter_from_motor_state(self):
        class Source:
            def __init__(self):
                self.pending = True

            def recvmsg(self, *_):
                if not self.pending:
                    raise BlockingIOError
                self.pending = False
                stamp = time.time_ns()
                frame = struct.pack('=IBB2x64s', 0x15, 8, 1,
                                    bytes((5, 0, 0x33, 81))+struct.pack('<f', .2))
                return frame, [(single.socket.SOL_SOCKET, 35, struct.pack('ll', stamp//10**9, stamp%10**9))], 0, None
        source = Source()
        self.w.sockets = {'can1': source}
        self.w.states = {}
        with patch.object(single.select, 'select', return_value=([source], [], [])):
            self.w.receive()
        self.assertEqual(self.w.states, {})
        self.assertAlmostEqual(self.w.params[('can1', 5, 81)][0], .2)

    def test_fault_in_worker_disables_all_three(self):
        clock, wires = [0.], []
        outer = self

        def now():
            clock[0] += .001
            return clock[0]

        class FakeWire:
            def __init__(self):
                self.states = copy.deepcopy(outer.w.states)
                for s in self.states.values():
                    s['status_nibble'] = 0
                self.params, self.specials, self.cycles = {}, [], 0
                wires.append(self)

            def refresh(self):
                if self.states['can1:5']['status_nibble']:
                    self.cycles += 1
                for s in self.states.values():
                    s['time'] = now()
                if self.cycles >= 3:
                    self.states['can1:6']['reported_torque_Nm'] = .7

            def receive(self, *_args, **_kwargs):
                pass

            def query(self, bus, m, rid=None):
                if rid == 81:
                    self.params[(bus, m, rid)] = (0., now())
                self.states[f'{bus}:{m}']['time'] = now()

            def special(self, m, code):
                self.specials.append((m, code))
                self.states[f'can1:{m}']['status_nibble'] = 1 if code == 0xfc else 0

            def command(self, *_):
                pass

            def close(self):
                pass

        class Noop:
            def poll(self):
                pass

            def close(self):
                pass

            def send_bytes(self, _):
                pass

        with tempfile.TemporaryDirectory() as folder:
            with patch.object(trial, 'WristWire', FakeWire), patch.object(single, 'StopInput', Noop), \
                 patch.object(trial.time, 'monotonic', now), patch.object(trial.time, 'sleep'), \
                 patch.object(trial.signal, 'signal'):
                trial.worker(self.baseline, self.w.limits, {5: 0., 6: 0., 7: 0.}, Path(folder), Noop())
            result = json.loads((Path(folder)/'worker_result.json').read_text())
        self.assertEqual(result['stop_reason'], 'Torque: can1:6')
        self.assertFalse(result['completed'])
        self.assertEqual(wires[0].specials[-3:], [(5, 0xfd), (6, 0xfd), (7, 0xfd)])
        self.assertEqual({s['status_nibble'] for s in result['disabled_states'].values()}, {0})


if __name__ == '__main__':
    unittest.main()
