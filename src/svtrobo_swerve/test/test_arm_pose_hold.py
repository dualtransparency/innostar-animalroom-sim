"""Offline tests: no CAN sockets or motor access."""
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
import arm_pose_hold as hold


class Sink:
    def __init__(self):
        self.sent = []

    def send(self, frame):
        self.sent.append(frame)
        return len(frame)


class HoldTests(unittest.TestCase):
    def setUp(self):
        self.w = hold.HoldWire.__new__(hold.HoldWire)
        self.w.sockets = {'can0': Sink(), 'can1': Sink()}
        self.w.allow_commands = True
        self.w.origins = {f'{b}:{m}': .01*m for b, m in hold.JOINTS}
        self.w.limits = {f'{b}:{m}': (12.5, 45., 54.) if m < 3 else
                         ((12.5, 10., 28.) if m < 5 else (12.5, 30., 10.))
                         for b, m in hold.JOINTS}
        self.w.states = {k: {'time': time.monotonic(), 'status_nibble': 1,
                 'position_rad': q, 'velocity_rad_s': 0., 'reported_torque_Nm': 0.,
                 'mos_temperature_C': 28, 'rotor_temperature_C': 28}
                         for k, q in self.w.origins.items()}

    def test_all_fourteen_commands_are_fixed_measured_targets(self):
        for gain in (0., 1., 5., 15.):
            self.w.command_all(gain)
        for bus, sink in self.w.sockets.items():
            self.assertEqual(len(sink.sent), 28)
            for frame in sink.sent:
                cid, n, flags, data = struct.unpack('=IBB2x64s', frame)
                self.assertEqual((n, flags), (8, 1))
                self.assertEqual((data[0] << 8) | data[1],
                    hold.common.uint(self.w.origins[f'{bus}:{cid}'], -12.5, 12.5, 16))

    def test_any_new_target_or_excess_gain_is_rejected(self):
        for key, q in self.w.origins.items():
            bus, m = key.split(':')
            for offset, kp, kd in ((.001, 15., 1.5), (-.001, 15., 1.5),
                                   (0., 20., 1.5), (0., 15., 0.)):
                with self.assertRaises(RuntimeError):
                    self.w.send(bus, int(m), hold.common.mit(q+offset, kp, kd, self.w.limits[key]), kind='mit')
        self.assertFalse(any(s.sent for s in self.w.sockets.values()))

    def test_zero_flash_hands_and_non_arm_ids_are_rejected(self):
        for bus, cid, code in (('can0', 5, 0xfe), ('can1', 7, 0xfb),
                               ('can0', 8, 0xfc), ('can1', 0x27, 0xfc), ('can2', 1, 0xfc)):
            with self.assertRaises(RuntimeError):
                self.w.send(bus, cid, b'\xff'*7+bytes((code,)), kind='special')
        for op, count in ((0xaa, 0), (0x55, 50000)):
            with self.assertRaises(RuntimeError):
                self.w.send('can0', 0x7ff, bytes((1, 0, op, 9))+struct.pack('<I', count), kind='timeout')

    def test_missing_stale_fault_drift_speed_torque_and_temperature_abort(self):
        hold.check(self.w, self.w.origins, {1})
        original = copy.deepcopy(self.w.states)
        for key in self.w.origins:
            for field, value in (('time', -1.), ('status_nibble', 0), ('status_nibble', 9),
                         ('position_rad', self.w.origins[key]+math.radians(2.1)),
                         ('velocity_rad_s', .21), ('reported_torque_Nm', .61),
                         ('mos_temperature_C', 50), ('position_rad', math.nan)):
                self.w.states = copy.deepcopy(original)
                self.w.states[key][field] = value
                with self.assertRaises(RuntimeError):
                    hold.check(self.w, self.w.origins, {1})
        self.w.states = copy.deepcopy(original)
        self.w.states.pop('can0:1')
        with self.assertRaisesRegex(RuntimeError, 'Missing'):
            hold.check(self.w, self.w.origins, {1})

    def test_partial_enable_still_checks_motion_limits(self):
        self.w.states['can0:2']['status_nibble'] = 0
        hold.check(self.w, self.w.origins, {0, 1})
        self.w.states['can0:2']['reported_torque_Nm'] = .7
        with self.assertRaisesRegex(RuntimeError, 'Torque'):
            hold.check(self.w, self.w.origins, {0, 1})

    def run_fake_worker(self, trigger):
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
                self.specials, self.cycles = [], 0
                wires.append(self)

            def refresh(self):
                if all(s['status_nibble'] == 1 for s in self.states.values()):
                    self.cycles += 1
                for s in self.states.values():
                    s['time'] = now()
                if trigger == 'torque' and self.cycles >= 3:
                    self.states['can0:2']['reported_torque_Nm'] = .7

            def receive(self, *_args, **_kwargs):
                pass

            def query(self, bus, m):
                self.states[f'{bus}:{m}']['time'] = now()

            def special(self, bus, m, code):
                self.specials.append((bus, m, code))
                self.states[f'{bus}:{m}']['status_nibble'] = 1 if code == 0xfc else 0

            def send(self, *_args, **_kwargs):
                pass

            def command_all(self, _):
                pass

            def close(self):
                pass

        class Noop:
            def poll(self):
                if trigger == 'B' and wires and wires[0].cycles >= 3:
                    raise RuntimeError('F710 B stop')

            def close(self):
                pass

            def send_bytes(self, _):
                pass

        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            with patch.object(hold, 'HoldWire', FakeWire), patch.object(hold.common, 'StopInput', Noop), \
                 patch.object(hold.time, 'monotonic', now), patch.object(hold.time, 'sleep'), \
                 patch.object(hold.signal, 'signal'), patch.object(hold, 'STATE', folder/'live.json'):
                hold.worker(self.w.origins, self.w.limits, folder, Noop())
            result = json.loads((folder/'worker_result.json').read_text())
        self.assertTrue(result['enabled_confirmed'])
        self.assertEqual(wires[0].specials[-14:], [(b, m, 0xfd) for b, m in hold.JOINTS])
        self.assertEqual({s['status_nibble'] for s in result['disabled_states'].values()}, {0})
        return result

    def test_torque_fault_disables_all_fourteen(self):
        self.assertEqual(self.run_fake_worker('torque')['stop_reason'], 'Torque: can0:2')

    def test_b_stop_disables_all_fourteen(self):
        self.assertEqual(self.run_fake_worker('B')['stop_reason'], 'F710 B stop')


if __name__ == '__main__':
    unittest.main()
