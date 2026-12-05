"""Data-boundary regression tests; no ROS, CAN, motors or graphical simulation."""
import copy
import json
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
from whole_robot_mapping import convert_position, prepare_sample


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT / 'simulation/config/whole_robot_mapping.json').read_text())
        self.entries = {e['model_joint']: e for e in self.config['joints']}
        now = 10_000_000_000
        self.snapshot = {'kind': 'whole_robot_recorded_snapshot', 'boot_id': 'fixture',
            'captured_monotonic_ns': now,
            'upper_body': {'online': True, 'boot_id': 'fixture', 'monotonic_ns': now,
                'physical_mapping': {'can0': 'left', 'can1': 'right'},
                'arms': {'left': {'1': {'valid': True, 'bus': 'can0', 'status_nibble': 0,
                                       'monotonic_ns': now}}},
                'joints': {'openarm_left_joint1': {'valid': True, 'position_rad': .2,
                                                 'monotonic_ns': now}},
                'hands': {'left': {'valid': True, 'bus': 'can0', 'can_id': 0x28,
                    'fields': {'position_raw': {'values': [0, 128, 255, 0, 127, 42], 'monotonic_ns': now},
                               'fault_raw': {'values': [0] * 6, 'monotonic_ns': now}}}}},
            'ros_topics': {topic: {'data': data, 'received_monotonic_ns': now} for topic, data in [
                ('/all_steering_angles', [.1, .2, .3, .4]),
                ('/all_wheel_position', [-100., 100., -100., -100.]),
                ('/aimotor/position_state', 57.78)]}}

    def report(self):
        return prepare_sample(self.config, self.snapshot, True)[1]

    def test_uncalibrated_requires_explicit_candidate_mode(self):
        _, report = prepare_sample(self.config, self.snapshot)
        self.assertEqual(report['mapped_count'], 0)
        self.assertEqual(report['withheld_count'], 35)

    def test_steer_zero_is_not_subtracted_twice(self):
        report = self.report()
        for corner, value in zip(('front_left', 'front_right', 'rear_left', 'rear_right'), [.1, .2, .3, .4]):
            self.assertAlmostEqual(report['mapped'][corner + '_steer_joint']['model_position'], value)

    def test_front_hub_channel_swap_and_encoder_sign(self):
        for entry in self.config['joints']:
            if entry['model_joint'].endswith('_wheel_joint'):
                entry.update(preview_enabled=True, counts_per_output_revolution=1000.)
        report = self.report()
        for corner in ('front_left', 'front_right', 'rear_left', 'rear_right'):
            self.assertAlmostEqual(report['mapped'][corner + '_wheel_joint']['model_position'], .2 * math.pi)
        self.assertEqual(self.entries['front_left_wheel_joint']['feedback']['index'], 1)
        self.assertEqual(self.entries['front_right_wheel_joint']['feedback']['index'], 0)

    def test_rpm_sign_is_opposite_encoder_sign(self):
        rpm = [2., -2., 2., 2.]
        for entry in self.config['joints']:
            if entry['model_joint'].endswith('_wheel_joint'):
                v = entry['velocity_feedback']
                self.assertEqual(v['sign_to_model'], -entry['sign'])
                self.assertGreater(rpm[v['index']] * v['sign_to_model'], 0)
                wrong = dict(entry, source_unit='rpm')
                with self.assertRaises(ValueError): convert_position(wrong, 2.)

    def test_hand_channel_order_and_no_hidden_limit_rescaling(self):
        mapped = self.report()['mapped']
        self.assertAlmostEqual(mapped['lh_thumb_cmc_pitch']['model_position'], .58)
        self.assertAlmostEqual(mapped['lh_thumb_cmc_yaw']['model_position'], 127 / 255 * 1.36)
        self.assertAlmostEqual(mapped['lh_index_mcp_pitch']['model_position'], 0.)

    def test_unknown_lift_and_encoder_scales_are_withheld_even_in_candidate_mode(self):
        for entry in self.config['joints']: entry['preview_enabled'] = True
        report = self.report()
        self.assertNotIn('lift_joint', report['mapped'])
        self.assertNotIn('front_left_wheel_joint', report['mapped'])
        self.assertIn('raw-to-model', report['withheld']['lift_joint']['reason'])

    def test_old_boot_and_old_joint_feedback_are_rejected(self):
        self.snapshot['upper_body']['boot_id'] = 'old-boot'
        self.assertNotIn('openarm_left_joint1', self.report()['mapped'])
        self.snapshot['upper_body']['boot_id'] = 'fixture'
        self.snapshot['upper_body']['joints']['openarm_left_joint1']['monotonic_ns'] -= 600_000_000
        self.assertNotIn('openarm_left_joint1', self.report()['mapped'])

    def test_hardware_identity_and_faults_are_not_hidden(self):
        self.snapshot['upper_body']['physical_mapping']['can0'] = 'right'
        self.assertNotIn('openarm_left_joint1', self.report()['mapped'])
        self.snapshot['upper_body']['physical_mapping']['can0'] = 'left'
        self.snapshot['upper_body']['hands']['left']['fields']['fault_raw']['values'][0] = 1
        self.assertNotIn('lh_thumb_cmc_pitch', self.report()['mapped'])

    def test_nonfinite_and_malformed_feedback_are_withheld(self):
        self.snapshot['upper_body']['joints']['openarm_left_joint1']['position_rad'] = float('nan')
        self.snapshot['ros_topics']['/all_steering_angles']['data'] = [.1, .2]
        self.snapshot['upper_body']['hands']['left']['fields']['position_raw']['values'][0] = 256
        report = self.report()
        for name in ('openarm_left_joint1', 'front_left_steer_joint', 'lh_thumb_cmc_pitch'):
            self.assertNotIn(name, report['mapped'])

    def test_duplicate_mapping_rejected(self):
        self.config['joints'].append(copy.deepcopy(self.config['joints'][0]))
        with self.assertRaises(ValueError): self.report()

    def test_future_timestamp_rejected(self):
        self.snapshot['upper_body']['monotonic_ns'] += 1
        self.assertNotIn('openarm_left_joint1', self.report()['mapped'])


if __name__ == '__main__':
    unittest.main()
