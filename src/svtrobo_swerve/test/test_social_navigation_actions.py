"""Offline timing/envelope properties, independent of robot I/O."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from social_navigation_actions import ACTIONS, plan_summary, sample_action


class ActionTests(unittest.TestCase):
    def test_all_directions_have_distinct_destinations(self):
        self.assertEqual(set(ACTIONS), {'up', 'down', 'left', 'right'})
        self.assertEqual(len({tuple(a['base_target_m']) for a in ACTIONS.values()}), 4)

    def test_start_and_finish_return_limbs_but_keep_one_way_base(self):
        for direction, action in ACTIONS.items():
            for t in (-2., 0.):
                sample = sample_action(direction, t)
                self.assertEqual(sample['base_xyz_m'], [0., 0., 0.])
                self.assertFalse(sample['done'])
            for t in (action['duration_s'], action['duration_s'] + 500.):
                sample = sample_action(direction, t)
                self.assertEqual(sample['base_xyz_m'], action['base_target_m'])
                self.assertEqual(sample['base_velocity_m_s'], [0., 0., 0.])
                self.assertTrue(sample['done'])
                self.assertTrue(all(v == 0. for v in sample['arm_delta_rad'].values()))
                self.assertTrue(all(v == 0. for values in sample['hand_delta_raw'].values() for v in values))

    def test_continuous_envelope_and_derivative(self):
        for direction, action in ACTIONS.items():
            last_distance = 0.
            summary = plan_summary(direction)
            for i in range(math.ceil(action['duration_s'] * 100) + 1):
                t = i * .01
                sample = sample_action(direction, t)
                distance = math.dist(sample['base_xyz_m'], [0., 0., 0.])
                self.assertLessEqual(distance, .55 + 1e-12)
                self.assertGreaterEqual(distance + 1e-12, last_distance)
                last_distance = distance
                self.assertLessEqual(math.dist(sample['base_velocity_m_s'], [0., 0., 0.]), .2)
                before, after = sample_action(direction, t-1e-5), sample_action(direction, t+1e-5)
                for axis in range(3):
                    derivative = (after['base_xyz_m'][axis]-before['base_xyz_m'][axis]) / 2e-5
                    self.assertAlmostEqual(derivative, sample['base_velocity_m_s'][axis], places=7)
                for key, delta in sample['arm_delta_rad'].items():
                    self.assertTrue(0. <= delta <= math.radians(50.) + 1e-12)
                    speed = abs(after['arm_delta_rad'][key]-before['arm_delta_rad'][key]) / 2e-5
                    self.assertLessEqual(speed, summary['arm_planned_peak_rad_s'][key] + 1e-8)
                for values in sample['hand_delta_raw'].values():
                    self.assertEqual(values[:2], [0., 0.])
                    self.assertTrue(all(-32. <= v <= 0. for v in values[2:]))

    def test_cue_precedes_base_and_unilateral_patterns_remain_unilateral(self):
        for direction, action in ACTIONS.items():
            t = action['base_interval_s'][0] - .05
            sample = sample_action(direction, t)
            self.assertEqual(sample['base_xyz_m'], [0., 0., 0.])
            self.assertGreater(max(sample['arm_delta_rad'].values()), math.radians(39.))
        for direction, held_arm, held_hand in [('left', 'can1:4', 'can1'), ('right', 'can0:4', 'can0')]:
            for i in range(110):
                sample = sample_action(direction, i / 10.)
                self.assertEqual(sample['arm_delta_rad'][held_arm], 0.)
                self.assertEqual(sample['hand_delta_raw'][held_hand], [0.] * 6)

    def test_invalid_inputs_rejected(self):
        for t in (float('nan'), float('inf'), -float('inf'), True, None, '2'):
            with self.assertRaises(ValueError):
                sample_action('up', t)
        for direction in ('forward', None, [], 1):
            with self.assertRaises(ValueError):
                sample_action(direction, 0.)

    def test_samples_do_not_alias_config_or_each_other(self):
        first = sample_action('up', 4.)
        first['hand_delta_raw']['can0'][0] = 1000
        first['base_xyz_m'][0] = 1000
        second = sample_action('up', 4.)
        self.assertEqual(second['hand_delta_raw']['can0'][0], 0.)
        self.assertLess(second['base_xyz_m'][0], 1.)
        self.assertLess(ACTIONS['up']['base_target_m'][0], 1.)


if __name__ == '__main__':
    unittest.main()
