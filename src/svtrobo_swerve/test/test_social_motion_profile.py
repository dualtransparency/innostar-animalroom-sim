"""Pure offline profile checks; no imports that connect to robot interfaces."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import social_motion_profile as profile


class SocialMotionProfileTests(unittest.TestCase):
    def test_unknown_direction_and_nonfinite_time_rejected(self):
        for direction in ('', 'back', None, [], 0):
            with self.assertRaises(ValueError):
                profile.sample(direction, 0.)
        for t in (math.nan, math.inf, -math.inf, True, '1', None):
            with self.assertRaises(ValueError):
                profile.sample('up', t)

    def test_fixed_active_axes_durations_and_no_implicit_prepare(self):
        for direction, duration, axes in (
                ('up', 8., ('can0:4', 'can1:4')), ('down', 7., ('can0:4', 'can1:4')),
                ('left', 7., ('can0:4',)), ('right', 8., ('can1:4',))):
            self.assertEqual(profile.duration(direction), duration)
            self.assertEqual(profile.active_joints(direction), axes)
            self.assertEqual(profile.PREPARE_S, 1.6)
            self.assertGreater(max(profile.sample(direction, .5)['arm_delta_rad'].values()), 0.)

    def test_entire_trajectory_velocity_envelopes_and_frozen_thumbs(self):
        for direction, p in profile.PROFILES.items():
            previous = profile.sample(direction, 0.)
            max_base, max_arm, max_hand = 0., 0., 0.
            for i in range(1, math.ceil(profile.duration(direction)/.01)+1):
                current = profile.sample(direction, i*.01)
                self.assertEqual(current['base_velocity'][2], 0.)
                max_base = max(max_base, math.hypot(*current['base_velocity'][:2]))
                for key in profile.ELBOWS:
                    q = current['arm_delta_rad'][key]
                    self.assertGreaterEqual(q, -1e-12)
                    self.assertLessEqual(q, math.radians(25)+1e-12)
                    if key not in profile.active_joints(direction):
                        self.assertEqual(q, 0.)
                    max_arm = max(max_arm, abs(current['arm_velocity_rad_s'][key]))
                for bus in profile.HANDS:
                    hand = current['hand_delta_raw'][bus]
                    self.assertEqual(hand[:2], [0., 0.])
                    self.assertTrue(all(-32.-1e-12 <= v <= 1e-12 for v in hand[2:]))
                    self.assertEqual(len(set(hand[2:])), 1)
                    max_hand = max(max_hand, abs(hand[2]-previous['hand_delta_raw'][bus][2])/.01)
                previous = current
            self.assertLessEqual(max_base, .12)
            self.assertLessEqual(max_arm, math.radians(25)*1.875/2+1e-12)
            self.assertLessEqual(max_hand, 32.+1e-9)

    def test_quantized_hand_trajectory_within_two_codes_per_50ms(self):
        for direction in profile.PROFILES:
            previous = {bus: 0 for bus in profile.HANDS}
            for i in range(math.ceil(profile.duration(direction)/.05)+1):
                row = profile.sample(direction, i*.05)
                for bus in profile.HANDS:
                    value = round(row['hand_delta_raw'][bus][2])
                    self.assertLessEqual(abs(value-previous[bus]), 2)
                    previous[bus] = value
            self.assertEqual(set(previous.values()), {0})

    def test_right_two_cues_overlap_translation_and_other_arm_stays_fixed(self):
        p = profile.PROFILES['right']
        self.assertEqual(p['arm_pulses']['can1:4'], ((0., 2., 5., 7., 25.),))
        self.assertAlmostEqual(profile.sample('right', 2.)['arm_delta_rad']['can1:4'], math.radians(25))
        self.assertAlmostEqual(profile.sample('right', 6.)['arm_delta_rad']['can1:4'], math.radians(12.5))
        self.assertEqual(profile.sample('right', 7.)['arm_delta_rad']['can1:4'], 0.)
        for t in (0., .5, 1.5):
            self.assertEqual(profile.sample('right', t)['base_velocity'], [0., 0., 0.])
        self.assertEqual(len(p['hand_starts']['can1']), 2)
        self.assertLess(profile.sample('right', 4.)['base_velocity'][1], 0.)
        self.assertEqual(profile.sample('right', 4.)['arm_delta_rad']['can0:4'], 0.)

    def test_finger_full_extents_cycle_endpoints_and_return(self):
        for direction, p in profile.PROFILES.items():
            for bus, starts in p['hand_starts'].items():
                for start in starts:
                    self.assertEqual(profile.sample(direction, start)['hand_delta_raw'][bus], [0.]*6)
                    middle = profile.sample(direction, start+profile.HAND_RAMP+.1)['hand_delta_raw'][bus]
                    self.assertEqual(middle, [0., 0., -32., -32., -32., -32.])
                    self.assertEqual(profile.sample(direction, start+profile.HAND_CYCLE_S)['hand_delta_raw'][bus], [0.]*6)
        self.assertEqual(len(profile.PROFILES['up']['hand_starts']['can0']), 2)

    def test_one_way_base_never_exceeds_plan_and_arms_fingers_return(self):
        for direction, p in profile.PROFILES.items():
            start = profile.sample(direction, -10.)
            self.assertEqual(start['base_displacement_m'], [0.]*3)
            self.assertEqual(start['base_velocity'], [0.]*3)
            self.assertEqual(set(start['arm_delta_rad'].values()), {0.})
            target = list(p['base_target_m'])
            previous_distance = 0.
            for i in range(math.ceil(profile.duration(direction)/.05)+1):
                row = profile.sample(direction, i*.05)
                distance = math.dist(row['base_displacement_m'], [0.]*3)
                self.assertGreaterEqual(distance+1e-12, previous_distance)
                self.assertLessEqual(distance, math.dist(target, [0.]*3)+1e-12)
                previous_distance = distance
            self.assertLessEqual(previous_distance, .30)
            for t in (profile.duration(direction), 1000.):
                final = profile.sample(direction, t)
                self.assertTrue(final['done'])
                self.assertEqual(final['base_displacement_m'], target)
                self.assertEqual(final['base_velocity'], [0.]*3)
                self.assertEqual(set(final['arm_delta_rad'].values()), {0.})
                self.assertTrue(all(v == [0.]*6 for v in final['hand_delta_raw'].values()))

    def test_semantic_sequence_order_and_sample_mutation_isolation(self):
        self.assertEqual(len(profile.PROFILES['left']['hand_starts']['can0']), 1)
        self.assertEqual(len(profile.PROFILES['right']['hand_starts']['can1']), 2)
        row = profile.sample('left', 6.)
        row['hand_delta_raw']['can0'][2] = 999
        row['arm_delta_rad']['can1:4'] = 999
        self.assertEqual(profile.sample('left', 6.)['arm_delta_rad']['can1:4'], 0.)
        self.assertNotEqual(profile.sample('left', 6.)['hand_delta_raw']['can0'][2], 999)

    def test_every_action_has_simultaneous_base_arm_and_finger_motion(self):
        for direction in profile.PROFILES:
            overlap_s = 0.
            previous = profile.sample(direction, 0.)
            for i in range(1, math.ceil(profile.duration(direction)/.01)+1):
                row = profile.sample(direction, i*.01)
                moving_base = math.hypot(*row['base_velocity'][:2]) > .001
                moving_arm = max(abs(v) for v in row['arm_velocity_rad_s'].values()) > .01
                moving_hand = any(abs(row['hand_delta_raw'][b][2]-previous['hand_delta_raw'][b][2]) > .01
                                  for b in profile.HANDS)
                if moving_base and moving_arm and moving_hand:
                    overlap_s += .01
                previous = row
            self.assertGreaterEqual(overlap_s, .25, direction)


if __name__ == '__main__':
    unittest.main()
