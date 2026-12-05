"""Behavioral checks for routing, sensing, encoder localization and safety."""
import math
import unittest

import numpy as np

from sim.agents import (InspectionAgent, LocalizationAgent, MapAgent, NavigationAgent,
                        PathAgent, Pose, SafetyAgent, TaskAgent)


def scene(boxes=None):
    return {'bounds': [-3, -3, 3, 3], 'boxes': boxes or [],
            'robot_spawn': [-2, 0, 0], 'inspection_targets': []}


class NavigationTests(unittest.TestCase):
    def test_path_detours_around_inflated_wall(self):
        world = MapAgent(scene([{'center': [0, 0, 1], 'size': [.2, 3, 2]}]), .1, .3, .05)
        route = PathAgent(world).plan([-2, 0], [2, 0])
        self.assertGreater(len(route), 2)
        self.assertTrue(all(world.line_free(a, b) for a, b in zip(route, route[1:])))
        self.assertGreater(max(abs(p[1]) for p in route), 1.8)

    def test_disconnected_rooms_raise(self):
        world = MapAgent(scene([{'center': [0, 0, 1], 'size': [.2, 6, 2]}]), .1, .3)
        with self.assertRaisesRegex(ValueError, 'No collision-free route'):
            PathAgent(world).plan([-2, 0], [2, 0])

    def test_floor_is_not_obstacle_and_lidar_hits_wall(self):
        world = MapAgent(scene([
            {'center': [0, 0, -.05], 'size': [6, 6, .1]},
            {'center': [2, 0, 1], 'size': [.2, 4, 2]}]))
        self.assertTrue(world.free(world.cell([0, 0])))
        ranges = world.lidar(Pose(0, 0, 0), np.array([0., math.pi]))
        self.assertAlmostEqual(ranges[0], 1.9)
        self.assertEqual(ranges[1], 8.)

    def test_encoder_straight_and_rotation(self):
        agent = LocalizationAgent([0, 0, 0], .1, .5)
        agent.update_odometry([0, 0])
        agent.update_odometry([10, 10])
        self.assertAlmostEqual(agent.pose.x, 1.)
        agent.update_odometry([9, 11])
        self.assertAlmostEqual(agent.pose.yaw, .4)
        self.assertAlmostEqual(agent.pose.x, 1.)

    def test_lidar_localization_reduces_pose_error(self):
        world = MapAgent(scene([
            {'center': [0, -2.8, 1], 'size': [5.6, .2, 2]},
            {'center': [0, 2.8, 1], 'size': [5.6, .2, 2]},
            {'center': [-2.8, 0, 1], 'size': [.2, 5.6, 2]},
            {'center': [2.8, 0, 1], 'size': [.2, 5.6, 2]}]))
        actual = Pose(.4, .1, .2)
        angles = np.linspace(-math.pi, math.pi, 90, endpoint=False)
        ranges = world.lidar(actual, angles)
        agent = LocalizationAgent([.6, 0., .27])
        for _ in range(15):
            agent.correct_scan(world, angles, ranges)
        self.assertLess(np.linalg.norm(agent.pose.xy-actual.xy), .06)
        self.assertLess(abs(agent.pose.yaw-actual.yaw), .03)

    def test_heading_alignment_and_stop(self):
        nav = NavigationAgent([np.array([0, 0]), np.array([1, 0])], 0)
        v, w, done = nav.command(Pose(0, 0, math.pi/2))
        self.assertEqual(v, 0)
        self.assertLess(w, 0)
        self.assertFalse(done)
        self.assertTrue(nav.command(Pose(1, 0, 0))[2])
        safety = SafetyAgent()
        self.assertEqual(safety.filter(.2, .1, np.array([0.]), np.array([.3])), (0, 0))

    def test_compartments_are_distinct_tasks(self):
        s = scene()
        s['inspection_targets'] = [
            {'id': 'cage_01_upper', 'cage_id': 'cage_01', 'room_id': 'room_01',
             'compartment_id': 'upper', 'approach': [1, 0, 0]},
            {'id': 'cage_01_lower', 'cage_id': 'cage_01', 'room_id': 'room_01',
             'compartment_id': 'lower', 'approach': [1, 0, 0]}]
        task = TaskAgent(s, [-2, 0])
        inspector = InspectionAgent()
        for target in task.targets:
            inspector.record(target, 1., Pose(1, 0, 0), 0., 0.)
        self.assertEqual(len(inspector.records), 2)
        self.assertFalse(inspector.records[0]['animal_health_assessed'])


if __name__ == '__main__':
    unittest.main()
