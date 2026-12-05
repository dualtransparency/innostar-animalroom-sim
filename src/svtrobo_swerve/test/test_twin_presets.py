"""Pure bounded virtual motion checks; no devices, model requests or services."""
import copy
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import twin_presets as p
from twin_motion_plan import validate_plan


def snapshot(x=0., y=0., yaw=0.):
    return dict(kind='digital_twin_snapshot', boot_id='test-boot',
        captured_monotonic_ns=123, mapping_sha256='test-mapping',
        joint_positions_rad_m={'openarm_left_joint4': .1},
        base_pose=dict(valid=True, xyz=[x, y, .05],
            quaternion_wxyz=[math.cos(yaw/2), 0., 0., math.sin(yaw/2)],
            identity={'session_id': 'test-wheel-session'}))


def yaw(frame):
    w, x, y, z = frame['base_pose']['quaternion_wxyz']
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


class SemanticPresetTests(unittest.TestCase):
    def test_all_presets_are_distinct_valid_bounded_plans(self):
        self.assertGreaterEqual(len(p.PRESETS), 10)
        self.assertEqual(len({x['id'] for x in p.PRESETS}), len(p.PRESETS))
        signatures = []
        for preset in p.PRESETS:
            with self.subTest(preset=preset['id']):
                self.assertEqual(set(preset), {'id', 'title', 'subtitle', 'category', 'plan'})
                checked = validate_plan(preset['plan'])
                signatures.append(repr(checked['steps']))
                if preset['id']=='forward_20cm':
                    self.assertEqual(checked['steps'][0]['dx_m'],.2)
                    self.assertTrue(all(s['arm_cue']=='none' and s['hand_cue']=='none' for s in checked['steps']))
                else:self.assertTrue(any(s['arm_cue'] != 'none' for s in checked['steps']))
        self.assertEqual(len(set(signatures)), len(signatures))

    def test_get_returns_an_isolated_copy(self):
        original = copy.deepcopy(p.PRESETS[0])
        result = p.get_preset(original['id'])
        result['plan']['steps'][0]['dx_m'] = 999.
        result['title'] = 'changed'
        self.assertEqual(p.get_preset(original['id']), original)
        with self.assertRaises(ValueError):
            p.get_preset('not-a-preset')

    def test_every_template_and_cycle_count_fits_virtual_route_limits(self):
        for route in p.ROUTES:
            for cycles in (1, 2, 3):
                with self.subTest(route=route['id'], cycles=cycles):
                    start = snapshot(1., -2., .37)
                    points = p.make_route_waypoints(route['id'], start, cycles=cycles)
                    preview = p.RoutePreview(start, points)
                    self.assertLessEqual(preview.status()['total_path_m'], 3.+1e-12)
                    self.assertAlmostEqual(points[-1][0], 1.)
                    self.assertAlmostEqual(points[-1][1], -2.)
                    self.assertFalse(preview.status()['hardware_execution_eligible'])

    def test_route_templates_rotate_and_translate_from_frozen_heading(self):
        start = snapshot(2., 3., math.pi/2)
        points = p.make_route_waypoints('yield_left', start)
        expected = [[1.75, 3.], [1.75, 3.25], [2., 3.25], [2., 3.]]
        for actual, target in zip(points, expected):
            for a, b in zip(actual, target):
                self.assertAlmostEqual(a, b)
        for cycles in (0, 4, True, 1.5, float('nan')):
            with self.assertRaises(ValueError):
                p.make_route_waypoints('closed_patrol', start, cycles)
        with self.assertRaises(ValueError):
            p.make_route_waypoints('unknown', start)


class RoutePreviewTests(unittest.TestCase):
    def test_half_metre_per_second_preview_respects_dt_and_endpoint(self):
        preview=p.RoutePreview(snapshot(),[[.5,0.]],speed_m_s=.5)
        self.assertAlmostEqual(preview.advance(.1)['base_pose']['xyz'][0],.05)
        for unused in range(20):preview.advance(.1)
        self.assertAlmostEqual(preview.frame()['base_pose']['xyz'][0],.5)
        self.assertEqual(preview.status()['state'],'completed')

    def test_forward_motion_uses_dt_and_has_no_overshoot(self):
        preview = p.RoutePreview(snapshot(), [[.023, 0.]], speed_m_s=.12)
        self.assertAlmostEqual(preview.advance(.1)['base_pose']['xyz'][0], .012)
        result = preview.advance(.1)
        self.assertEqual(result['base_pose']['xyz'], [.023, 0., .05])
        status = preview.status()
        self.assertEqual(status['state'], 'completed')
        self.assertAlmostEqual(status['path_m'], .023)
        self.assertAlmostEqual(status['progress'], 1.)
        preview.resume()
        self.assertEqual(preview.advance(.1), result)

    def test_turning_is_rate_bounded_and_consumes_frame_time(self):
        preview = p.RoutePreview(snapshot(), [[0., .2]])
        frame = preview.advance(.1)
        self.assertAlmostEqual(yaw(frame), .05)
        self.assertEqual(frame['base_pose']['xyz'], [0., 0., .05])
        # Turn pi/2 at .5 rad/s before any straight translation.
        for unused in range(30):
            preview.advance(.1)
        self.assertEqual(preview.frame()['base_pose']['xyz'], [0., 0., .05])
        frame = preview.advance(.1)
        self.assertAlmostEqual(yaw(frame), math.pi/2)
        self.assertAlmostEqual(frame['base_pose']['xyz'][1], .12*(3.2-math.pi))

    def test_frame_budget_crosses_waypoints_without_extra_distance(self):
        preview = p.RoutePreview(snapshot(), [[.001, 0.], [.002, 0.], [.1, 0.]])
        frame = preview.advance(.1)
        self.assertAlmostEqual(frame['base_pose']['xyz'][0], .012)
        self.assertAlmostEqual(preview.status()['path_m'], .012)
        self.assertEqual(preview.status()['waypoint_index'], 2)

    def test_pause_resume_and_stop_have_no_implicit_restart(self):
        preview = p.RoutePreview(snapshot(), [[.3, 0.]])
        preview.advance(.1)
        preview.pause()
        frozen_frame, frozen_status = preview.frame(), preview.status()
        for unused in range(20):
            self.assertEqual(preview.advance(.1), frozen_frame)
        self.assertEqual(preview.status(), frozen_status)
        preview.resume()
        self.assertGreater(preview.advance(.1)['base_pose']['xyz'][0], frozen_frame['base_pose']['xyz'][0])
        preview.stop()
        frozen_frame, frozen_status = preview.frame(), preview.status()
        preview.pause()
        preview.resume()
        preview.advance(.1)
        self.assertEqual(preview.status(), frozen_status)
        self.assertEqual(preview.frame(), frozen_frame)

    def test_time_bound_stops_even_before_reaching_goal(self):
        preview = p.RoutePreview(snapshot(), [[1., 0.]], max_duration_s=1.)
        for unused in range(15):
            preview.advance(.1)
        self.assertEqual(preview.status()['state'], 'stopped')
        self.assertEqual(preview.status()['reason'], 'preview_time_limit')
        self.assertAlmostEqual(preview.status()['elapsed_s'], 1.)
        self.assertAlmostEqual(preview.status()['path_m'], .12)
        self.assertLess(preview.status()['progress'], 1.)

    def test_explicit_time_limit_is_terminal(self):
        start = snapshot()
        preview = p.RoutePreview(start, p.make_route_waypoints('closed_patrol', start, 3), speed_m_s=.02,max_duration_s=120.)
        for unused in range(1300):
            preview.advance(.1)
        status = preview.status()
        self.assertEqual(status['state'], 'stopped')
        self.assertEqual(status['reason'], 'preview_time_limit')
        self.assertAlmostEqual(status['elapsed_s'], 120.)
        self.assertLess(status['path_m'], 3.)
        preview.resume()
        self.assertEqual(preview.status(), status)

    def test_snapshot_waypoints_and_returned_data_are_isolated(self):
        start = snapshot()
        points = [[.2, 0.]]
        preview = p.RoutePreview(start, points)
        start['base_pose']['xyz'][0] = 800.
        start['base_pose']['identity']['session_id'] = 'new-session'
        start['joint_positions_rad_m']['openarm_left_joint4'] = 999.
        points[0][0] = 800.
        initial = preview.frame()
        self.assertEqual(initial['joints'], {'openarm_left_joint4': .1})
        self.assertEqual(initial['base_pose']['xyz'][0], 0.)
        initial['joints']['new_joint'] = 1.
        initial['base_pose']['xyz'][0] = 900.
        status = preview.status()
        status['reference']['base_identity']['session_id'] = 'changed'
        status['waypoints_xy_m'][0][0] = 900.
        self.assertEqual(preview.status()['reference']['base_identity']['session_id'], 'test-wheel-session')
        self.assertEqual(preview.status()['waypoints_xy_m'], [[.2, 0.]])
        self.assertNotIn('new_joint', preview.frame()['joints'])

    def test_missing_base_and_joints_remain_visibly_unobserved(self):
        start = snapshot()
        start['base_pose'] = None
        start['joint_positions_rad_m'] = {}
        preview = p.RoutePreview(start, [[.2, 0.]])
        self.assertEqual(preview.frame()['joints'], {})
        self.assertFalse(preview.status()['reference_base_observed'])
        self.assertEqual(preview.status()['reference_base_scope'], 'unobserved_CAD_preview_origin')
        for method in (preview.frame, preview.status):
            self.assertFalse(method()['hardware_execution_eligible'])
            self.assertFalse(method()['collision_checked'])
        self.assertFalse(preview.status()['obstacle_avoidance_available'])

    def test_duplicate_waypoints_complete_without_hanging(self):
        preview = p.RoutePreview(snapshot(), [[0., 0.], [0., 0.]])
        self.assertEqual(preview.status()['state'], 'completed')
        self.assertEqual(preview.status()['progress'], 1.)
        self.assertEqual(preview.status()['waypoint_count'], 0)
        preview = p.RoutePreview(snapshot(), [[0., 0.], [.01, 0.], [.01, 0.]])
        preview.advance(.1)
        self.assertEqual(preview.status()['state'], 'completed')

    def test_route_resources_and_nonfinite_geometry_remain_bounded(self):
        for points in ([], [[0., 0.]]*257, [[1e308, 0.]],
                       [None], [[0.]], [[0., 0., 0.]], 'route'):
            with self.subTest(points=points):
                with self.assertRaises(ValueError):
                    p.RoutePreview(snapshot(), points)

    def test_custom_route_can_exceed_old_three_metre_path_and_one_metre_radius(self):
        preview=p.RoutePreview(snapshot(),[[2.,0.],[2.,2.],[0.,2.],[0.,0.]])
        self.assertAlmostEqual(preview.status()['total_path_m'],8.)
        self.assertEqual(preview.status()['max_duration_s'],3600.)

    def test_finite_typed_values_required_for_all_numerical_inputs(self):
        bad = (True, None, '.1', float('nan'), float('inf'), -float('inf'), 10**400)
        for value in bad:
            with self.subTest(value=repr(value)):
                with self.assertRaises(ValueError):
                    p.RoutePreview(snapshot(), [[value, 0.]])
                with self.assertRaises(ValueError):
                    p.RoutePreview(snapshot(), [[.1, 0.]], speed_m_s=value)
                with self.assertRaises(ValueError):
                    p.RoutePreview(snapshot(), [[.1, 0.]], max_duration_s=value)
                preview = p.RoutePreview(snapshot(), [[.1, 0.]])
                before = preview.status()
                with self.assertRaises(ValueError):
                    preview.advance(value)
                self.assertEqual(before, preview.status())

    def test_speed_dt_and_time_limits_are_enforced(self):
        for speed in (0., .0199, .5001, 1.):
            with self.assertRaises(ValueError):
                p.RoutePreview(snapshot(), [[.1, 0.]], speed_m_s=speed)
        for limit in (0., .99, 3600.01):
            with self.assertRaises(ValueError):
                p.RoutePreview(snapshot(), [[.1, 0.]], max_duration_s=limit)
        preview = p.RoutePreview(snapshot(), [[.1, 0.]])
        before = preview.status()
        self.assertEqual(preview.advance(0.), preview.frame())
        for dt in (-.001, .10001, 3.):
            with self.assertRaises(ValueError):
                preview.advance(dt)
        self.assertEqual(before, preview.status())

    def test_bad_reference_identity_pose_and_joints_are_rejected(self):
        cases = [None, {}, dict(boot_id=True)]
        for changes in ({'base_pose': []}, {'base_pose': 'pose'},
                        {'base_pose': {'valid': True, 'xyz': [0., 0., 0.], 'quaternion_wxyz': [0., 0., 0., 0.]}},
                        {'base_pose': {'valid': True, 'xyz': [float('nan'), 0., 0.], 'quaternion_wxyz': [1., 0., 0., 0.]}},
                        {'joint_positions_rad_m': {'joint': float('inf')}},
                        {'joint_positions_rad_m': {'joint': 10001.}},
                        {'joint_positions_rad_m': {1: .1}}):
            item = snapshot()
            item.update(changes)
            cases.append(item)
        for start in cases:
            with self.subTest(start=start):
                with self.assertRaises(ValueError):
                    p.RoutePreview(start, [[.1, 0.]])

    def test_closed_route_stays_bounded_at_every_frame(self):
        start = snapshot(.7, -.4, .8)
        preview = p.RoutePreview(start, p.make_route_waypoints('closed_patrol', start, 3), speed_m_s=.25)
        old = preview.frame()
        for unused in range(1200):
            frame = preview.advance(.1)
            old_xyz, xyz = old['base_pose']['xyz'], frame['base_pose']['xyz']
            self.assertLessEqual(math.dist(old_xyz, xyz), .025+1e-12)
            self.assertLessEqual(abs(math.remainder(yaw(frame)-yaw(old), 2*math.pi)), .05+1e-12)
            self.assertLessEqual(math.hypot(xyz[0]-.7, xyz[1]+.4), 1.+1e-12)
            self.assertAlmostEqual(math.hypot(*frame['base_pose']['quaternion_wxyz']), 1.)
            old = frame
            if preview.status()['state'] != 'running':
                break
        self.assertEqual(preview.status()['state'], 'completed')
        self.assertAlmostEqual(preview.status()['path_m'], 3.)
        self.assertAlmostEqual(frame['base_pose']['xyz'][0], .7)
        self.assertAlmostEqual(frame['base_pose']['xyz'][1], -.4)


if __name__ == '__main__':
    unittest.main()
