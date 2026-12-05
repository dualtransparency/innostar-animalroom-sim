"""Pause/release state tests use synthetic records only, with no robot IO."""
import copy
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from route_obstacle_pause import PauseConfig, RouteObstaclePause


def ranges(now, **values):
    items = dict(front=1., right=1., rear=1., left=1.)
    items.update(values)
    return dict(schema_version=1, kind='distance', boot_id='boot', online=True,
        monotonic_ns=int(now*1e9), direction_mapping_verified=False,
        sensors={name:dict(valid=value is not None, distance_m=value, status_code=0 if value is not None else 2,
                          monotonic_ns=int((now-.01)*1e9)) for name,value in items.items()})


def odom(now, *, x=0., y=0., path=0., **extra):
    data = dict(boot_id='boot', session_id='session', calibration_id='cal', valid=True, online=True,
        sample_time_s=now-.02, monotonic_s=now-.01, x_m=x, y_m=y, yaw_rad=0., path_m=path,
        vx_m_s=0., vy_m_s=0., wz_rad_s=0., gap_count=0)
    data.update(extra)
    return data


class ObstaclePauseTests(unittest.TestCase):
    def pause(self, monitor=None, *, start=10., x=0., goal=(1., 0.)):
        monitor = monitor or RouteObstaclePause('boot')
        for i in range(5):
            now = start+i*.1
            result = monitor.step(ranges(now, front=.15), odom(now, x=x), goal, now)
        self.assertIn(result['action'], ('pause', 'hold'))
        return monitor, result

    def clear(self, monitor, *, start=10.5, stationary=True, goal=(1., 0.), **values):
        for i in range(3):
            now = start+i*.1
            result = monitor.step(ranges(now, **values), odom(now), goal, now,
                                  stationary_confirmed=stationary)
        return result

    def test_fifth_distinct_near_sample_pauses_without_ending_task(self):
        monitor = RouteObstaclePause('boot')
        for i in range(5):
            now = 10.+i*.1
            result = monitor.step(ranges(now, front=.19), odom(now), [1., 0.], now)
            self.assertEqual(result['action'], 'continue' if i < 4 else 'pause')
        self.assertTrue(monitor.active)
        self.assertTrue(result['preserve_task'])
        self.assertEqual(result['state'], 'paused')
        self.assertEqual(result['latched_directions'], ['front'])
        self.assertEqual(result['original_goal_xy'], [1., 0.])
        self.assertEqual(result['blocked_point'], [0., 0.])

    def test_missing_untriggered_ranges_are_skipped_without_claiming_clear_space(self):
        monitor = RouteObstaclePause('boot')
        for now in (10., 12., 90.):
            result = monitor.step({}, odom(now), [1., 0.], now)
            self.assertEqual(result['action'], 'continue')
            self.assertTrue(result['degraded'])
            self.assertFalse(result['space_verified_clear'])
            self.assertEqual(result['readings_m'], {})

    def test_duplicate_sensor_frames_cannot_trigger_or_release(self):
        monitor = RouteObstaclePause('boot')
        same = ranges(10., front=.1)
        for i in range(20):
            now = 10.+i*.01
            result = monitor.step(same, odom(now), [1., 0.], now)
            self.assertEqual(result['counts']['front'], 1)
            self.assertEqual(result['action'], 'continue')
        monitor, _ = self.pause()
        same = ranges(10.5, front=.8)
        for i in range(20):
            now = 10.5+i*.01
            result = monitor.step(same, odom(now), [1., 0.], now, stationary_confirmed=True)
            self.assertEqual(result['action'], 'pause')
            self.assertEqual(result['release_counts']['front'], 1)

    def test_three_clear_frames_and_independent_stop_release_once_to_same_goal(self):
        monitor, _ = self.pause()
        result = self.clear(monitor, stationary=False, front=.35)
        self.assertEqual(result['action'], 'pause')
        self.assertEqual(result['reason'], 'waiting_for_independent_stop_confirmation')
        result = monitor.step(ranges(10.8, front=.35), odom(10.8), [1., 0.], 10.8, stationary_confirmed=True)
        self.assertEqual(result['action'], 'resume')
        self.assertFalse(monitor.active)
        self.assertEqual(result['resumed_goal_xy'], [1., 0.])
        self.assertEqual(result['resumed_directions'], ['front'])
        self.assertEqual(result['resume_count'], 1)
        self.assertTrue(result['same_goal_resume'])
        self.assertEqual(monitor.step(ranges(10.9), odom(10.9), [1., 0.], 10.9)['action'], 'continue')

    def test_odometry_motion_denies_release_even_with_stop_boolean(self):
        for speed in ({'vx_m_s': .01}, {'vy_m_s': .01}, {'wz_rad_s': .03}, {'vx_m_s': None}):
            monitor, _ = self.pause()
            self.clear(monitor, stationary=False)
            result = monitor.step(ranges(10.8), odom(10.8, **speed), [1., 0.], 10.8, stationary_confirmed=True)
            self.assertEqual(result['action'], 'pause')
            self.assertEqual(result['reason'], 'waiting_for_independent_stop_confirmation')

    def test_clearance_is_hysteretic_and_missing_triggered_direction_never_releases(self):
        monitor, _ = self.pause()
        result = self.clear(monitor, front=.34)
        self.assertEqual(result['action'], 'pause')
        self.assertEqual(result['release_counts']['front'], 0)
        monitor.step(ranges(10.8, front=.8), odom(10.8), [1., 0.], 10.8, stationary_confirmed=True)
        result = monitor.step(ranges(10.9, front=None), odom(10.9), [1., 0.], 10.9, stationary_confirmed=True)
        self.assertEqual(result['release_counts']['front'], 0)
        self.assertEqual(result['action'], 'pause')
        for i in range(2):
            now = 11.+i*.1
            self.assertEqual(monitor.step(ranges(now, front=.8), odom(now), [1., 0.], now,
                             stationary_confirmed=True)['action'], 'pause')
        self.assertEqual(monitor.step(ranges(11.2, front=.8), odom(11.2), [1., 0.], 11.2,
                         stationary_confirmed=True)['action'], 'resume')

    def test_other_direction_obstacle_adds_latch_and_requires_its_own_clearance(self):
        monitor, _ = self.pause()
        for i in range(5):
            now = 10.5+i*.1
            result = monitor.step(ranges(now, front=.8, left=.1), odom(now), [1., 0.], now,
                                  stationary_confirmed=True)
            self.assertEqual(result['action'], 'pause')
        self.assertEqual(set(result['latched_directions']), {'front', 'left'})
        for i in range(3):
            now = 11.+i*.1
            result = monitor.step(ranges(now, front=.8, left=None), odom(now), [1., 0.], now, stationary_confirmed=True)
            self.assertEqual(result['action'], 'pause')
        self.assertEqual(self.clear(monitor, start=11.3)['action'], 'resume')

    def test_repeated_region_third_pause_holds_task_even_if_obstacle_clears(self):
        monitor = RouteObstaclePause('boot')
        for n in range(3):
            monitor, result = self.pause(monitor, start=10.+n)
            self.assertEqual(result['region_attempts'], n+1)
            if n < 2:
                self.assertEqual(self.clear(monitor, start=10.5+n)['action'], 'resume')
        self.assertEqual(result['action'], 'hold')
        self.assertEqual(result['reason'], 'repeated_obstacle_region')
        self.assertEqual(self.clear(monitor, start=12.5)['action'], 'hold')
        self.assertTrue(monitor.active)

    def test_wait_timeout_holds_instead_of_ending_or_restarting_task(self):
        monitor, _ = self.pause()
        result = monitor.step(ranges(70.4), odom(70.4), [1., 0.], 70.4, stationary_confirmed=True)
        self.assertEqual(result['action'], 'hold')
        self.assertEqual(result['reason'], 'obstacle_pause_timeout')
        self.assertTrue(result['preserve_task'])
        self.assertTrue(result['active'])

    def test_cumulative_wait_budget_cannot_be_reset_by_brief_resumes(self):
        cfg = PauseConfig(max_pause_s=2., max_total_pause_s=2.5, max_region_pauses=10)
        monitor, _ = self.pause(RouteObstaclePause('boot', config=cfg))
        self.assertEqual(self.clear(monitor, start=11.8)['action'], 'resume')
        monitor, _ = self.pause(monitor, start=12.1)
        result = monitor.step(ranges(13.5, front=.15), odom(13.5), [1., 0.], 13.5)
        self.assertEqual(result['action'], 'hold')
        self.assertEqual(result['reason'], 'total_obstacle_wait_limit')

    def test_goal_identity_clock_and_odometry_errors_abort_not_hide_as_waiting(self):
        for changes in ({'session_id':'changed'}, {'gap_count':1}, {'valid':False}, {'sample_time_s':9.}, {'x_m':math.nan}):
            monitor, _ = self.pause()
            result = monitor.step(ranges(10.5), odom(10.5, **changes), [1., 0.], 10.5)
            self.assertEqual(result['action'], 'abort')
            self.assertFalse(result['preserve_task'])
        monitor, _ = self.pause()
        self.assertEqual(monitor.step(ranges(10.5), odom(10.5), [2., 0.], 10.5)['action'], 'abort')
        monitor, _ = self.pause()
        self.assertEqual(monitor.step(ranges(9.), odom(9.), [1., 0.], 9.)['action'], 'abort')

    def test_predictive_braking_is_immediate_and_latches_adaptive_release(self):
        monitor = RouteObstaclePause('boot')
        result = monitor.step(ranges(10., front=.45), odom(10., vx_m_s=.2), [1., 0.], 10.,
                              brake_required_directions=['front'], safe_release_m={'front': .65})
        self.assertEqual(result['action'], 'pause')
        self.assertEqual(result['counts']['front'], 0)
        self.assertEqual(result['release_thresholds_m']['front'], .65)
        for i in range(3):
            now = 10.1+i*.1
            result = monitor.step(ranges(now, front=.5), odom(now), [1., 0.], now, stationary_confirmed=True,
                                  safe_release_m=.4)
            self.assertEqual(result['action'], 'pause')
            self.assertEqual(result['release_thresholds_m']['front'], .65)
        self.assertEqual(self.clear(monitor, start=10.4, front=.7)['action'], 'resume')

    def test_predictive_braking_without_usable_release_distance_requires_hold(self):
        for supplied, reason in ((None, 'braking_release_distance_missing'),
                                 ({'left': .5}, 'braking_release_distance_missing'),
                                 (4.1, 'release_distance_exceeds_sensor_range')):
            monitor = RouteObstaclePause('boot')
            result = monitor.step(ranges(10.), odom(10.), [1., 0.], 10.,
                                  brake_required_directions=['front'], safe_release_m=supplied)
            self.assertEqual(result['action'], 'hold')
            self.assertEqual(result['reason'], reason)

    def test_active_braking_demand_blocks_release_until_executor_clears_it(self):
        monitor = RouteObstaclePause('boot')
        monitor.step(ranges(10., front=.4), odom(10.), [1., 0.], 10.,
                     brake_required_directions=['front'], safe_release_m=.5)
        for i in range(3):
            now = 10.1+i*.1
            result = monitor.step(ranges(now), odom(now), [1., 0.], now, stationary_confirmed=True,
                                  brake_required_directions=['front'], safe_release_m=.5)
        self.assertEqual(result['reason'], 'predictive_braking_still_required')
        self.assertEqual(monitor.step(ranges(10.4), odom(10.4), [1., 0.], 10.4,
                         stationary_confirmed=True)['action'], 'resume')

    def test_normal_near_pause_does_not_use_unrelated_dynamic_release_input(self):
        monitor = RouteObstaclePause('boot')
        for i in range(5):
            now = 10.+i*.1
            result = monitor.step(ranges(now, front=.1), odom(now), [1., 0.], now, safe_release_m=2.)
        self.assertEqual(result['release_thresholds_m']['front'], .35)

    def test_source_records_and_returned_structures_do_not_mutate_state(self):
        monitor = RouteObstaclePause('boot')
        packet, pose = ranges(10.), odom(10.)
        before = copy.deepcopy((packet, pose))
        result = monitor.step(packet, pose, [1., 0.], 10.)
        self.assertEqual((packet, pose), before)
        self.assertEqual(result['readings_m'], dict(front=1., right=1., rear=1., left=1.))
        result['readings_m']['front'] = 999.
        self.assertEqual(monitor._observer.readings['front'], 1.)
        json.dumps(result, allow_nan=False)


if __name__ == '__main__':
    unittest.main()
