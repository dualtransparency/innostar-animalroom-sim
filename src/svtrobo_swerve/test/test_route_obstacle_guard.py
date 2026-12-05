"""Pure recovery policy tests. No real clocks, IPC, sensors, services or motors."""
import copy
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from route_obstacle_guard import GuardConfig, RouteObstacleGuard


def distance(now, values=None, *, verified=True):
    readings = dict(front=1., right=1., rear=1., left=1.)
    readings.update(values or {})
    return dict(schema_version=1, kind='distance', boot_id='boot', online=True,
                monotonic_ns=int(now*1e9), direction_mapping_verified=verified,
                sensors={name: dict(valid=True, status_code=0, distance_m=value,
                                    monotonic_ns=int((now-.01)*1e9)) for name, value in readings.items()})


def odometry(now, *, x=0., y=0., yaw=0., path=0.):
    return dict(boot_id='boot', session_id='session', calibration_id='cal', valid=True, online=True,
                sample_time_s=now-.02, monotonic_s=now-.01, x_m=x, y_m=y, yaw_rad=yaw,
                path_m=path, vx_m_s=0., vy_m_s=0., wz_rad_s=0., gap_count=0)


class ObstacleGuardTests(unittest.TestCase):
    def blocked(self, *, detours=False, verified=True, yaw=0.):
        guard = RouteObstacleGuard('boot', allow_detours=detours)
        for i in range(5):
            t = 10.+i*.1
            result = guard.step(distance(t, {'front': .15}, verified=verified),
                                odometry(t, yaw=yaw), [1., 0.], t, stationary=True)
        self.assertEqual(result['action'], 'stop')
        self.assertEqual(result['reason'], 'five_near_samples')
        return guard

    def test_only_fifth_distinct_near_sample_stops(self):
        guard = RouteObstacleGuard('boot')
        for i in range(5):
            now = 10.+i*.1
            result = guard.step(distance(now, {'front': .19}), odometry(now), [1., 0.], now)
            self.assertEqual(result['counts']['front'], i+1)
            self.assertEqual(result['action'], 'continue' if i < 4 else 'stop')

    def test_repeated_gui_reads_cannot_be_five_sensor_samples(self):
        guard = RouteObstacleGuard('boot')
        record = distance(10., {'front': .10})
        for i in range(30):
            now = 10.+i*.005
            result = guard.step(record, odometry(now), [1., 0.], now)
            self.assertEqual(result['action'], 'continue')
            self.assertEqual(result['counts']['front'], 1)

    def test_threshold_is_strict_and_far_sample_breaks_consecutive_run(self):
        guard = RouteObstacleGuard('boot')
        for i, value in enumerate([.19, .19, .20, .19, .19, .19, .19, .19]):
            now = 10.+i*.1
            result = guard.step(distance(now, {'front': value}), odometry(now), [1., 0.], now)
        self.assertEqual(result['counts']['front'], 5)
        self.assertEqual(result['action'], 'stop')

    def test_counters_are_per_sensor_not_pooled(self):
        guard = RouteObstacleGuard('boot')
        names = ('front', 'right', 'rear', 'left')
        for i in range(8):
            now = 10.+i*.1
            result = guard.step(distance(now, {names[i % 4]: .1}), odometry(now), [1., 0.], now)
            self.assertEqual(result['action'], 'continue')
            self.assertEqual(max(result['counts'].values()), 1)

    def test_missing_stale_invalid_or_changed_sample_waits_then_latches_after_one_second(self):
        for mutate in (
            lambda d: d['sensors'].pop('front'),
            lambda d: d['sensors']['front'].update(valid=False, status_code=2, distance_m=None),
            lambda d: d['sensors']['front'].update(monotonic_ns=int(9.*1e9)),
            lambda d: d['sensors']['front'].update(monotonic_ns=int(11.*1e9)),
            lambda d: d.update(online=False),
            lambda d: d.update(boot_id='old'),
        ):
            guard = RouteObstacleGuard('boot')
            record = distance(10.)
            mutate(record)
            result = guard.step(record, odometry(10.), [1., 0.], 10.)
            self.assertEqual(result['action'], 'wait')
            self.assertTrue(result['invalid_channels'])
            self.assertEqual(guard.step(record, odometry(10.99), [1., 0.], 10.99)['action'], 'wait')
            self.assertEqual(guard.step(record, odometry(11.), [1., 0.], 11.)['action'], 'abort')
            self.assertEqual(guard.step(distance(11.1), odometry(11.1), [1., 0.], 11.1)['action'], 'abort')
        guard = RouteObstacleGuard('boot')
        record = distance(10.)
        guard.step(record, odometry(10.), [1., 0.], 10.)
        record['sensors']['front']['distance_m'] = .1
        self.assertEqual(guard.step(record, odometry(10.1), [1., 0.], 10.1)['action'], 'wait')

    def test_short_dropout_requires_two_distinct_recovered_samples(self):
        guard = RouteObstacleGuard('boot')
        bad = distance(10.)
        bad['sensors']['front'].update(valid=False, status_code=2, distance_m=None)
        self.assertEqual(guard.step(bad, odometry(10.), [1., 0.], 10.)['action'], 'wait')
        one = distance(10.2)
        result = guard.step(one, odometry(10.2), [1., 0.], 10.2)
        self.assertEqual(result['action'], 'wait')
        self.assertEqual(result['range_recovery_counts']['front'], 1)
        for now in (10.21, 10.22, 10.23):
            result = guard.step(one, odometry(now), [1., 0.], now)
            self.assertEqual(result['action'], 'wait')
            self.assertEqual(result['range_recovery_counts']['front'], 1)
        result = guard.step(distance(10.3), odometry(10.3), [1., 0.], 10.3)
        self.assertEqual(result['action'], 'continue')
        self.assertEqual(result['state'], 'cruise')
        self.assertEqual(result['range_wait_s'], 0.)

    def test_recovery_on_deadline_cannot_clear_persistent_failure(self):
        guard = RouteObstacleGuard('boot')
        bad = distance(10.);bad['sensors']['front']['valid'] = False
        guard.step(bad, odometry(10.), [1., 0.], 10.)
        self.assertEqual(guard.step(distance(10.9), odometry(10.9), [1., 0.], 10.9)['action'], 'wait')
        result = guard.step(distance(11.), odometry(11.), [1., 0.], 11.)
        self.assertEqual(result['action'], 'abort')
        self.assertEqual(result['reason'], 'range_feedback_timeout')

    def test_each_channel_has_own_deadline_and_single_good_frames_do_not_reset_it(self):
        guard = RouteObstacleGuard('boot')
        bad = distance(10.);bad['sensors']['front']['valid'] = False
        guard.step(bad, odometry(10.), [1., 0.], 10.)
        mixed = distance(10.4);mixed['sensors']['left']['valid'] = False
        result = guard.step(mixed, odometry(10.4), [1., 0.], 10.4)
        self.assertAlmostEqual(result['range_wait_by_channel_s']['front'], .4)
        self.assertAlmostEqual(result['range_wait_by_channel_s']['left'], 0.)
        mixed = distance(10.6);mixed['sensors']['front']['valid'] = False
        result = guard.step(mixed, odometry(10.6), [1., 0.], 10.6)
        self.assertAlmostEqual(result['range_wait_by_channel_s']['front'], .6)
        self.assertAlmostEqual(result['range_wait_by_channel_s']['left'], .2)
        result = guard.step(distance(11.), odometry(11.), [1., 0.], 11.)
        self.assertEqual(result['action'], 'abort')

    def test_dropout_breaks_near_consecutiveness_and_restores_blocked_state(self):
        guard = RouteObstacleGuard('boot')
        for i in range(4):
            now = 10.+.1*i
            guard.step(distance(now, {'front': .15}), odometry(now), [1., 0.], now)
        bad = distance(10.4);bad['sensors']['front']['valid'] = False
        result = guard.step(bad, odometry(10.4), [1., 0.], 10.4)
        self.assertEqual(result['counts']['front'], 0)
        for i in range(5):
            now = 10.5+.1*i
            result = guard.step(distance(now, {'front': .15}), odometry(now), [1., 0.], now)
            self.assertEqual(result['action'], 'wait' if i == 0 else 'continue' if i < 4 else 'stop')
        bad = distance(11.);bad['sensors']['left']['valid'] = False
        self.assertEqual(guard.step(bad, odometry(11.), [1., 0.], 11.)['action'], 'wait')
        guard.step(distance(11.1), odometry(11.1), [1., 0.], 11.1)
        result = guard.step(distance(11.2), odometry(11.2), [1., 0.], 11.2)
        self.assertEqual(result['action'], 'stop')
        self.assertEqual(result['state'], 'blocked')

    def test_direction_unverified_cannot_propose_recovery(self):
        guard = self.blocked(detours=True, verified=False)
        result = guard.step(distance(10.5, {'front': .15}, verified=False), odometry(10.5), [1., 0.], 10.5, stationary=True)
        self.assertEqual(result['action'], 'stop')
        self.assertEqual(result['reason'], 'sensor_directions_unverified')
        self.assertIsNone(result['proposal'])

    def test_default_stop_never_resumes_after_clear_packets(self):
        guard = self.blocked()
        for i in range(5):
            now = 10.5+i*.1
            result = guard.step(distance(now), odometry(now), [1., 0.], now, stationary=True)
            self.assertEqual(result['action'], 'stop')
            self.assertIsNone(result['proposal'])

    def test_detour_requires_stationary_then_separate_clearance_acceptance(self):
        guard = self.blocked(detours=True)
        result = guard.step(distance(10.5, {'front': .15}), odometry(10.5), [1., 0.], 10.5)
        self.assertEqual(result['reason'], 'verify_four_wheel_stop')
        result = guard.step(distance(10.6, {'front': .15}), odometry(10.6), [1., 0.], 10.6, stationary=True)
        self.assertEqual(result['action'], 'propose_detour')
        proposal = result['proposal']
        self.assertEqual(proposal['direction'], 'rear')
        self.assertAlmostEqual(proposal['target_pose_xyyaw'][0], -.1)
        self.assertTrue(proposal['must_validate_swept_clearance'])
        proposal['target_pose_xyyaw'][0] = 999.
        self.assertAlmostEqual(guard.proposal['target_pose_xyyaw'][0], -.1)
        with self.assertRaises(ValueError):
            guard.accept_detour(proposal['proposal_id'], 10.6)
        guard.accept_detour(proposal['proposal_id'], 10.6, swept_clearance_validated=True)
        self.assertEqual(guard.step(distance(10.7), odometry(10.7, x=-.04, path=.04), [1., 0.], 10.7)['action'], 'continue')

    def test_body_axis_detour_is_rotated_into_odometry_frame(self):
        guard = self.blocked(detours=True, yaw=math.pi/2)
        result = guard.step(distance(10.5, {'front': .15}), odometry(10.5, yaw=math.pi/2), [1., 0.], 10.5, stationary=True)
        target = result['proposal']['target_pose_xyyaw']
        self.assertAlmostEqual(target[0], 0.)
        self.assertAlmostEqual(target[1], -.1)

    def test_recovery_has_no_unbounded_wait_or_travel(self):
        for now, path in ((71., 0.), (10.5, 1.1)):
            guard = self.blocked(detours=True)
            result = guard.step(distance(now), odometry(now, path=path), [1., 0.], now, stationary=True)
            self.assertEqual(result['action'], 'abort')
            self.assertEqual(result['reason'], 'recovery_time_or_distance_limit')

    def test_identity_or_gap_reset_is_not_used_as_motion(self):
        for change in ({'session_id': 'other'}, {'calibration_id': 'other'}, {'gap_count': 1}):
            guard = RouteObstacleGuard('boot')
            guard.step(distance(10.), odometry(10.), [1., 0.], 10.)
            odom = odometry(10.1);odom.update(change)
            result = guard.step(distance(10.1), odom, [1., 0.], 10.1)
            self.assertEqual(result['reason'], 'odometry_identity_or_gap_changed')
            self.assertEqual(result['action'], 'abort')

    def test_escape_bypass_release_requires_recompile_and_keeps_region_memory(self):
        guard = self.blocked(detours=True)
        result = guard.step(distance(10.5, {'front': .15}), odometry(10.5), [1., 0.], 10.5, stationary=True)
        guard.accept_detour(result['proposal']['proposal_id'], 10.5, swept_clearance_validated=True)
        result = guard.step(distance(10.6, {'front': .28, 'left': 2.}), odometry(10.6, x=-.1, path=.1), [1., 0.], 10.6, stationary=True)
        self.assertEqual(result['proposal']['stage'], 'bypass')
        self.assertEqual(result['proposal']['direction'], 'left')
        guard.accept_detour(result['proposal']['proposal_id'], 10.6, swept_clearance_validated=True)
        for i in range(3):
            now = 10.7+i*.1
            result = guard.step(distance(now), odometry(now, x=-.1, y=.2, path=.3), [1., 0.], now, stationary=True)
        self.assertEqual(result['action'], 'resume')
        self.assertEqual(result['reason'], 'recompile_remaining_route_from_current_pose')
        with self.assertRaises(ValueError):guard.confirm_rejoined()
        guard.confirm_rejoined(independently_validated=True)
        # A caller cannot get an endless retry by handing back the original goal.
        for i in range(5):
            now = 11.+i*.1
            result = guard.step(distance(now, {'front': .15}), odometry(now, path=.6), [1., 0.], now)
        self.assertEqual(result['action'], 'abort')
        self.assertEqual(result['reason'], 'repeated_blocked_region')

    def test_new_obstacle_or_excess_motion_aborts_accepted_recovery(self):
        for values, kwargs, reason in (({'rear': .1}, {'x': -.02, 'path': .02}, 'new_obstacle_in_recovery_direction'),
                                     ({}, {'x': -.4, 'path': .4}, 'recovery_motion_envelope_exceeded')):
            guard = self.blocked(detours=True)
            result = guard.step(distance(10.5, {'front': .15}), odometry(10.5), [1., 0.], 10.5, stationary=True)
            guard.accept_detour(result['proposal']['proposal_id'], 10.5, swept_clearance_validated=True)
            result = guard.step(distance(10.6, values), odometry(10.6, **kwargs), [1., 0.], 10.6)
            self.assertEqual(result['action'], 'abort')
            self.assertEqual(result['reason'], reason)

    def test_inputs_are_not_mutated_and_result_is_strict_json(self):
        guard = RouteObstacleGuard('boot')
        record, odom = distance(10.), odometry(10.)
        before = copy.deepcopy((record, odom))
        result = guard.step(record, odom, [1., 0.], 10.)
        self.assertEqual((record, odom), before)
        json.dumps(result, allow_nan=False)
        self.assertEqual(guard.step(record, odom, [10**1000, 0.], 10.)['action'], 'abort')

    def test_bad_config_cannot_remove_bounds(self):
        for change in ({'consecutive_samples': 0}, {'release_m': .1}, {'detour_step_m': 1.}, {'max_attempts': 1000}):
            with self.assertRaises(ValueError):GuardConfig(**change)


class OptionalRangeGuardTests(unittest.TestCase):
    def guard(self):
        return RouteObstacleGuard('boot', missing_range_policy='skip_invalid')

    def front_only(self, now, value=.15):
        packet = distance(now, {'front': value})
        packet['sensors'] = {'front': packet['sensors']['front']}
        return packet

    def test_missing_ranges_never_pause_or_expire_route_but_are_unknown(self):
        guard = self.guard()
        for now in (10., 10.1, 11., 12., 30., 90.):
            result = guard.step({}, odometry(now), [1., 0.], now)
            self.assertEqual(result['action'], 'continue')
            self.assertEqual(result['state'], 'cruise')
            self.assertEqual(result['reason'], 'range_feedback_skipped')
            self.assertEqual(result['missing_range_policy'], 'skip_invalid')
            self.assertEqual(result['valid_channels'], [])
            self.assertEqual(set(result['invalid_channels']), {'front', 'right', 'rear', 'left'})
            self.assertTrue(result['degraded'])
            self.assertFalse(result['space_verified_clear'])
            self.assertFalse(result['automatic_detour_available'])
            self.assertEqual(result['range_wait_s'], 0.)

    def test_one_valid_channel_still_stops_on_its_fifth_unique_near_sample(self):
        guard = self.guard()
        for i in range(5):
            now = 10.+i*.1
            result = guard.step(self.front_only(now), odometry(now), [1., 0.], now)
            self.assertEqual(result['valid_channels'], ['front'])
            self.assertEqual(result['counts']['front'], i+1)
            self.assertEqual(result['action'], 'continue' if i < 4 else 'stop')
        self.assertEqual(result['reason'], 'five_near_samples')
        self.assertTrue(result['degraded'])

    def test_first_valid_new_frame_after_missing_counts_immediately(self):
        guard = self.guard()
        self.assertEqual(guard.step({}, odometry(10.), [1., 0.], 10.)['action'], 'continue')
        result = guard.step(self.front_only(12.), odometry(12.), [1., 0.], 12.)
        self.assertEqual(result['action'], 'continue')
        self.assertEqual(result['counts']['front'], 1)
        self.assertEqual(result['valid_channels'], ['front'])
        self.assertEqual(result['range_recovery_counts']['front'], 0)

    def test_missing_sample_breaks_near_sequence_and_duplicate_cannot_recreate_it(self):
        guard = self.guard()
        for i in range(4):
            now = 10.+i*.1
            record = self.front_only(now)
            guard.step(record, odometry(now), [1., 0.], now)
        result = guard.step({}, odometry(10.4), [1., 0.], 10.4)
        self.assertEqual(result['counts']['front'], 0)
        result = guard.step(record, odometry(10.41), [1., 0.], 10.41)
        self.assertEqual(result['counts']['front'], 0)
        self.assertEqual(result['action'], 'continue')
        for i in range(5):
            now = 10.5+i*.1
            result = guard.step(self.front_only(now), odometry(now), [1., 0.], now)
            self.assertEqual(result['counts']['front'], i+1)
            self.assertEqual(result['action'], 'continue' if i < 4 else 'stop')

    def test_invalid_stale_wrong_boot_and_future_ranges_are_ignored_not_infinity(self):
        for mutate in (
            lambda d: d.update(boot_id='old'),
            lambda d: d.update(online=False),
            lambda d: d.update(monotonic_ns=int(8.*1e9)),
            lambda d: d.update(monotonic_ns=int(12.*1e9)),
            lambda d: d['sensors']['front'].update(valid=False, status_code=2),
            lambda d: d['sensors']['front'].update(distance_m=math.nan),
            lambda d: d['sensors']['front'].update(monotonic_ns=int(9.*1e9)),
        ):
            guard = self.guard()
            record = self.front_only(10.)
            mutate(record)
            for now in (10., 10.1, 11.1):
                result = guard.step(record, odometry(now), [1., 0.], now)
                self.assertEqual(result['action'], 'continue')
                self.assertEqual(result['counts']['front'], 0)
                self.assertIn('front', result['invalid_channels'])
                self.assertNotIn('front', guard.readings)
                self.assertFalse(result['space_verified_clear'])

    def test_confirmed_obstacle_cannot_be_unlocked_by_ranges_disappearing(self):
        guard = self.guard()
        for i in range(5):
            now = 10.+i*.1
            result = guard.step(self.front_only(now), odometry(now), [1., 0.], now)
        self.assertEqual(result['action'], 'stop')
        for now in (10.5, 11., 13.):
            result = guard.step({}, odometry(now), [1., 0.], now)
            self.assertEqual(result['action'], 'stop')
            self.assertEqual(result['reason'], 'obstacle_stop_latched')
            self.assertEqual(result['state'], 'blocked')

    def test_odometry_identity_clock_and_pose_failures_remain_fatal(self):
        for change in ({'boot_id': 'old'}, {'session_id': 'other'}, {'gap_count': 1},
                       {'sample_time_s': 9.}, {'x_m': math.nan}, {'valid': False}):
            guard = self.guard()
            guard.step({}, odometry(10.), [1., 0.], 10.)
            odom = odometry(10.1);odom.update(change)
            self.assertEqual(guard.step({}, odom, [1., 0.], 10.1)['action'], 'abort')
        guard = self.guard()
        guard.step({}, odometry(10.), [1., 0.], 10.)
        self.assertEqual(guard.step({}, odometry(9.), [1., 0.], 9.)['action'], 'abort')

    def test_optional_policy_is_explicit_and_forbids_detours(self):
        self.assertEqual(RouteObstacleGuard('boot').missing_range_policy, 'required')
        with self.assertRaises(ValueError):
            RouteObstacleGuard('boot', missing_range_policy='skip_invalid', allow_detours=True)
        with self.assertRaises(ValueError):
            RouteObstacleGuard('boot', missing_range_policy='ignore_everything')


if __name__ == '__main__':
    unittest.main()
