"""Offline sparse-range planning tests. No devices, services or control IO."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from route_local_recovery import LocalRecoveryPlanner, POLICY, segment_hits_point_memory


def odom(t=1., x=0., y=0., yaw=0., path=0.):
    return dict(x_m=x, y_m=y, yaw_rad=yaw, path_m=path, monotonic_s=t,
                boot_id='boot', session_id='session', calibration_id='cal', gap_count=0)


def plan(p, o=None, *, readings=None, valid=None, stamps=True, goal=(1., 0.), **kwargs):
    o = o or odom()
    values = dict(front=.30, right=1., rear=1., left=1.)
    values.update(readings or {})
    return p.plan(o, values, set(values) if valid is None else valid, goal,
                  range_sample_ids=({d: o['monotonic_s'] for d in values} if stamps else None),
                  blocked_directions=['front'], **kwargs)


class LocalRecoveryTests(unittest.TestCase):
    def test_exact_policy_and_predictive_braking_retreat(self):
        self.assertEqual(POLICY, dict(version=1, max_step_m=.20, max_path_m=1.,
            max_steps=8, speed_m_s=.05, max_time_s=90.))
        result = plan(LocalRecoveryPlanner())
        candidate = result['candidates'][0]
        self.assertEqual(result['action'], 'select')
        self.assertEqual(candidate['direction'], 'rear')
        self.assertEqual(candidate['dx_m'], -.15)
        self.assertEqual(candidate['speed_limit_m_s'], .05)
        self.assertEqual(candidate['evidence'], 'bounded_sparse_range_reactive')
        self.assertFalse(candidate['space_verified_clear'])

    def test_invalid_is_not_a_free_direction_and_near_is_hold(self):
        p = LocalRecoveryPlanner()
        result = plan(p, valid={'front'})
        self.assertEqual(result['action'], 'hold')
        self.assertFalse(result['candidates'])
        result = plan(p, odom(2.), readings={'front': .119})
        self.assertEqual(result['reason'], 'range_below_12cm')
        self.assertFalse(result['candidates'])
        self.assertEqual(plan(p, odom(3.), readings={'front': 0.})['reason'], 'range_below_12cm')

    def test_side_threshold_and_dimensions(self):
        result = plan(LocalRecoveryPlanner(), readings={'front': .5, 'right': .54, 'left': .8})
        self.assertEqual(result['candidates'][0]['direction'], 'left')
        self.assertFalse(any(c['direction'] == 'right' for c in result['candidates']))
        self.assertEqual(plan(LocalRecoveryPlanner(), footprint_length_m=None)['action'], 'hold')
        result = plan(LocalRecoveryPlanner(), footprint_width_m=1., readings={'front': .5, 'left': .6, 'right': .6})
        self.assertFalse(any(c['direction'] in ('left', 'right') for c in result['candidates']))

    def test_body_world_transform_and_obstacle_estimate(self):
        p = LocalRecoveryPlanner()
        result = plan(p, odom(yaw=math.pi/2))
        c = result['candidates'][0]
        self.assertAlmostEqual(c['target_pose_xyyaw'][0], 0.)
        self.assertAlmostEqual(c['target_pose_xyyaw'][1], -.15)
        self.assertAlmostEqual(result['memory']['incident']['obstacle_world_xy_estimate'][1], .6)

    def test_backing_up_alone_never_rejoins(self):
        p = LocalRecoveryPlanner()
        first = plan(p)['candidates'][0]
        p.record_step(first['id'], odom(2., x=-.15, path=.15))
        for t in (3., 4., 5.):
            result = plan(p, odom(t, x=-.15, path=.15), readings={'front': 1.})
            self.assertEqual(result['action'], 'select')
            self.assertIn(result['candidates'][0]['direction'], ('left', 'right'))

    def test_lateral_then_fresh_clear_probe_then_rejoin(self):
        p = LocalRecoveryPlanner()
        # The target is before the remembered obstacle's rectangular footprint
        # exclusion zone (point x=.66, half-length+.025=.325, target x=.30).
        def nearby(o=None, **kw):
            return plan(p, o, goal=(.30, 0.), **kw)
        first = nearby(readings={'front': .36})['candidates'][0]
        p.record_step(first['id'], odom(2., x=-.15, path=.15))
        side = nearby(odom(3., x=-.15, path=.15), readings={'front': .51})['candidates'][0]
        self.assertEqual(side['direction'], 'right')
        p.record_step(side['id'], odom(4., x=-.15, y=-.15, path=.3))
        # Same source sample, even across polls, cannot become three samples.
        for _ in range(4):
            result = nearby(odom(5., x=-.15, y=-.15, path=.3), readings={'front': 1.})
            self.assertEqual(result['action'], 'hold')
            self.assertFalse(result['candidates'])
        self.assertEqual(result['memory']['incident']['clear_counts']['front'], 1)
        for t in (6., 7.):
            result = nearby(odom(t, x=-.15, y=-.15, path=.3), readings={'front': 1.})
        advance = result['candidates'][0]
        self.assertEqual(advance['direction'], 'front')
        p.record_step(advance['id'], odom(8., y=-.15, path=.45))
        result = nearby(odom(9., y=-.15, path=.45), readings={'front': 1.})
        self.assertNotEqual(result['action'], 'rejoin')
        p.record_step(result['candidates'][0]['id'], odom(10., x=.15, y=-.15, path=.6))
        result = nearby(odom(11., x=.15, y=-.15, path=.6), readings={'front': 1.})
        self.assertEqual(result['action'], 'rejoin')
        self.assertGreater(result['memory']['incident']['net_progress_m'], .02)
        self.assertFalse(result['space_verified_clear'])

    def test_missing_sample_ids_cannot_release(self):
        p = LocalRecoveryPlanner()
        side = plan(p, readings={'front': .5})['candidates'][0]
        p.record_step(side['id'], odom(2., y=-.15, path=.15))
        for t in (3., 4., 5., 6.):
            result = plan(p, odom(t, y=-.15, path=.15), readings={'front': 1.}, stamps=False)
            self.assertFalse(any(c['direction'] == 'front' for c in result['candidates']))
            self.assertNotEqual(result['action'], 'rejoin')

    def test_failed_step_accounts_actual_distance_and_avoids_retry(self):
        p = LocalRecoveryPlanner()
        c = plan(p)['candidates'][0]
        memory = p.record_step(c['id'], odom(2., x=-.03, path=.04), succeeded=False)
        self.assertEqual(memory['steps'], 1)
        self.assertAlmostEqual(memory['path_m'], .04)
        result = plan(p, odom(3., x=-.03, path=.04))
        self.assertFalse(any(c['direction'] == 'rear' for c in result['candidates']))
        with self.assertRaises(ValueError):
            p.record_step('forged', odom(4.))

    def test_budget_and_identity_fault_hold_preserving_task(self):
        for key, value, expected in [('steps', 8, 'recovery_step_budget'),
                ('path_m', 1., 'recovery_path_budget'), ('active_time_s', 90., 'recovery_time_budget')]:
            p = LocalRecoveryPlanner()
            plan(p)
            p.memory[key] = value
            result = plan(p, odom(2.))
            self.assertEqual(result['reason'], expected)
            self.assertTrue(result['preserve_task'])
        p = LocalRecoveryPlanner()
        plan(p)
        changed = odom(2.)
        changed['calibration_id'] = 'new'
        self.assertEqual(plan(p, changed)['reason'], 'odometry_identity_or_gap_changed')

    def test_new_goal_keeps_route_budget_and_memory_round_trip(self):
        p = LocalRecoveryPlanner()
        c = plan(p)['candidates'][0]
        p.record_step(c['id'], odom(2., x=-.15, path=.15))
        result = plan(p, odom(3., x=-.15, path=.15), goal=(2., 0.))
        self.assertEqual(result['memory']['steps'], 1)
        self.assertAlmostEqual(result['memory']['path_m'], .15)
        restored = plan(LocalRecoveryPlanner(), odom(4., x=-.15, path=.15),
                        goal=(2., 0.), incident_memory=result['memory'])
        self.assertEqual(restored['memory']['steps'], 1)

    def test_overshoot_or_heading_change_latches_hold(self):
        p = LocalRecoveryPlanner()
        c = plan(p)['candidates'][0]
        p.record_step(c['id'], odom(2., x=-.22, path=.22))
        self.assertEqual(plan(p, odom(3., x=-.22, path=.22))['reason'], 'measured_step_exceeded_envelope')

    def test_candidate_expires_on_new_plan_and_record_checks_identity(self):
        p = LocalRecoveryPlanner()
        old = plan(p)['candidates'][0]
        new = plan(p, odom(2.))['candidates'][0]
        with self.assertRaises(ValueError):
            p.record_step(old['id'], odom(3., x=-.15, path=.15))
        changed = odom(3., x=-.15, path=.15)
        changed['session_id'] = 'reset'
        self.assertEqual(p.record_step(new['id'], changed)['fault'], 'odometry_identity_or_gap_changed')

    def test_inactive_time_does_not_consume_recovery_budget(self):
        p = LocalRecoveryPlanner()
        plan(p)
        p.memory['active'] = False  # The same state set by successful rejoin.
        result = plan(p, odom(500.), goal=(2., 0.))
        self.assertEqual(result['action'], 'select')
        self.assertEqual(result['memory']['active_time_s'], 0.)

    def test_no_direction_oscillation_after_chosen_side(self):
        p = LocalRecoveryPlanner()
        side = plan(p, readings={'front': .5})['candidates'][0]
        p.record_step(side['id'], odom(2., y=-.15, path=.15))
        result = plan(p, odom(3., y=-.15, path=.15), readings={'front': .3, 'right': .4, 'left': 3.})
        self.assertEqual(result['action'], 'hold')
        self.assertFalse(result['candidates'])

    def test_rejoin_diagonal_cannot_cut_back_into_remembered_point(self):
        p = LocalRecoveryPlanner()
        c = plan(p)['candidates'][0]
        p.record_step(c['id'], odom(2., x=-.15, path=.15))
        c = plan(p, odom(3., x=-.15, path=.15))['candidates'][0]
        p.record_step(c['id'], odom(4., x=-.15, y=-.15, path=.3))
        for t in (5., 6., 7.):
            result = plan(p, odom(t, x=-.15, y=-.15, path=.3), readings={'front': 1.})
        p.record_step(result['candidates'][0]['id'], odom(8., y=-.15, path=.45))
        result = plan(p, odom(9., y=-.15, path=.45), readings={'front': 1.})
        p.record_step(result['candidates'][0]['id'], odom(10., x=.15, y=-.15, path=.6))
        result = plan(p, odom(11., x=.15, y=-.15, path=.6), readings={'front': 1.})
        self.assertEqual(result['action'], 'select')
        self.assertTrue(result['memory']['incident']['rejoin_blocked_by_point_memory'])
        self.assertEqual(result['candidates'][0]['direction'], 'right')
        # The next forward .15 m step itself enters the remembered body's zone.
        self.assertFalse(any(c['direction'] == 'front' for c in result['candidates']))
        self.assertFalse(result['space_verified_clear'])

    def test_rectangular_sweep_does_not_use_excessive_circumscribed_circle(self):
        self.assertFalse(segment_hits_point_memory((.15, -.15, 0.), (.30, 0.), (.66, 0.), .60, .60))
        self.assertTrue(segment_hits_point_memory((.15, -.15, 0.), (1., 0.), (.60, 0.), .60, .60))
        self.assertTrue(segment_hits_point_memory((.15, -.15, 0.), (.30, -.15), (.60, 0.), .60, .60))
        # Rotation invariance and a non-square footprint test the transform.
        self.assertFalse(segment_hits_point_memory((.15, .15, math.pi/2), (0., .30), (0., .66), .60, .40))
        self.assertTrue(segment_hits_point_memory((.15, .15, math.pi/2), (0., 1.), (0., .60), .60, .40))

    def test_side_probe_waits_for_three_real_samples_without_overshoot(self):
        p = LocalRecoveryPlanner()
        c = plan(p, readings={'front': .5})['candidates'][0]
        p.record_step(c['id'], odom(2., y=-.15, path=.15))
        for t in (3., 4.):
            result = plan(p, odom(t, y=-.15, path=.15), readings={'front': 1.})
            self.assertEqual(result['action'], 'hold')
            self.assertEqual(result['reason'], 'awaiting_distinct_clear_samples')
            self.assertFalse(result['candidates'])
        result = plan(p, odom(5., y=-.15, path=.15), readings={'front': 1.})
        self.assertEqual(result['candidates'][0]['direction'], 'front')

    def test_three_same_ray_farther_samples_retire_only_old_point_with_audit(self):
        p = LocalRecoveryPlanner()
        plan(p)
        for t in (2., 3.):
            result = plan(p, odom(t), readings={'front': 1.}, valid={'front'})
            self.assertEqual(len(result['memory']['obstacle_points_xy']), 1)
        result = plan(p, odom(4.), readings={'front': 1.}, valid={'front'})
        self.assertEqual(result['memory']['obstacle_points_xy'], [])
        audit = result['memory']['point_retirement_audit'][0]
        self.assertEqual([s['source_stamp'] for s in audit['samples']], [2., 3., 4.])
        self.assertEqual(audit['original_source_stamp'], 1.)
        self.assertIn('10cm_beyond_old_point', audit['reason'])
        self.assertFalse(audit['space_verified_clear'])
        self.assertFalse(result['space_verified_clear'])
        # Other directions remain unknown: deleting an old hit is not free-space evidence.
        self.assertEqual(result['action'], 'hold')
        self.assertFalse(result['candidates'])

    def test_duplicate_or_regressed_stamps_cannot_retire_point(self):
        p = LocalRecoveryPlanner()
        plan(p)
        for _ in range(5):
            result = plan(p, odom(2.), readings={'front': 1.})
        self.assertEqual(result['memory']['point_memory'][0]['clear_count'], 1)
        self.assertEqual(len(result['memory']['obstacle_points_xy']), 1)
        result = p.plan(odom(3.), dict(front=1., rear=1.), {'front', 'rear'}, (1., 0.),
                        blocked_directions=['front'], range_sample_ids={'front': 1.5, 'rear': 3.})
        self.assertEqual(result['memory']['point_memory'][0]['clear_count'], 0)
        self.assertTrue(result['memory']['point_memory'][0]['active'])

    def test_cross_track_or_heading_change_cannot_erase_old_point(self):
        for lateral, yaw in ((.021, 0.), (0., math.radians(1.1))):
            p = LocalRecoveryPlanner()
            plan(p)
            for t in (2., 3., 4., 5.):
                result = plan(p, odom(t, y=lateral, yaw=yaw), readings={'front': 2.})
            self.assertEqual(len(result['memory']['obstacle_points_xy']), 1)
            self.assertEqual(result['memory']['point_memory'][0]['clear_count'], 0)
            self.assertFalse(result['memory']['point_retirement_audit'])

    def test_unknown_near_and_conflicting_same_sample_reset_retirement_sequence(self):
        for interruption in ('missing', 'near', 'same_sample_conflict'):
            p = LocalRecoveryPlanner()
            plan(p)
            plan(p, odom(2.), readings={'front': 1.})
            plan(p, odom(3.), readings={'front': 1.})
            if interruption == 'missing':
                result = plan(p, odom(4.), readings={'front': 1.}, valid={'rear', 'left', 'right'})
            elif interruption == 'near':
                result = plan(p, odom(4.), readings={'front': .11})
            else:
                result = plan(p, odom(3.), readings={'front': 1.2})
            self.assertEqual(result['memory']['point_memory'][0]['clear_count'], 0)
            for t in (5., 6.):
                result = plan(p, odom(t), readings={'front': 1.})
                self.assertEqual(len(result['memory']['obstacle_points_xy']), 1)
            result = plan(p, odom(7.), readings={'front': 1.})
            self.assertFalse(result['memory']['obstacle_points_xy'])

    def test_farther_than_old_hit_but_less_than_ten_centimeters_is_not_enough(self):
        p = LocalRecoveryPlanner()
        plan(p)
        for t in (2., 3., 4., 5.):
            result = plan(p, odom(t), readings={'front': .39})
        self.assertEqual(len(result['memory']['obstacle_points_xy']), 1)
        self.assertEqual(result['memory']['point_memory'][0]['clear_count'], 0)

    def test_legacy_unknown_ray_and_changed_sensor_face_are_not_erasable(self):
        p = LocalRecoveryPlanner()
        memory = plan(p)['memory']
        memory.pop('point_memory')
        memory.pop('point_retirement_audit')
        legacy = LocalRecoveryPlanner()
        for t in (2., 3., 4., 5.):
            result = plan(legacy, odom(t), readings={'front': 1.}, incident_memory=memory)
        self.assertEqual(len(result['memory']['obstacle_points_xy']), 1)
        self.assertEqual(result['memory']['point_memory'][0]['provenance'], 'legacy_unknown')
        for t in (2., 3., 4., 5.):
            result = plan(p, odom(t), readings={'front': 1.}, footprint_length_m=.70)
        self.assertEqual(len(result['memory']['obstacle_points_xy']), 1)

    def test_dynamic_obstacle_removed_on_same_ray_releases_later_rejoin(self):
        p = LocalRecoveryPlanner()
        first = plan(p)['candidates'][0]
        p.record_step(first['id'], odom(2., x=-.15, path=.15))
        for t in (3., 4., 5.):
            result = plan(p, odom(t, x=-.15, path=.15), readings={'front': 1.})
        self.assertEqual(result['memory']['obstacle_points_xy'], [])
        side = result['candidates'][0]
        p.record_step(side['id'], odom(6., x=-.15, y=-.15, path=.30))
        result = plan(p, odom(7., x=-.15, y=-.15, path=.30), readings={'front': 1.})
        p.record_step(result['candidates'][0]['id'], odom(8., y=-.15, path=.45))
        result = plan(p, odom(9., y=-.15, path=.45), readings={'front': 1.})
        p.record_step(result['candidates'][0]['id'], odom(10., x=.15, y=-.15, path=.60))
        result = plan(p, odom(11., x=.15, y=-.15, path=.60), readings={'front': 1.})
        self.assertEqual(result['action'], 'rejoin')
        self.assertFalse(result['memory']['incident']['rejoin_blocked_by_point_memory'])
        self.assertFalse(result['space_verified_clear'])

    def test_missing_sides_cannot_cause_unbounded_retreat_fallback(self):
        p = LocalRecoveryPlanner()
        result = plan(p, valid={'front', 'rear'})
        p.record_step(result['candidates'][0]['id'], odom(2., x=-.15, path=.15))
        result = plan(p, odom(3., x=-.15, path=.15), valid={'front', 'rear'})
        self.assertAlmostEqual(result['candidates'][0]['distance_m'], .05)
        p.record_step(result['candidates'][0]['id'], odom(4., x=-.20, path=.20))
        for t in (5., 6., 7.):
            result = plan(p, odom(t, x=-.20, path=.20), valid={'front', 'rear'})
            self.assertEqual(result['action'], 'hold')
            self.assertFalse(result['candidates'])
            self.assertAlmostEqual(result['memory']['incident']['retreat_path_m'], .20)
        # Even moving forward again cannot refund cumulative retreat allowance.
        result = plan(p, odom(8., x=0., path=.40), valid={'front', 'rear'})
        self.assertEqual(result['action'], 'hold')
        self.assertFalse(result['candidates'])

    def test_actual_retreat_history_survives_legacy_memory_and_new_goal(self):
        p = LocalRecoveryPlanner()
        c = plan(p, valid={'front', 'rear'})['candidates'][0]
        memory = p.record_step(c['id'], odom(2., x=-.15, path=.15))
        memory['incident'].pop('retreat_path_m')
        restored = LocalRecoveryPlanner()
        result = plan(restored, odom(3., x=-.15, path=.15), valid={'front', 'rear'}, incident_memory=memory)
        self.assertAlmostEqual(result['memory']['incident']['retreat_path_m'], .15)
        self.assertAlmostEqual(result['candidates'][0]['distance_m'], .05)
        result = plan(restored, odom(4., x=-.15, path=.15), valid={'front', 'rear'}, goal=(2., 0.))
        self.assertEqual(result['memory']['incident']['retreat_path_m'], 0.)
        self.assertAlmostEqual(result['memory']['path_m'], .15)

    def side_dropout(self, *, moved=0.):
        p = LocalRecoveryPlanner()
        c = plan(p, readings={'front': .5})['candidates'][0]
        self.assertEqual(c['direction'], 'right')
        p.record_step(c['id'], odom(2., y=-moved, path=moved), succeeded=False,
                      failure_reason='transient_range_missing')
        return p

    def test_explicit_side_dropout_holds_then_retries_same_side_once(self):
        p = self.side_dropout()
        result = plan(p, odom(3.), valid={'front', 'rear', 'left'})
        self.assertEqual(result['action'], 'hold')
        self.assertFalse(result['candidates'])
        # A post-failure baseline plus three distinct newer source samples.
        for t in (4., 5., 6.):
            result = plan(p, odom(t))
            self.assertEqual(result['action'], 'hold')
            self.assertFalse(result['candidates'])
        result = plan(p, odom(7.))
        self.assertEqual([c['direction'] for c in result['candidates']], ['right'])
        retry = result['candidates'][0]
        self.assertEqual(retry['retry_clear_source_stamps'], [5., 6., 7.])
        memory = p.record_step(retry['id'], odom(8., y=-.15, path=.15), succeeded=True)
        self.assertTrue(memory['incident']['side_retry_used'])
        self.assertIsNone(memory['incident']['side_retry'])
        self.assertTrue(memory['failed_regions'][0]['resolved'])

    def test_repeat_dropout_exhausts_retry_and_cannot_retreat_or_switch_sides(self):
        p = self.side_dropout()
        for t in (3., 4., 5., 6.):
            result = plan(p, odom(t))
        p.record_step(result['candidates'][0]['id'], odom(7.), succeeded=False,
                      failure_reason='transient_range_missing')
        for t in (8., 9., 10., 11.):
            result = plan(p, odom(t))
            self.assertEqual(result['action'], 'hold')
            self.assertEqual(result['reason'], 'transient_side_retry_exhausted')
            self.assertFalse(result['candidates'])

    def test_side_retry_requires_cooldown_and_new_clear_samples(self):
        p = self.side_dropout()
        for t in (2.01, 2.10, 2.20, 2.30):
            result = plan(p, odom(t))
            self.assertEqual(result['action'], 'hold')
        self.assertEqual(result['memory']['incident']['side_retry']['clear_count'], 3)
        # Intermittent missing data invalidates the accumulated release evidence.
        result = plan(p, odom(2.6), valid={'front', 'rear', 'left'})
        self.assertEqual(result['memory']['incident']['side_retry']['clear_count'], 0)
        for t in (2.7, 2.8):
            self.assertEqual(plan(p, odom(t))['action'], 'hold')
        self.assertEqual(plan(p, odom(2.9))['candidates'][0]['direction'], 'right')

    def test_partial_side_dropout_retries_remaining_distance_only(self):
        p = self.side_dropout(moved=.05)
        for t in (3., 4., 5., 6.):
            result = plan(p, odom(t, y=-.05, path=.05))
        self.assertEqual(result['candidates'][0]['direction'], 'right')
        self.assertAlmostEqual(result['candidates'][0]['distance_m'], .10)
        self.assertAlmostEqual(result['memory']['path_m'], .05)

    def test_unknown_or_near_failure_does_not_get_transient_retry(self):
        for reason in (None, 'near_obstacle', 'upper_recovery', 'budget'):
            p = LocalRecoveryPlanner()
            c = plan(p, readings={'front': .5})['candidates'][0]
            memory = p.record_step(c['id'], odom(2.), succeeded=False, failure_reason=reason)
            self.assertIsNone(memory['incident']['side_retry'])
            for t in (3., 4., 5., 6.):
                result = plan(p, odom(t), readings={'front': .5})
                self.assertFalse(any(c['direction'] == 'right' for c in result['candidates']))

    def test_successful_retry_cannot_open_another_retry_in_same_incident(self):
        p = self.side_dropout()
        for t in (3., 4., 5., 6.):
            result = plan(p, odom(t))
        p.record_step(result['candidates'][0]['id'], odom(7., y=-.15, path=.15))
        result = plan(p, odom(8., y=-.15, path=.15), readings={'front': .3})
        self.assertEqual(result['candidates'][0]['direction'], 'right')
        p.record_step(result['candidates'][0]['id'], odom(9., y=-.15, path=.15),
                      succeeded=False, failure_reason='transient_range_missing')
        result = plan(p, odom(10., y=-.15, path=.15))
        self.assertEqual(result['reason'], 'transient_side_retry_exhausted')
        self.assertFalse(result['candidates'])

    def test_emergency_near_sample_resets_pending_retry_clear_sequence(self):
        p = self.side_dropout()
        for t in (3., 4., 5.):
            result = plan(p, odom(t))
        self.assertEqual(result['memory']['incident']['side_retry']['clear_count'], 2)
        result = plan(p, odom(6.), readings={'right': .11})
        self.assertEqual(result['reason'], 'range_below_12cm')
        self.assertEqual(result['memory']['incident']['side_retry']['clear_count'], 0)
        for t in (7., 8.):
            self.assertEqual(plan(p, odom(t))['action'], 'hold')
        self.assertEqual(plan(p, odom(9.))['candidates'][0]['direction'], 'right')

    def test_transient_retry_does_not_bypass_remembered_body_sweep(self):
        p = self.side_dropout()
        p.memory['point_memory'].append(dict(point_xy=[0., -.4], active=True,
            direction=None, observation_yaw_rad=None, face_offset_m=None,
            provenance='legacy_unknown', clear_count=0, clear_samples=[]))
        for t in (3., 4., 5., 6.):
            result = plan(p, odom(t))
        self.assertEqual(result['action'], 'hold')
        self.assertFalse(result['candidates'])
        self.assertFalse(result['space_verified_clear'])


if __name__ == '__main__':
    unittest.main()
