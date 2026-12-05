"""Offline authorization checks; no ROS, CAN, service or IPC access."""
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import unittest
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'teleop/f710'))
from f710_motion_plan import LOCAL_RECOVERY_POLICY, MotionPlanGate
from test_f710_motion_plan import prepared, state, click, heartbeat


def seal(program):
    body = {k: v for k, v in program.items() if k != 'plan_hash'}
    program['plan_hash'] = hashlib.sha256(json.dumps(body, sort_keys=True,
        separators=(',', ':'), ensure_ascii=False, allow_nan=False).encode('utf-8')).hexdigest()
    return program['plan_hash']


class LocalRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.ticket = str(uuid.uuid4())
        self.prepared = prepared(self.ticket, kinds=('translate', 'translate'))
        program = self.prepared['program']
        program['compiler_version'] = '3'
        program['source'] = dict(type='route', id='route', title='路线')
        for row in program['segments']:
            row['speed_limit_m_s'] = .25
        program['reference']['local_recovery_policy'] = dict(LOCAL_RECOVERY_POLICY)
        self.prepared['plan_hash'] = seal(program)
        self.request = click(10., self.ticket, plan_hash=self.prepared['plan_hash'])
        self.gate, self.t = MotionPlanGate('boot', 9.), 10.

    def admission(self):
        return self.gate.step(now=self.t, ready=True, generation=1, manual_armed=False,
            neutral=True, request=self.request, heartbeat=heartbeat(self.t),
            state=state(self.t, self.ticket, prepared=self.prepared))

    def tick(self, record=None, *, dt=.04, **changes):
        self.t += dt
        frame = state(self.t, self.ticket, prepared=copy.deepcopy(self.prepared),
            request_id=self.request['request_id'], ticket_id=self.ticket,
            plan_hash=self.prepared['plan_hash'], phase='running', stage='executing_segment',
            can_execute=False, stop_confirmed=False, active_segment_index=0,
            active_segment_kind='translate')
        if record is not None:
            frame['local_recovery'] = dict(record, monotonic_s=self.t)
        frame.update(changes.pop('frame_changes', {}))
        for key in ('phase', 'base_velocity', 'active_segment_index', 'active_segment_kind',
                    'steering_prepare_headings', 'steering_prepare_heading', 'prepared'):
            if key in changes:
                frame[key] = changes.pop(key)
        args = dict(now=self.t, ready=True, generation=1, manual_armed=False, neutral=True,
            request=None, heartbeat=heartbeat(self.t), state=frame)
        args.update(changes)
        return self.gate.step(**args)

    def start(self):
        self.assertEqual(self.admission(), (True, [0., 0., 0.]))
        self.tick(phase='preparing')
        self.tick()
        self.assertTrue(self.gate.active, self.gate.reason)

    @staticmethod
    def child(index=1, phase='preparing', dx=-.10, dy=0., origin=0):
        return dict(id=index, origin_segment_index=origin, phase=phase,
            segment=dict(dx_m=dx, dy_m=dy, distance_m=math.hypot(dx, dy), speed_limit_m_s=.05))

    def complete(self, index=1, dx=-.1, dy=0.):
        for phase in ('preparing', 'running', 'finished'):
            self.tick(self.child(index, phase, dx, dy))
            self.assertTrue(self.gate.active, self.gate.reason)

    def cancelled(self, index=1, dx=-.1, dy=0., **changes):
        changes.setdefault('frame_changes', {'local_recovery_status': dict(
            stop_confirmed=True, cancelled_step_id=index)})
        return self.tick(self.child(index, 'cancelled', dx, dy), **changes)

    def rejected(self, expected=None):
        self.assertFalse(self.gate.active)
        self.assertTrue(self.gate.busy)
        self.assertIsNone(self.gate.prepare_headings)
        if expected:
            self.assertEqual(self.gate.reason, expected)

    def test_backward_then_lateral_and_resume_same_parent(self):
        self.start()
        self.tick(self.child(), steering_prepare_headings=[math.pi]*4)
        self.assertEqual(self.gate.prepare_headings, [math.pi]*4)
        self.assertEqual(self.tick(self.child(phase='running'), base_velocity=[-.05, 0., 0.]),
                         (True, [-.05, 0., 0.]))
        self.tick(self.child(phase='finished'))
        self.tick(self.child(2, dy=.2, dx=0.), steering_prepare_headings=[math.pi/2]*4)
        self.assertEqual(self.tick(self.child(2, 'running', 0., .2), base_velocity=[0., .04, 0.]),
                         (True, [0., .04, 0.]))
        # Finished child can prepare the fresh continuation back to the old goal.
        self.tick(self.child(2, 'finished', 0., .2), steering_prepare_headings=[-.4]*4)
        self.assertEqual(self.gate.prepare_headings, [-.4]*4)
        self.assertEqual(self.tick(base_velocity=[.20, 0., 0.]), (True, [.20, 0., 0.]))
        self.assertEqual(self.gate.segment_index, 0)
        self.assertEqual(self.gate.recovery_id, 2)
        self.assertAlmostEqual(self.gate.recovery_path_m, .3)
        self.tick(phase='preparing', active_segment_index=1)
        self.assertTrue(self.gate.active, self.gate.reason)

    def test_permission_requires_exact_hash_bound_route_policy(self):
        cases = ('source', 'policy', 'boolean', 'version_boolean', 'extra_policy', 'hash', 'program_hash')
        for case in cases:
            with self.subTest(case=case):
                self.setUp()
                p = self.prepared['program']
                if case == 'source': p['source']['type'] = 'gpt'
                elif case == 'policy': p['reference']['local_recovery_policy']['max_step_m'] = .21
                elif case == 'boolean': p['reference']['local_recovery_policy']['max_path_m'] = True
                elif case == 'version_boolean': p['reference']['local_recovery_policy']['version'] = True
                elif case == 'extra_policy': p['reference']['local_recovery_policy']['extra'] = 1
                elif case == 'hash': p['source']['title'] = 'unsealed change'
                else: p['plan_hash'] = 'b'*64
                if case not in ('hash', 'program_hash'):
                    self.prepared['plan_hash'] = seal(p)
                    self.request['plan_hash'] = self.prepared['plan_hash']
                self.assertFalse(self.admission()[0])
                self.assertFalse(self.gate.active)

    def test_waypoints_authorized_but_legacy_plan_has_no_recovery(self):
        p = self.prepared['program']; p['source']['type'] = 'waypoints'
        self.prepared['plan_hash'] = self.request['plan_hash'] = seal(p)
        self.start(); self.complete()
        self.setUp()
        del self.prepared['program']['reference']['local_recovery_policy']
        self.prepared['plan_hash'] = self.request['plan_hash'] = seal(self.prepared['program'])
        self.start(); self.tick(self.child())
        self.rejected('local_recovery_not_authorized')

    def test_live_program_mutation_does_not_change_permission(self):
        self.start()
        p = copy.deepcopy(self.prepared)
        p['program']['reference']['local_recovery_policy']['max_path_m'] = 10.
        self.tick(self.child(), prepared=p)
        self.rejected('local_recovery_program_changed')

    def test_plan_hash_identity_still_fixed(self):
        self.start(); self.tick(self.child())
        self.tick(self.child(phase='running'), frame_changes={'plan_hash': 'b'*64},
                  base_velocity=[-.04, 0., 0.])
        self.rejected('backend_state_invalid_stale_or_identity_changed')

    def test_invalid_geometry_and_extra_fields(self):
        for change in ({'distance_m': .2}, {'dx_m': math.nan}, {'dy_m': True},
                       {'speed_limit_m_s': .06}, {'dx_m': -.20001, 'distance_m': .20001},
                       {'dx_m': 0., 'distance_m': 0.}, {'yaw_rad': .1}):
            with self.subTest(change=change):
                self.setUp(); self.start(); child = self.child(); child['segment'].update(change)
                self.tick(child); self.rejected('invalid_local_recovery_geometry')

    def test_same_id_geometry_is_immutable(self):
        self.start(); self.tick(self.child())
        self.tick(self.child(phase='running', dx=-.11))
        self.rejected('local_recovery_geometry_changed')

    def test_id_origin_type_and_parent_phase_binding(self):
        for changes in ({'id': 2}, {'id': True}, {'origin_segment_index': 1},
                        {'origin_segment_index': False}, {'phase': 'running'}, {'phase': 'finished'}):
            with self.subTest(changes=changes):
                self.setUp(); self.start(); child = self.child(); child.update(changes)
                self.tick(child); self.rejected()
        self.setUp(); self.start(); self.tick(self.child(), phase='preparing')
        self.rejected('segment_phase_regression')

    def test_phase_regression_skip_and_new_id_before_finish(self):
        for initial, bad in (('preparing', 'finished'), ('running', 'preparing'), ('finished', 'running')):
            with self.subTest(initial=initial, bad=bad):
                self.setUp(); self.start(); self.tick(self.child())
                if initial in ('running', 'finished'): self.tick(self.child(phase='running'))
                if initial == 'finished': self.tick(self.child(phase='finished'))
                self.tick(self.child(phase=bad)); self.rejected('local_recovery_phase_regression_or_skip')
        self.setUp(); self.start(); self.tick(self.child()); self.tick(self.child(2))
        self.rejected('local_recovery_step_replay_or_skip')

    def test_disappearance_replay_and_step_skip(self):
        self.start(); self.tick(self.child()); self.tick()
        self.rejected('local_recovery_disappeared_before_finish')
        for child_id in (1, 3):
            with self.subTest(child_id=child_id):
                self.setUp(); self.start(); self.complete(); self.tick()
                self.tick(self.child(child_id)); self.rejected('local_recovery_step_replay_or_skip')

    def test_cancelled_preparation_can_wait_clear_or_select_next_step(self):
        for clear in (False, True):
            with self.subTest(clear=clear):
                self.setUp(); self.start(); self.tick(self.child())
                self.assertEqual(self.cancelled(), (True, [0., 0., 0.]))
                self.assertTrue(self.gate.active)
                spent = self.gate.recovery_time_s
                self.cancelled(dt=120.)
                self.assertEqual(self.gate.recovery_time_s, spent)
                if clear:
                    self.tick(); self.tick(dt=120.)
                    self.assertTrue(self.gate.active)
                self.tick(self.child(2, dx=0., dy=.1), steering_prepare_headings=[math.pi/2]*4)
                self.assertTrue(self.gate.active, self.gate.reason)
                self.assertEqual(self.gate.recovery_id, 2)
                self.assertAlmostEqual(self.gate.recovery_path_m, .2)
                self.assertEqual(self.tick(self.child(2, 'running', 0., .1), base_velocity=[0., .04, 0.]),
                                 (True, [0., .04, 0.]))

    def test_cancelled_requires_exact_independent_stop_proof_each_tick(self):
        for proof in (None, {}, {'stop_confirmed': False, 'cancelled_step_id': 1},
                      {'stop_confirmed': 1, 'cancelled_step_id': 1},
                      {'stop_confirmed': True, 'cancelled_step_id': True},
                      {'stop_confirmed': True, 'cancelled_step_id': 2},
                      {'stop_confirmed': True, 'cancelled_step_id': 1.0}):
            with self.subTest(proof=proof):
                self.setUp(); self.start(); self.tick(self.child())
                self.cancelled(frame_changes={'local_recovery_status': proof})
                self.rejected('invalid_local_recovery_cancel_proof')
        self.setUp(); self.start(); self.tick(self.child()); self.cancelled()
        self.tick(self.child(phase='cancelled'))
        self.rejected('invalid_local_recovery_cancel_proof')

    def test_cancelled_cannot_output_velocity_or_rejoin_steering(self):
        for change, reason in (({'base_velocity': [-.02, 0., 0.]}, 'invalid_local_recovery_velocity'),
                               ({'steering_prepare_headings': [0.]*4}, 'invalid_local_recovery_steering'),
                               ({'steering_prepare_heading': 0.}, 'invalid_local_recovery_common_steering')):
            with self.subTest(change=change):
                self.setUp(); self.start(); self.tick(self.child())
                self.assertEqual(self.cancelled(**change), (True, [0., 0., 0.]))
                self.rejected(reason)
        self.setUp(); self.start(); self.tick(self.child()); self.cancelled(); self.tick()
        self.tick(steering_prepare_headings=[0.]*4)
        self.rejected('invalid_independent_steering')

    def test_cancelled_does_not_relax_geometry_identity_or_phase_progression(self):
        for initial in ('running', 'finished'):
            with self.subTest(initial=initial):
                self.setUp(); self.start(); self.tick(self.child()); self.tick(self.child(phase='running'))
                if initial == 'finished': self.tick(self.child(phase='finished'))
                self.cancelled(); self.rejected('local_recovery_phase_regression_or_skip')
        for phase in ('preparing', 'running', 'finished'):
            with self.subTest(phase=phase):
                self.setUp(); self.start(); self.tick(self.child()); self.cancelled()
                self.tick(self.child(phase=phase)); self.rejected('local_recovery_phase_regression_or_skip')
        self.setUp(); self.start(); self.tick(self.child())
        self.cancelled(dx=-.11); self.rejected('local_recovery_geometry_changed')
        self.setUp(); self.start(); self.tick(self.child()); self.cancelled(); self.tick()
        self.tick(self.child()); self.rejected('local_recovery_step_replay_or_skip')
        self.setUp(); self.start(); self.tick(self.child()); self.cancelled(); self.tick(self.child(3))
        self.rejected('local_recovery_step_replay_or_skip')

    def test_cancelled_consumes_original_path_step_and_active_time_budgets(self):
        self.start()
        for index in range(1, 6):
            self.tick(self.child(index, dx=-.2)); self.cancelled(index, dx=-.2); self.tick()
        self.tick(self.child(6)); self.rejected('local_recovery_path_or_step_budget')
        self.setUp(); self.start()
        for index in range(1, 9):
            self.tick(self.child(index, dx=-.02)); self.cancelled(index, dx=-.02); self.tick()
        self.tick(self.child(9, dx=-.02)); self.rejected('local_recovery_path_or_step_budget')
        self.setUp(); self.start(); self.tick(self.child()); self.cancelled(dt=45.)
        self.tick(); self.tick(self.child(2)); self.cancelled(2, dt=46.)
        self.rejected('local_recovery_time_budget')

    def test_cancelled_still_respects_b_heartbeat_and_plan_identity(self):
        for change, reason in (({'b': True}, 'button_b'),
                               ({'heartbeat': None}, 'gui_heartbeat_stale_or_owner_changed')):
            with self.subTest(change=change):
                self.setUp(); self.start(); self.tick(self.child())
                self.cancelled(**change); self.rejected(reason)
        self.setUp(); self.start(); self.tick(self.child())
        self.cancelled(frame_changes={'plan_hash': 'b'*64, 'local_recovery_status':
            dict(stop_confirmed=True, cancelled_step_id=1)})
        self.rejected('backend_state_invalid_stale_or_identity_changed')

    def test_recovery_velocity_is_directional_small_and_never_rotates(self):
        for values in ([.04, 0., 0.], [-.04, .001, 0.], [-.05001, 0., 0.],
                       [0., 0., .01], [math.nan, 0., 0.], [False, 0., 0.], [0., 0.], None):
            with self.subTest(values=values):
                self.setUp(); self.start(); self.tick(self.child())
                self.assertEqual(self.tick(self.child(phase='running'), base_velocity=values), (True, [0., 0., 0.]))
                self.rejected('invalid_local_recovery_velocity')
        for phase in ('preparing', 'finished'):
            self.setUp(); self.start()
            if phase == 'finished': self.tick(self.child()); self.tick(self.child(phase='running'))
            self.tick(self.child(phase=phase), base_velocity=[-.02, 0., 0.])
            self.rejected('invalid_local_recovery_velocity')

    def test_steering_requires_zero_preparing_matching_vector_or_finished(self):
        for headings in ([0.]*4, [math.pi]*3, [math.pi]*3+[True], [4.]*4):
            with self.subTest(headings=headings):
                self.setUp(); self.start()
                self.tick(self.child(), steering_prepare_headings=headings)
                self.rejected('invalid_local_recovery_steering')
        self.setUp(); self.start(); self.tick(self.child())
        self.tick(self.child(phase='running'), steering_prepare_headings=[math.pi]*4)
        self.rejected('invalid_local_recovery_steering')
        self.setUp(); self.start(); self.tick(self.child(), steering_prepare_heading=math.pi)
        self.rejected('invalid_local_recovery_common_steering')

    def test_steps_and_path_budgets_are_cumulative_across_branches(self):
        self.start()
        for i in range(1, 6):
            self.complete(i, dx=-.2); self.tick()
        self.tick(self.child(6, dx=-.02)); self.rejected('local_recovery_path_or_step_budget')
        self.setUp(); self.start()
        for i in range(1, 9):
            self.complete(i, dx=-.02); self.tick()
        self.tick(self.child(9, dx=-.02)); self.rejected('local_recovery_path_or_step_budget')

    def test_time_budget_counts_recovery_not_normal_route(self):
        self.start(); self.tick(dt=100.); self.tick(self.child())
        self.tick(self.child(phase='running'), dt=45.)
        self.tick(self.child(phase='finished')); self.tick()
        self.tick(dt=100.); self.assertTrue(self.gate.active)
        self.tick(self.child(2)); self.tick(self.child(2, 'running'), dt=46.)
        self.rejected('local_recovery_time_budget')

    def test_finished_observation_wait_keeps_task_without_spending_motion_budget(self):
        self.start(); self.complete()
        spent = self.gate.recovery_time_s
        self.tick(self.child(phase='finished'), dt=120.)
        self.assertTrue(self.gate.active, self.gate.reason)
        self.assertEqual(self.gate.recovery_time_s, spent)
        self.tick(); self.tick(dt=120.)
        self.tick(self.child(2)); self.tick(self.child(2, 'running'), base_velocity=[-.02, 0., 0.])
        self.assertTrue(self.gate.active, self.gate.reason)
        self.assertLess(self.gate.recovery_time_s, 1.)

    def test_finished_rejoin_steering_has_its_own_cumulative_deadline(self):
        self.start(); self.complete()
        self.tick(self.child(phase='finished'), steering_prepare_headings=[0.]*4)
        self.tick(self.child(phase='finished'), dt=7.)
        self.assertTrue(self.gate.active)
        self.tick(self.child(phase='finished'), dt=100.)
        self.tick(self.child(phase='finished'), steering_prepare_headings=[0.]*4)
        self.tick(self.child(phase='finished'), dt=5.1)
        self.rejected('local_recovery_rejoin_steering_deadline')

    def test_branch_clock_stale_future_and_regression(self):
        for stamp in (-1., 100., 10.01):
            with self.subTest(stamp=stamp):
                self.setUp(); self.start(); self.tick(self.child())
                child = dict(self.child(phase='running'), monotonic_s=stamp)
                self.tick(frame_changes={'local_recovery': child})
                self.rejected('invalid_local_recovery_identity_or_clock')

    def test_b_manual_disconnect_heartbeat_and_gui_stop_remain_sticky(self):
        for override in ({'b': True}, {'neutral': False}, {'generation': 2}, {'ready': False},
                         {'heartbeat': None}, {'manual_armed': True}, {'social_busy': True}):
            with self.subTest(override=override):
                self.setUp(); self.start(); self.tick(self.child())
                self.assertEqual(self.tick(self.child(phase='running'), base_velocity=[-.04, 0., 0.],
                                          **override), (True, [0., 0., 0.]))
                self.rejected()
                self.assertEqual(self.tick(self.child(phase='running'), base_velocity=[-.04, 0., 0.]),
                                 (True, [0., 0., 0.]))
        self.setUp(); self.start(); self.tick(self.child())
        stop = click(self.t+.04, self.ticket, action='stop', target_request_id=self.request['request_id'])
        self.tick(self.child(phase='running'), request=stop)
        self.rejected('gui_stop')


if __name__ == '__main__':
    unittest.main()
