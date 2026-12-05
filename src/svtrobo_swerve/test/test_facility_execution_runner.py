"""Pure adapter/state-machine tests: no model, IPC, services, ROS or devices."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from facility_execution_runner import FacilityExecutionRunner, ExecutionRunnerError


class FakeAdapter:
    def __init__(self, clock):
        self.clock = clock
        self.calls = []
        self.feedback = None
        self.counter = 0
        self.needs_repeat = False
        self.execute_error = False

    def prepare(self, index, operation, observation, binding):
        self.calls.append(('prepare', copy.deepcopy(operation), copy.deepcopy(observation)))
        self.counter += 1
        receipt = dict(binding, session_id='backend', request_id='prepare-'+str(self.counter), monotonic_s=self.clock())
        self.feedback = dict(receipt, phase='ready', plan_hash='compiled-'+str(self.counter), needs_repeat=self.needs_repeat)
        return receipt

    def poll(self, receipt, binding):
        result = copy.deepcopy(self.feedback)
        if result is not None and not result.pop('force_stale', False):
            result['monotonic_s'] = self.clock()
        return result

    def execute(self, prepared, binding):
        self.calls.append(('execute', prepared['plan_hash']))
        if self.execute_error:
            raise OSError('Uncertain request write')
        receipt = dict(binding, session_id=prepared['session_id'], request_id='execute-'+str(self.counter),
                       plan_hash=prepared['plan_hash'], monotonic_s=self.clock())
        self.feedback = dict(receipt, phase='running', progress=0., stop_confirmed=False)
        return receipt

    def stop(self, receipt, binding):
        self.calls.append(('stop', copy.deepcopy(receipt)))
        return {'requested': True}

    def capture(self, operation, observation, binding):
        self.calls.append(('capture', operation['id']))
        return {'available': False, 'reason': 'fixture_camera_unavailable'}

    def terminal(self, now, **values):
        self.feedback.update(phase='completed', completed=True, stop_confirmed=True,
                             finished_monotonic_s=now, **values)


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.identity = dict(boot_id='boot', session_id='odom', calibration_id='cal')
        self.alignment = dict(alignment_hash='alignment', profile_id='lab', odometry_identity=self.identity,
                              map_anchor_xyyaw=[0., 0., 0.], odom_anchor_xyyaw=[0., 0., 0.])
        self.task = dict(kind='facility_execution_task', task_hash='task', profile_id='lab',
                         profile={'range_policy': 'required'}, alignment_hash='alignment',
                         physical_execution_supported=True,
                         operations=[dict(id='op-1', kind='navigate', start_pose_map_xyyaw=[0.,0.,0.],
                                          target_pose_map_xyyaw=[.3,0.,0.])])
        self.adapter = FakeAdapter(lambda:self.now)
        self.preview_calls = []
        self.review_calls = []

    def observation(self, pose=None, **changes):
        result = dict(valid=True, pose_xyyaw=pose or [0.,0.,0.], odometry_identity=copy.deepcopy(self.identity),
                      captured_monotonic_s=self.now, stationary=True, ranges_available=True)
        result.update(changes)
        return result

    def review(self, task, alignment, observation):
        self.review_calls.append(copy.deepcopy(observation))
        return dict(passed=True, task_hash=task['task_hash'], alignment_hash=alignment['alignment_hash'])

    def preview(self, task, operation, prepared, binding):
        self.preview_calls.append(prepared['plan_hash'])
        return dict(binding, passed=True, plan_hash=prepared['plan_hash'])

    def runner(self, **kwargs):
        return FacilityExecutionRunner(self.task, self.alignment, self.adapter, review_fn=self.review,
            preview_validator=kwargs.pop('preview_validator', self.preview), clock=lambda:self.now,
            task_validator=copy.deepcopy, observation_validator=lambda *args:None, **kwargs)

    def running(self, runner=None):
        runner = runner or self.runner()
        runner.review(self.observation());runner.start(self.observation())
        runner.tick(self.observation());runner.tick(self.observation())
        self.assertEqual(runner.state, 'running')
        return runner

    def confirm_stop(self, runner):
        self.now += .1
        self.adapter.feedback.update(phase='stopped', stop_confirmed=True)
        return runner.tick(self.observation())

    def test_review_never_prepares_or_executes_and_start_is_explicit_once(self):
        runner = self.runner();runner.review(self.observation())
        for _ in range(4):runner.tick(self.observation())
        self.assertEqual(self.adapter.calls, []);self.assertEqual(len(self.review_calls),1)
        runner.start(self.observation());self.assertEqual(self.adapter.calls, [])
        runner.tick(self.observation());self.assertEqual([v[0] for v in self.adapter.calls],['prepare'])
        runner.tick(self.observation());runner.tick(self.observation())
        self.assertEqual([v[0] for v in self.adapter.calls],['prepare','execute'])
        self.assertEqual(self.preview_calls,['compiled-1'])
        with self.assertRaises(ExecutionRunnerError):runner.start(self.observation())

    def test_completed_motion_needs_correct_identity_stop_and_post_terminal_pose(self):
        runner = self.running();self.now += 1
        self.adapter.terminal(self.now)
        runner.tick(self.observation([.3,0,0], captured_monotonic_s=self.now-.1))
        self.assertEqual(runner.index,0)
        self.adapter.feedback['request_id']='foreign'
        runner.tick(self.observation([.3,0,0]));self.assertEqual(runner.index,0)
        self.adapter.feedback['request_id']='execute-1';self.adapter.feedback['stop_confirmed']=False
        runner.tick(self.observation([.3,0,0]));self.assertEqual(runner.index,0)
        self.adapter.feedback['stop_confirmed']=True
        runner.tick(self.observation([.3,0,0]));self.assertEqual(runner.state,'completed')
        self.assertEqual(runner.completed_operations[0]['operation_id'],'op-1')

    def test_measured_endpoint_error_is_not_success(self):
        runner=self.running();self.now+=1;self.adapter.terminal(self.now)
        runner.tick(self.observation([.1,0,0]))
        self.assertEqual(runner.state,'needs_replan');self.assertEqual(runner.index,0)
        self.assertEqual(runner.replan_context()['remaining_operations'][0]['target_pose_map_xyyaw'],[.3,0,0])

    def test_next_operation_uses_new_observation_without_rebasing_absolute_goal(self):
        self.task['operations'].append(dict(id='op-2',kind='navigate',target_pose_map_xyyaw=[.6,0.,0.]))
        runner=self.running();self.now+=1;self.adapter.terminal(self.now)
        runner.tick(self.observation([.3,0,0]));self.assertEqual(runner.state,'dispatching')
        self.now+=.1;runner.tick(self.observation([.3,0,0]))
        operation,observed=self.adapter.calls[-1][1:]
        self.assertEqual(operation['target_pose_map_xyyaw'],[.6,0,0]);self.assertEqual(observed['pose_xyyaw'],[.3,0,0])
        self.task['operations'][1]['target_pose_map_xyyaw']=[99,99,0]
        self.assertEqual(runner.operation['target_pose_map_xyyaw'],[.6,0,0])

    def test_missing_rgb_and_animal_semantics_do_not_gate_lab_motion(self):
        runner=self.running()
        observed=self.observation(rgb_available=False,thermal_available=False,animal_detected=False,
                                  visual_scene_match=False,scene='boxes and shelves')
        self.now+=.1;observed['captured_monotonic_s']=self.now;runner.tick(observed)
        self.assertEqual(runner.state,'running')
        self.assertEqual(runner.replan_context()['measured_visual_semantics'],'observation_only')

    def test_stale_odometry_requests_own_stop_and_requires_replan(self):
        runner=self.running();self.now+=1
        runner.tick(self.observation(captured_monotonic_s=self.now-1))
        self.assertEqual(runner.state,'stopping');self.assertEqual(self.adapter.calls[-1][0],'stop')
        self.confirm_stop(runner);self.assertEqual(runner.state,'needs_replan')
        runner.tick(self.observation());self.assertEqual(len([x for x in self.adapter.calls if x[0]=='execute']),1)

    def test_range_policy_is_explicit_and_required_navigation_ranges_gate(self):
        runner=self.runner();runner.review(self.observation());runner.start(self.observation())
        runner.tick(self.observation(ranges_available=False));self.assertEqual(runner.state,'needs_replan')
        self.assertEqual(self.adapter.calls,[])
        self.task['profile']['range_policy']='skip_invalid'
        runner=self.runner();runner.review(self.observation());runner.start(self.observation())
        runner.tick(self.observation(ranges_available=False));self.assertEqual(runner.state,'preparing')

    def test_manual_cancel_never_automatically_resumes(self):
        runner=self.running();runner.tick(self.observation(cancel_requested=True))
        self.assertEqual(runner.state,'stopping');self.confirm_stop(runner)
        self.assertEqual(runner.state,'cancelled')
        for _ in range(5):runner.tick(self.observation())
        self.assertEqual(len([v for v in self.adapter.calls if v[0]=='execute']),1)
        with self.assertRaises(ExecutionRunnerError):runner.start(self.observation())

    def test_transient_pedestrian_pause_resumes_same_request_only(self):
        runner=self.running();self.adapter.feedback['phase']='paused'
        runner.tick(self.observation());self.assertEqual(runner.state,'paused_obstacle')
        self.now+=2;self.adapter.feedback.update(phase='running',progress=.1)
        runner.tick(self.observation());self.assertEqual(runner.state,'running')
        self.assertEqual(len([v for v in self.adapter.calls if v[0]=='execute']),1)
        self.assertEqual(runner.index,0)

    def test_persistent_obstacle_stops_before_requesting_replan_and_retains_goal(self):
        runner=self.running(self.runner(limits={'blocked_timeout_s':2.}))
        self.adapter.feedback['phase']='blocked';runner.tick(self.observation())
        self.now+=2.1;runner.tick(self.observation());self.assertEqual(runner.state,'stopping')
        self.confirm_stop(runner);self.assertEqual(runner.state,'needs_replan')
        context=runner.replan_context();self.assertTrue(context['preserve_absolute_targets'])
        self.assertFalse(context['automatic_execution_allowed']);self.assertEqual(len(context['remaining_operations']),1)

    def test_active_detour_has_backend_ninety_second_budget_instead_of_pause_budget(self):
        runner=self.running();self.adapter.feedback['phase']='recovering'
        runner.tick(self.observation());self.assertEqual(runner.state,'recovering_obstacle')
        self.now+=30.;runner.tick(self.observation())
        self.assertEqual(runner.state,'recovering_obstacle')
        self.assertEqual(len([v for v in self.adapter.calls if v[0]=='execute']),1)
        self.now+=60.1;runner.tick(self.observation())
        self.assertEqual(runner.state,'stopping');self.assertIn('Persistent',runner.reason)

    def test_pedestrian_wait_retains_twenty_second_bound(self):
        runner=self.running();self.adapter.feedback['phase']='paused'
        runner.tick(self.observation());self.now+=21.;runner.tick(self.observation())
        self.assertEqual(runner.state,'stopping')

    def test_repeated_recovery_incidents_also_have_total_budget(self):
        runner=self.running();self.adapter.feedback['phase']='recovering'
        runner.tick(self.observation());self.now+=70.
        self.adapter.feedback.update(phase='running',progress=.1);runner.tick(self.observation())
        self.adapter.feedback['phase']='recovering';runner.tick(self.observation());self.now+=51.
        runner.tick(self.observation());self.assertEqual(runner.state,'stopping')
        self.assertEqual(runner.status()['blocked_events'],2)

    def test_no_progress_is_bounded(self):
        runner=self.running(self.runner(limits={'no_progress_timeout_s':2.}))
        runner.tick(self.observation());self.now+=2.1;runner.tick(self.observation())
        self.assertEqual(runner.state,'stopping');self.assertIn('No measured progress',runner.reason)

    def test_missing_numeric_progress_still_uses_measured_goal_error(self):
        runner=self.running(self.runner(limits={'no_progress_timeout_s':2.}))
        self.adapter.feedback.pop('progress');runner.tick(self.observation())
        self.now+=2.1;runner.tick(self.observation())
        self.assertEqual(runner.state,'stopping');self.assertIn('No measured progress',runner.reason)

    def test_unmatched_feedback_has_short_watchdog(self):
        runner=self.running();self.adapter.feedback['request_id']='foreign'
        self.now+=1.6;runner.tick(self.observation())
        self.assertEqual(runner.state,'stopping');self.assertIn('feedback is unavailable',runner.reason)

    def test_late_stop_reconciliation_is_read_only_and_requires_exact_terminal_proof(self):
        runner=self.running();runner.cancel();self.now+=10.1;runner.tick(self.observation())
        self.assertEqual(runner.state,'requires_intervention');before=copy.deepcopy(self.adapter.calls)
        self.adapter.feedback.update(phase='stopped',stop_confirmed=True)
        runner.reconcile_stop();self.assertEqual(runner.state,'requires_intervention')
        self.adapter.feedback['finished_monotonic_s']=self.now
        self.adapter.feedback['request_id']='foreign'
        runner.reconcile_stop();self.assertEqual(runner.state,'requires_intervention')
        self.adapter.feedback['request_id']='execute-1';self.adapter.feedback['finished_monotonic_s']=self.now+1
        runner.reconcile_stop();self.assertEqual(runner.state,'requires_intervention')
        self.adapter.feedback['finished_monotonic_s']=self.now
        runner.reconcile_stop();self.assertEqual(runner.state,'cancelled');self.assertTrue(runner.status()['stop_confirmed'])
        self.assertEqual(self.adapter.calls,before)
        runner.tick(self.observation());self.assertEqual(self.adapter.calls,before)

    def test_backend_session_change_invalidates_run(self):
        runner=self.running();self.adapter.feedback['session_id']='restarted'
        runner.tick(self.observation());self.assertEqual(runner.state,'stopping')
        self.now+=10.1;runner.tick(self.observation())
        self.assertEqual(runner.state,'requires_intervention')

    def test_stale_terminal_feedback_is_ignored(self):
        runner=self.running();self.now+=1;self.adapter.terminal(self.now)
        self.adapter.feedback.update(monotonic_s=self.now-1,force_stale=True)
        runner.tick(self.observation([.3,0,0]));self.assertEqual(runner.index,0)

    def test_preview_failure_cannot_execute(self):
        runner=self.runner(preview_validator=lambda *args:{'passed':True,'plan_hash':'wrong'})
        runner.review(self.observation());runner.start(self.observation())
        runner.tick(self.observation());runner.tick(self.observation())
        self.assertEqual(runner.state,'needs_replan');self.assertEqual([x[0] for x in self.adapter.calls],['prepare'])

    def test_robot_moving_after_review_requires_new_review(self):
        runner=self.runner();runner.review(self.observation())
        with self.assertRaises(ExecutionRunnerError):runner.start(self.observation([.1,0,0]))
        self.assertEqual(self.adapter.calls,[])

    def test_uncertain_execute_does_not_accept_old_preparation_as_stop_proof(self):
        self.adapter.execute_error=True;runner=self.runner()
        runner.review(self.observation());runner.start(self.observation())
        runner.tick(self.observation());runner.tick(self.observation())
        self.assertEqual(runner.state,'stopping');self.assertTrue(runner.status()['physical_dispatch_attempted'])
        self.adapter.feedback['stop_confirmed']=True
        runner.tick(self.observation());self.assertEqual(runner.state,'stopping')
        self.now+=10.1;runner.tick(self.observation());self.assertEqual(runner.state,'requires_intervention')

    def test_aim_chunks_keep_the_absolute_target_until_measured_yaw_reached(self):
        self.task['operations']=[dict(id='aim',kind='aim',target_pose_map_xyyaw=[0,0,math.pi/2])]
        self.adapter.needs_repeat=True;runner=self.running()
        self.now+=1;self.adapter.terminal(self.now)
        runner.tick(self.observation([0,0,math.pi/3]));self.assertEqual(runner.state,'dispatching');self.assertEqual(runner.index,0)
        self.adapter.needs_repeat=False;self.now+=.1
        runner.tick(self.observation([0,0,math.pi/3]));runner.tick(self.observation([0,0,math.pi/3]))
        self.now+=1;self.adapter.terminal(self.now)
        runner.tick(self.observation([0,0,math.pi/2]));self.assertEqual(runner.state,'completed')
        prepared=[v[1] for v in self.adapter.calls if v[0]=='prepare']
        self.assertTrue(all(v['target_pose_map_xyyaw']==[0,0,math.pi/2] for v in prepared))

    def test_dwell_capture_and_virtual_door_are_not_fabricated_robot_commands(self):
        self.task['operations']=[dict(id='door',kind='door_checkpoint',virtual=True),
                                 dict(id='dwell',kind='dwell',duration_s=1.),
                                 dict(id='capture',kind='capture',capture_required=False)]
        runner=self.runner();runner.review(self.observation());runner.start(self.observation())
        runner.tick(self.observation());runner.tick(self.observation())
        self.now+=1;runner.tick(self.observation());runner.tick(self.observation());runner.tick(self.observation())
        self.assertEqual(runner.state,'completed')
        self.assertEqual([x['outcome'] for x in runner.completed_operations],['virtual_checkpoint','completed','unavailable'])
        self.assertEqual([x[0] for x in self.adapter.calls],['capture'])

    def test_actual_door_needs_explicit_correct_checkpoint_confirmation(self):
        self.task['operations']=[dict(id='door',kind='door_checkpoint',virtual=False)]
        runner=self.runner();runner.review(self.observation());runner.start(self.observation());runner.tick(self.observation())
        self.assertEqual(runner.state,'waiting_checkpoint')
        with self.assertRaises(ExecutionRunnerError):runner.confirm_checkpoint('wrong',self.observation())
        runner.confirm_checkpoint('door',self.observation());self.assertEqual(runner.state,'completed')
        self.assertEqual(self.adapter.calls,[])

    def test_animalroom_is_visible_but_not_implicitly_qualified_for_physical_start(self):
        self.task['profile_id']='animalroom';self.task['physical_execution_supported']=False
        self.alignment['profile_id']='animalroom'
        runner=self.runner();runner.review(self.observation());self.assertFalse(runner.status()['can_start'])
        with self.assertRaises(ExecutionRunnerError):runner.start(self.observation())
        self.assertEqual(self.adapter.calls,[])

    def test_real_core_task_alignment_and_rehearsal_contract(self):
        from facility_execution import load_profile, make_lab_plan, make_alignment, build_execution_task, rehearsal
        profile=load_profile('lab',{'gesture_enabled':False})
        plan=make_lab_plan(profile)
        alignment=make_alignment(profile,plan['start_pose_xyyaw'],self.observation(),
                                 operator_confirmed=True,boundary_confirmed=True,now_ns=int(self.now*1e9))
        task=build_execution_task(plan,profile,alignment)
        runner=FacilityExecutionRunner(task,alignment,self.adapter,
            review_fn=lambda task,*args:rehearsal(task),preview_validator=self.preview,clock=lambda:self.now)
        runner.review(self.observation());self.assertTrue(runner.status()['can_start'])
        self.assertEqual(self.adapter.calls,[])
        changed=self.observation();changed['odometry_identity']['session_id']='new-odom'
        with self.assertRaises(ExecutionRunnerError):runner.start(changed)

    def test_already_reached_goal_needs_no_fabricated_execution_receipt(self):
        self.task['operations'][0]['target_pose_map_xyyaw']=[.01,0,0]
        runner=self.runner();runner.review(self.observation());runner.start(self.observation())
        runner.tick(self.observation())
        self.assertEqual(runner.state,'completed');self.assertEqual(self.adapter.calls,[])
        self.assertEqual(runner.completed_operations[0]['outcome'],'already_reached')


if __name__ == '__main__':
    unittest.main()
