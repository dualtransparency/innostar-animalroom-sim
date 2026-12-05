"""Real client + Gate + server handshake over temporary files only.

Capture/start checks and the executor are mocked. Device monitors, child
workers and all writes outside the temporary tree are explicitly forbidden.
"""
import copy
from contextlib import ExitStack
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch
import uuid

ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/svtrobo_swerve/teleop/f710')]
import motion_plan_service as service
from f710_motion_plan import MotionPlanGate
from twin_motion_client import MotionPlanClient
from twin_dashboard import preset_proposal,inspect_compiled_preview
from twin_presets import get_preset
from motion_program import preview_program
from test_twin_motion_client import reference


class ServiceProtocolTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='motion-service-isolated-');self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.logs=self.root/'logs';self.logs.mkdir()
        self.stack=ExitStack();self.addCleanup(self.stack.close)
        self.now=100.;self.boot=service.ipc.BOOT;self.executions=[];self.complete=True;self.stop_proof=True
        self.coord=SimpleNamespace(STOPPED=False,FAULT_OWNERS=[])
        self.capture=self.stack.enter_context(patch.object(service,'capture_reference',side_effect=self.capture_reference))
        self.driver=self.stack.enter_context(patch.object(service,'driver_configuration',return_value='d'*64))
        self.range_policy=self.stack.enter_context(patch.object(service,'load_route_range_policy',return_value='required'))
        self.blockers=self.stack.enter_context(patch.object(service,'program_blockers',return_value=[]))
        self.warnings=self.stack.enter_context(patch.object(service,'program_warnings',return_value=[]))
        self.start_check=self.stack.enter_context(patch.object(service,'validate_start',return_value=None))
        self.monitor=self.stack.enter_context(patch.object(service,'BaseMotionMonitor',side_effect=AssertionError('Hardware monitor forbidden in protocol test')))
        self.worker=self.stack.enter_context(patch.object(service.subprocess,'Popen',side_effect=AssertionError('Hardware worker forbidden in protocol test')))
        real_write=service.ipc.write;real_optional=service.read_optional
        def checked_write(path,document):
            self.assertTrue(Path(path).resolve().is_relative_to(self.root),str(path))
            return real_write(path,document)
        def checked_read(path):
            self.assertTrue(Path(path).resolve().is_relative_to(self.root),str(path))
            return real_optional(path)
        self.stack.enter_context(patch.object(service.ipc,'write',side_effect=checked_write))
        self.stack.enter_context(patch.object(service,'read_optional',side_effect=checked_read))
        harness=self
        def fake_run(execution):return harness.execute_without_hardware(execution)
        self.real_run=service.PlanExecution.run
        self.stack.enter_context(patch.object(service.PlanExecution,'run',fake_run))
        self.server=service.MotionPlanServer(self.coord,self.logs,run_dir=self.root,clock=lambda:self.now)
        self.gate=MotionPlanGate(self.boot,self.now-.1)
        self.client=MotionPlanClient(self.root,boot_id=self.boot,clock=lambda:self.now)
        self.proposal=preset_proposal(get_preset('forward_20cm'));self.client.select(self.proposal)
        self.manual_armed=False;self.neutral=True;self.ready=True;self.button_b=False
        self.client.heartbeat(force=True);self.server.tick();self.gate_tick();self.server_tick()

    def capture_reference(self):
        result=reference();result['boot_id']=self.boot;result['odometry_identity']['boot_id']=self.boot
        result['captured_monotonic_s']=self.now;return result

    def read(self,name):return service.read_optional(self.client.path(name))

    def advance(self,seconds=.02):self.now+=seconds

    def server_tick(self):
        self.advance();self.server.tick();return self.read('state')

    def gate_tick(self):
        self.advance();self.client.heartbeat(force=True)
        owned,twist=self.gate.step(now=self.now,ready=self.ready,generation=1,
            manual_armed=self.manual_armed,neutral=self.neutral,b=self.button_b,
            request=self.read('request'),heartbeat=self.read('heartbeat'),state=self.read('state'))
        record=self.gate.input_record(self.now,manual_armed=self.manual_armed,neutral=self.neutral,
            ready=self.ready,sent_twist=twist,arm_resident_owner=None,other_control_busy=False)
        service.ipc.write(self.client.path('input'),record)
        return owned,twist

    def execute_without_hardware(self,execution):
        self.executions.append((execution.request_id,execution.session.ticket_id,execution.session.plan_hash))
        execution.folder.mkdir(parents=True,exist_ok=False)
        error=None;completed=False
        try:
            execution.session.check_request(execution.request_id)
            service.validate_start(execution.program)
            completed=self.complete
        except RuntimeError as exc:error=str(exc)
        return dict(completed=completed,stop_confirmed=self.stop_proof,error=error,
            log_dir=str(execution.folder),session_id=execution.session.session_id,
            request_id=execution.request_id,ticket_id=execution.session.ticket_id,
            plan_hash=execution.session.plan_hash,segments=[],
            fault_latched=not self.stop_proof,recovery_required=not self.stop_proof)

    def prepare(self):
        self.client.heartbeat(force=True);request=self.client.prepare()
        self.server_tick();owned,twist=self.gate_tick();view=self.client.poll()
        self.assertFalse(owned);self.assertEqual(twist,[0.,0.,0.]);self.assertIsNotNone(view['program'])
        return request,view

    def preview(self,view):
        program=view['program'];inspect_compiled_preview(program,preview_program,set(program['reference']['model_joint_positions']))
        p=view['prepared'];self.client.mark_preview_checked(p['plan_hash'],expected_key=(self.server.endpoint.session_id,p['ticket_id'],p['plan_hash']))

    def authorize(self):
        unused,view=self.prepare();self.preview(view);request=self.client.execute()
        owned,twist=self.gate_tick();self.assertTrue(owned);self.assertEqual(twist,[0.,0.,0.])
        self.assertTrue(self.gate.active);return request,view

    def finish_ack(self):
        self.gate_tick();self.assertFalse(self.gate.busy)
        state=self.server_tick();self.assertFalse(self.server.terminal_pending)
        self.assertIsNone(state['request_id']);return state

    def assert_no_hardware(self):
        self.monitor.assert_not_called();self.worker.assert_not_called()

    def test_prepare_and_preview_never_authorize_executor_or_touch_hardware(self):
        request,view=self.prepare();self.assertEqual(view['prepared']['prepare_request_id'],request['request_id'])
        self.assertEqual(view['prepared']['ui_owner_id'],self.client.owner_id)
        self.assertFalse(view['can_execute']);self.assertEqual(self.capture.call_count,1)
        self.start_check.assert_not_called();self.assertEqual(self.executions,[])
        self.preview(view);self.assertTrue(self.client.poll()['can_execute'])
        self.gate_tick();self.server_tick();self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def route_proposal(self):
        proposal=preset_proposal(get_preset('yield_left'))
        proposal['source']['type']='route'
        self.proposal=proposal;self.client.select(proposal)
        return copy.deepcopy(proposal)

    def test_prepare_instantiates_the_same_navigation_policy_as_execution(self):
        self.route_proposal()
        modes=[]
        factory=service.controller_for_program
        def observed(*args,**kwargs):
            controller=factory(*args,**kwargs)
            modes.append((controller.navigation,controller.config['final_tolerance_m']))
            return controller
        with patch.object(service,'route_range_status',return_value={'action':'continue'}), \
                patch.object(service,'controller_for_program',side_effect=observed):
            _,view=self.prepare()
        self.assertTrue(view['prepared']['eligible'])
        self.assertEqual(len(modes),len(view['program']['segments']))
        self.assertTrue(all(mode==(True,.015) for mode in modes))

    def test_posture_advisory_keeps_valid_arm_plan_and_requires_explicit_execution(self):
        self.route_proposal()
        self.warnings.return_value=[dict(code='arm_start_advisory',message='右肘15.8度，使用当前角度')]
        with patch.object(service,'route_range_status',return_value={'action':'continue'}):
            unused,view=self.prepare()
        self.assertTrue(view['program']['needs_arms']);self.assertTrue(view['prepared']['eligible'])
        self.assertFalse(view['prepared']['upper_body_skipped'])
        self.assertEqual(view['prepared']['warnings'],self.warnings.return_value)
        self.assertEqual(view['prepared']['upper_body_failure_policy'],service.UPPER_BODY_FAILURE_POLICY)
        self.preview(view);self.assertTrue(self.client.poll()['can_execute'])
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_route_posture_blocker_compiles_explicit_base_only_preview(self):
        proposal=self.route_proposal();original=copy.deepcopy(proposal)
        self.blockers.side_effect=lambda program: ([dict(code='arm_pose',message='未标定肩部姿态')]
                                                   if program['needs_arms'] else [])
        with patch.object(service,'route_range_status',return_value={'action':'continue'}):
            unused,view=self.prepare()
        program=view['program'];full=service.compile_proposal(original,program['reference'])
        self.assertTrue(view['prepared']['eligible']);self.assertTrue(view['prepared']['upper_body_skipped'])
        self.assertFalse(program['needs_arms']);self.assertFalse(program['needs_hands'])
        self.assertIn('仅底盘',program['source']['title']);self.assertNotEqual(full['plan_hash'],program['plan_hash'])
        self.assertEqual([s['target_pose_xyyaw'] for s in program['segments']],
                         [s['target_pose_xyyaw'] for s in full['segments']])
        self.assertEqual(self.client.proposal,original)
        self.assertTrue(any(w['code']=='upper_body_skipped' for w in view['prepared']['warnings']))
        self.preview(view);self.assertTrue(self.client.poll()['can_execute'])
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_route_posture_fallback_does_not_discard_hardware_or_base_faults(self):
        self.route_proposal()
        for hard in ('arm_health','upper_source','base_moving','reference_time','invalid_program'):
            with self.subTest(code=hard):
                self.blockers.side_effect=lambda program: ([dict(code='arm_pose',message='起始姿态')]
                    if program['needs_arms'] else [])+[dict(code=hard,message='真实阻断')]
                with patch.object(service,'route_range_status',return_value={'action':'continue'}):
                    unused,view=self.prepare()
                self.assertFalse(view['prepared']['eligible'])
                self.assertIn(hard,[b['code'] for b in view['blockers']])
                self.preview(view)
                with self.assertRaises(ValueError):self.client.execute()
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_waypoint_route_fallback_keeps_exact_navigation_targets(self):
        ref=self.capture_reference()
        self.proposal=dict(schema_version=1,kind='motion_proposal',
            source=dict(type='route',id='closed_patrol',title='小范围闭合巡游'),
            motion=dict(type='waypoints',points_xy_m=[[.25,0.],[.25,.25],[0.,.25],[0.,0.]],
                heading_policy='face_next_segment',speed_m_s=.25,upper_body_cue='gentle_wave',
                reference_odom_identity=ref['odometry_identity'],reference_pose_xyyaw=ref['base_pose_xyyaw']))
        self.client.select(self.proposal)
        self.blockers.side_effect=lambda program: ([dict(code='native_elbow_limit',message='目标无余量')]
                                                   if program['needs_arms'] else [])
        with patch.object(service,'route_range_status',return_value={'action':'continue'}):
            unused,view=self.prepare()
        program=view['program'];original=service.compile_proposal(self.proposal,program['reference'])
        self.assertTrue(view['prepared']['eligible']);self.assertFalse(program['needs_arms'])
        self.assertFalse(program['needs_hands']);self.assertEqual(len(program['segments']),7)
        for before,after in zip(original['segments'],program['segments']):
            for field in ('base_type','start_pose_xyyaw','target_pose_xyyaw','speed_limit_m_s'):
                self.assertEqual(before[field],after[field])
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_pure_arm_preset_does_not_become_successful_empty_motion(self):
        self.proposal=preset_proposal(get_preset('greet'));self.client.select(self.proposal)
        self.blockers.return_value=[dict(code='arm_pose',message='起始姿态')]
        unused,view=self.prepare()
        self.assertFalse(view['prepared']['eligible']);self.assertTrue(view['program']['needs_arms'])
        self.assertFalse(view['prepared']['upper_body_skipped'])
        self.assertEqual(view['prepared']['upper_body_failure_policy'],'stop_all')
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_degraded_result_summary_keeps_warning_and_completion_distinctions(self):
        result=dict(completed=True,base_completed=True,upper_body_completed=False,
            upper_body_skipped=True,upper_body_failure_policy=service.UPPER_BODY_FAILURE_POLICY,
            warnings=[dict(code='upper_body_skipped',message='x'*900)]*100,segments=[{},{}])
        summary=service.execution_summary(result)
        self.assertTrue(summary['base_completed']);self.assertFalse(summary['upper_body_completed'])
        self.assertTrue(summary['upper_body_skipped']);self.assertEqual(len(summary['warnings']),20)
        self.assertEqual(len(summary['warnings'][0]['message']),600)

    def test_manual_a_preview_preserves_manual_control_and_requires_b_before_execute(self):
        self.manual_armed=True;self.gate_tick();state=self.server_tick()
        self.assertTrue(state['can_prepare']);self.assertFalse(state['can_execute'])
        request,view=self.prepare();self.preview(view)
        self.assertTrue(self.read('input')['manual_armed'])
        self.assertTrue(self.client.poll()['preview_checked'])
        self.assertIn('执行前按 B',self.client.view()['reason'])
        self.assertFalse(self.client.view()['can_execute'])
        with self.assertRaises(ValueError):self.client.execute()
        self.start_check.assert_not_called();self.assertEqual(self.executions,[])
        prepared=copy.deepcopy(view['prepared'])
        # Even a direct execution-file write cannot bypass the separate Gate.
        forged=dict(request,request_id=str(uuid.uuid4()),action='execute',preview_checked=True,
            ticket_id=prepared['ticket_id'],plan_hash=prepared['plan_hash'],monotonic_s=self.now)
        service.ipc.write(self.client.path('request'),forged)
        owned,twist=self.gate_tick();self.assertFalse(owned);self.assertEqual(twist,[0.,0.,0.])
        self.server_tick();self.assertEqual(self.executions,[]);self.assertFalse(self.gate.active)
        # Physical-B effect is simulated in F710 input only; preparation stays
        # exactly the same ticket/hash and does not submit a new execute click.
        self.manual_armed=False;self.button_b=True;self.gate_tick();self.server_tick()
        self.button_b=False;self.gate_tick();self.server_tick()
        ready=self.client.poll();self.assertTrue(ready['can_execute'])
        self.assertEqual(ready['prepared'],prepared);self.assertEqual(self.executions,[])
        execution=self.client.execute();self.gate_tick();self.server_tick();self.finish_ack()
        self.assertEqual(execution['plan_hash'],prepared['plan_hash'])
        self.assertEqual(execution['ticket_id'],prepared['ticket_id'])
        self.assertEqual(len(self.executions),1);self.assert_no_hardware()

    def test_manual_a_server_preparation_rejects_nonzero_and_unknown_or_busy_state(self):
        self.manual_armed=True;self.gate_tick();self.server_tick()
        original=self.read('input')
        for key,value in [('sent_twist',[0.,.01,0.]),('neutral',False),('ready',False),
                          ('other_control_busy',True),('arm_resident_owner','resident'),
                          ('active',True),('awaiting_terminal',True),('execution_enabled',True),
                          ('manual_armed',None),('manual_armed',1)]:
            with self.subTest(key=key,value=value):
                record=dict(original,**{key:value});service.ipc.write(self.client.path('input'),record)
                request=dict(schema_version=1,kind='gui_motion_plan_v1',boot_id=self.boot,
                    session_id=self.server.endpoint.session_id,ui_owner_id=self.client.owner_id,
                    request_id=str(uuid.uuid4()),monotonic_s=self.now,action='prepare',proposal=self.proposal)
                with self.assertRaises(RuntimeError):self.server.prepare(request,self.now)
        self.capture.assert_not_called();self.assert_no_hardware()

    def test_prepare_checks_clock_after_reads_but_rejects_future_and_stale_records(self):
        request=self.client.prepare();checked_read=service.read_optional
        for bad_name,offset in [(None,0.),('input',.01),('input',-.26),
                                ('heartbeat',.01),('heartbeat',-.51)]:
            with self.subTest(record=bad_name,offset=offset):
                tick_now=self.now;captures=self.capture.call_count;read_times={}
                def concurrent_read(path):
                    record=checked_read(path)
                    for name in ('input','heartbeat'):
                        if Path(path)==self.client.path(name):
                            self.advance();read_times[name]=self.now
                            return dict(record,monotonic_s=self.now+(offset if name==bad_name else 0.))
                    return record
                with patch.object(service,'read_optional',side_effect=concurrent_read):
                    if bad_name is None:
                        self.server.prepare(request,tick_now)
                        self.assertEqual(self.capture.call_count,captures+1)
                        self.assertGreater(read_times['input'],tick_now)
                        self.assertGreater(read_times['heartbeat'],read_times['input'])
                    else:
                        with self.assertRaises(RuntimeError):self.server.prepare(request,tick_now)
                        self.assertEqual(self.capture.call_count,captures)
        self.start_check.assert_not_called();self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_execution_terminal_ack_then_next_ticket_same_session(self):
        first,view=self.authorize();state=self.server_tick()
        self.assertEqual(state['phase'],'finished');self.assertTrue(state['stop_confirmed'])
        self.assertTrue(self.server.terminal_pending);self.assertEqual(len(self.executions),1)
        self.assertEqual(self.start_check.call_count,1)
        idle=self.finish_ack();self.assertTrue(idle['can_prepare']);self.assertFalse(idle['can_execute'])
        self.assertTrue(idle['last_execution']['result']['f710_terminal_ack'])
        second,unused=self.authorize();self.assertEqual(first['session_id'],second['session_id'])
        self.assertNotEqual(first['ticket_id'],second['ticket_id']);self.server_tick();self.finish_ack()
        self.assertEqual(len(self.executions),2);self.assert_no_hardware()

    def test_duplicate_click_or_new_click_on_consumed_ticket_cannot_repeat(self):
        original,view=self.authorize();self.server_tick();self.finish_ack()
        for request_id in (original['request_id'],str(uuid.uuid4())):
            self.advance();retry=dict(original,request_id=request_id,monotonic_s=self.now)
            service.ipc.write(self.client.path('request'),retry)
            self.gate_tick();self.server_tick()
        self.assertEqual(len(self.executions),1);self.assertFalse(self.gate.active)
        self.assert_no_hardware()

    def test_expired_ticket_never_enters_executor(self):
        unused,view=self.prepare();self.preview(view)
        self.advance(service.TICKET_SECONDS+1);self.gate_tick();self.server_tick()
        self.assertFalse(self.client.poll()['can_execute'])
        request=dict(schema_version=1,kind='gui_motion_plan_v1',boot_id=self.boot,
            session_id=self.server.endpoint.session_id,ui_owner_id=self.client.owner_id,
            request_id=str(uuid.uuid4()),monotonic_s=self.now,action='execute',preview_checked=True,
            ticket_id=view['prepared']['ticket_id'],plan_hash=view['prepared']['plan_hash'])
        service.ipc.write(self.client.path('request'),request);self.gate_tick();self.server_tick()
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_preparation_blocker_is_visible_and_gate_rejects(self):
        self.blockers.return_value=[{'code':'test_blocker','message':'fake unavailable hand'}]
        unused,view=self.prepare();self.assertFalse(view['prepared']['eligible'])
        self.assertEqual(view['blockers'][0]['code'],'test_blocker');self.preview(view)
        with self.assertRaises(ValueError):self.client.execute()
        self.assertFalse(self.gate.active);self.assertEqual(self.executions,[])

    def test_skip_policy_is_pinned_visible_and_does_not_auto_execute(self):
        self.range_policy.return_value=self.server.range_policy='skip_invalid'
        result={'action':'continue','reason':'range_feedback_skipped',
                'invalid_channels':['front','right','left'],'valid_channels':['rear'],'degraded':True}
        with patch.object(service,'route_range_status',return_value=result) as ranges:
            unused,view=self.prepare()
        self.assertEqual(ranges.call_args.kwargs['range_policy'],'skip_invalid')
        self.assertEqual(view['prepared']['range_policy'],'skip_invalid')
        self.assertEqual(view['state']['range_policy'],'skip_invalid')
        self.assertEqual(view['prepared']['range_status'],result)
        self.assertTrue(view['prepared']['eligible'])
        self.assertFalse(view['can_execute'])  # Local preview still required.
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_policy_changed_after_startup_requires_reload_before_prepare(self):
        self.range_policy.return_value='skip_invalid'
        request=self.client.prepare();state=self.server_tick();self.gate_tick();view=self.client.poll()
        self.assertIsNone(state['prepared']);self.assertFalse(view['can_execute'])
        self.assertIn('测距策略已更改',view['prepare_error'])
        self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_prepare_exception_is_correlated_visible_and_next_prepare_can_recover(self):
        self.capture.side_effect=ValueError('test native feedback unavailable')
        request=self.client.prepare();state=self.server_tick();self.gate_tick();view=self.client.poll()
        self.assertIsNone(state['prepared']);self.assertEqual(state['prepare_error']['prepare_request_id'],request['request_id'])
        self.assertEqual(state['prepare_error']['ui_owner_id'],self.client.owner_id)
        self.assertIn('test native feedback unavailable',view['reason']);self.assertFalse(view['can_execute'])
        self.assertTrue(view['can_prepare']);self.assertEqual(self.executions,[])
        self.capture.side_effect=self.capture_reference
        unused,view=self.prepare();self.assertIsNone(view['prepare_error']);self.assertIsNotNone(view['program'])
        self.assert_no_hardware()

    def test_stop_before_backend_acceptance_never_reaches_start_check(self):
        request,unused=self.authorize();stop=self.client.stop();self.assertEqual(stop['target_request_id'],request['request_id'])
        self.gate_tick();self.assertFalse(self.gate.active);self.assertTrue(self.gate.busy)
        state=self.server_tick();self.assertEqual(state['phase'],'aborted')
        self.start_check.assert_not_called();self.finish_ack();self.assert_no_hardware()

    def test_accepted_input_takes_priority_over_later_prepare_file(self):
        request,view=self.authorize()
        overwrite=dict(request,request_id=str(uuid.uuid4()),action='prepare',proposal=preset_proposal(get_preset('greet')),monotonic_s=self.now)
        service.ipc.write(self.client.path('request'),overwrite)
        self.server_tick()
        self.assertEqual(self.executions[0][2],view['prepared']['plan_hash'])
        self.assertEqual(self.capture.call_count,1);self.assert_no_hardware()

    def test_unconfirmed_stop_latches_and_never_acknowledges_terminal(self):
        self.stop_proof=False;self.authorize();state=self.server_tick()
        self.assertTrue(self.server.fault);self.assertEqual(state['stage'],'fault_latched')
        self.assertFalse(state['stop_confirmed']);self.gate_tick();self.assertTrue(self.gate.busy)
        self.server_tick();self.assertFalse(self.client.poll()['can_prepare']);self.assert_no_hardware()

    def test_missing_terminal_ack_latches_after_three_seconds(self):
        self.authorize();self.server_tick();self.assertTrue(self.server.terminal_pending)
        self.advance(3.01);state=self.server_tick()
        self.assertTrue(self.server.fault);self.assertFalse(state['stop_confirmed'])
        self.assertFalse(state['can_prepare']);self.assert_no_hardware()

    def test_restart_with_unfinished_gate_preserves_identity_and_withholds_stop(self):
        request,view=self.authorize()
        replacement=service.MotionPlanServer(self.coord,self.logs,run_dir=self.root,clock=lambda:self.now)
        self.assertTrue(replacement.fault);self.assertEqual(replacement.endpoint.session_id,request['session_id'])
        self.assertEqual(replacement.endpoint.ticket_id,request['ticket_id']);replacement.tick()
        state=self.read('state');self.assertFalse(state['stop_confirmed']);self.assertEqual(state['request_id'],request['request_id'])
        self.gate_tick();self.assertTrue(self.gate.busy);self.assertEqual(self.executions,[]);self.assert_no_hardware()

    def test_driver_hash_change_is_rejected_by_real_run_before_start_check_or_hardware(self):
        request,view=self.authorize();self.driver.return_value='e'*64
        execution=service.PlanExecution(self.server,view['program'],self.read('input'))
        with patch.object(execution,'cleanup',side_effect=lambda locks:execution.result.update(stop_confirmed=True)):
            result=self.real_run(execution)
        self.assertFalse(result['completed']);self.assertIn('configuration',result['error'].lower())
        self.start_check.assert_not_called();self.assert_no_hardware()

    def test_changed_start_is_rejected_by_real_run_before_opening_hardware(self):
        request,view=self.authorize();self.start_check.side_effect=ValueError('test start pose moved')
        execution=service.PlanExecution(self.server,view['program'],self.read('input'))
        with patch.object(execution,'cleanup',side_effect=lambda locks:execution.result.update(stop_confirmed=True)):
            result=self.real_run(execution)
        self.assertFalse(result['completed']);self.assertEqual(result['error'],'test start pose moved')
        self.start_check.assert_called_once();self.assert_no_hardware()


if __name__=='__main__':unittest.main()
