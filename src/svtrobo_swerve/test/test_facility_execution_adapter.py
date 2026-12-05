"""Concrete protocol adapter tested only with an in-memory fake client.

No real client is instantiated; no IPC, device, service, native model or network
is opened. Programs are compiled and sampled using the production pure helpers.
"""
import copy
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
sys.path.insert(0, str(ROOT/'src/svtrobo_swerve/teleop/f710'))
from facility_execution import load_profile, make_lab_plan, make_alignment, build_execution_task
from facility_execution_adapter import FacilityExecutionAdapter
from facility_execution_runner import FacilityExecutionRunner
from motion_program import compile_proposal, program_hash
from f710_motion_plan import MotionPlanGate


def reference():
    positions = {f'can{bus}:{joint}': 0. for bus in (0, 1) for joint in range(1, 8)}
    maps = {key: {'joint': key.replace(':', '_'), 'scale': 1.} for key in positions}
    for bus in (0, 1):
        for i in range(2, 6):
            maps[f'can{bus}:hand:{i}'] = {'joint': f'hand{bus}_{i}', 'scale': -.005}
    return dict(boot_id='boot', odometry_identity={'boot_id':'boot','session_id':'odom','calibration_id':'cal'},
        odometry_config={'wheel_perimeter_m':.65,'driver_chassis_radius_m':.08,
                         'wheel_xy_m':[[.173,.173],[.173,-.173],[-.173,.173],[-.173,-.173]],'calibration_id':'cal'},
        base_pose_xyyaw=[0.,0.,0.],native_arm_positions=positions,hands_raw={'can0':[250.]*6,'can1':[250.]*6},
        model_joint_positions={v['joint']:0. for v in maps.values()},native_to_model=maps,
        mapping_sha256='a'*64,captured_monotonic_s=10.)


class FakeClient:
    owner_id = 'fixture-owner'

    def __init__(self, clock):
        self.clock, self.calls = clock, []
        self.counter = 0
        self.pose = [0., 0., 0.]
        self.selected = None
        self.view = dict(connected=True, input_connected=True, can_prepare=True, can_execute=False,
            stop_confirmed=True, preview_checked=False, prepared=None, program=None, reason='idle',
            state=dict(facility_environment_protocol=1, session_id='backend', request_id=None,
                       phase='aborted', stage='idle', monotonic_s=clock()),
            inputs=dict(ready=True, neutral=True, manual_armed=False, joystick_generation=1,
                        operator_stop_monotonic_s=None, reason='idle'))

    def poll(self):
        self.calls.append(('poll',))
        self.view['state']['monotonic_s'] = self.clock()
        return copy.deepcopy(self.view)

    def heartbeat(self, force=False):
        self.calls.append(('heartbeat', force))
        return True

    def select(self, proposal):
        self.calls.append(('select',))
        self.selected = copy.deepcopy(proposal)

    def prepare(self):
        self.calls.append(('prepare',))
        self.counter += 1
        request = dict(action='prepare', session_id='backend', request_id='prepare-'+str(self.counter),
                       monotonic_s=self.clock())
        ref = reference()
        ref['captured_monotonic_s'] = self.clock()
        ref['base_pose_xyyaw'] = self.pose[:]
        program = compile_proposal(self.selected, ref)
        self.view.update(prepared=dict(prepare_request_id=request['request_id'], ui_owner_id=self.owner_id,
            eligible=True,ticket_id='ticket-'+str(self.counter),plan_hash=program['plan_hash'],program=program),
            program=program,preview_checked=False,can_execute=False)
        return request

    def mark_preview_checked(self, digest, expected_key):
        prepared = self.view['prepared']
        if expected_key != ('backend', prepared['ticket_id'], prepared['plan_hash']) or digest != prepared['plan_hash']:
            raise ValueError('Prepared key changed')
        self.calls.append(('mark', expected_key))
        self.view.update(preview_checked=True,can_execute=True)

    def execute(self):
        self.calls.append(('execute',))
        prepared = self.view['prepared']
        request = dict(action='execute', session_id='backend', request_id='execute-'+str(self.counter),
                       monotonic_s=self.clock(), ticket_id=prepared['ticket_id'], plan_hash=prepared['plan_hash'])
        self.view['state'].update(request, phase='running', stage='base_motion')
        self.view.update(stop_confirmed=False, can_execute=False)
        self.last_execution_request = copy.deepcopy(request)
        return request

    def stop(self, own_only=False):
        self.calls.append(('stop', own_only))
        return {'requested': True}

    def terminal(self, *, completed=True, error=None):
        history = dict(self.last_execution_request,phase='finished' if completed else 'aborted',
                       result=dict(completed=completed,error=error),stop_confirmed=True,
                       finished_monotonic_s=self.clock())
        self.view['state'].update(last_execution=history,phase=history['phase'],stage='idle')
        self.view.update(stop_confirmed=True,can_execute=False)


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.client = FakeClient(lambda:self.now)
        self.profile = load_profile('lab', {'gesture_enabled': False})
        self.plan = make_lab_plan(self.profile)
        self.alignment = make_alignment(self.profile,self.plan['start_pose_xyyaw'],self.observation(),
            operator_confirmed=True,boundary_confirmed=True,now_ns=int(self.now*1e9))
        self.task = build_execution_task(self.plan,self.profile,self.alignment)
        self.adapter = FacilityExecutionAdapter(self.client,self.task,self.alignment,clock=lambda:self.now)
        self.operation = self.task['operations'][0]
        self.binding = dict(task_hash=self.task['task_hash'],alignment_hash=self.alignment['alignment_hash'],
                            profile_id='lab',operation_id=self.operation['id'],run_id='run-1')

    def observation(self, **changes):
        result = dict(valid=True, pose_xyyaw=[0.,0.,0.], captured_monotonic_s=self.now-.000001,
            odometry_identity=dict(boot_id='boot',session_id='odom',calibration_id='cal'),
            stationary=True,ranges_available=True,range_channels={})
        result.update(changes)
        return result

    def prepared(self):
        self.adapter.begin_task(self.binding,self.observation())
        receipt = self.adapter.prepare(0,self.operation,self.observation(),self.binding)
        feedback = self.adapter.poll(receipt,self.binding)
        self.assertEqual(feedback['phase'],'ready')
        return receipt, feedback

    def executed(self):
        receipt, prepared = self.prepared()
        proof = self.adapter.preview_validator(self.task,self.operation,prepared,self.binding)
        self.assertTrue(proof['passed']);self.assertGreater(proof['sample_count'],0)
        self.assertFalse(proof['dynamics_validated'])
        return self.adapter.execute(prepared,self.binding), prepared

    def test_constructor_and_review_are_read_only_and_capability_only_polls(self):
        self.assertEqual(self.client.calls,[])
        report = self.adapter.review_fn(self.task,self.alignment,self.observation())
        self.assertTrue(report['passed']);self.assertEqual(self.client.calls,[])
        self.assertTrue(self.adapter.capability()['available'])
        self.assertEqual(self.client.calls,[('poll',)])
        with self.assertRaisesRegex(ValueError,'Explicit task start'):
            self.adapter.prepare(0,self.operation,self.observation(),self.binding)
        self.assertEqual(self.client.calls,[('poll',)])

    def test_older_backend_or_missing_between_stage_stop_protocol_is_not_admitted(self):
        for field in ('facility_environment_protocol','operator_stop_monotonic_s'):
            with self.subTest(field=field):
                container = self.client.view['state' if field=='facility_environment_protocol' else 'inputs']
                original = container.pop(field)
                self.assertFalse(self.adapter.capability()['available'])
                with self.assertRaises(ValueError):self.adapter.begin_task(self.binding,self.observation())
                container[field] = original
        self.assertTrue(all(call[0]=='poll' for call in self.client.calls))

    def test_actual_program_is_compiled_and_sampled_before_exact_ticket_execution(self):
        receipt,prepared = self.prepared()
        self.assertEqual(self.client.selected['environment_context'],self.adapter.environment)
        with self.assertRaisesRegex(ValueError,'has not passed preview'):
            self.adapter.execute(prepared,self.binding)
        proof=self.adapter.preview_validator(self.task,self.operation,prepared,self.binding)
        self.assertEqual(proof['plan_hash'],program_hash(prepared['program']))
        self.assertEqual([call[0] for call in self.client.calls].count('mark'),1)
        executed=self.adapter.execute(prepared,self.binding)
        self.assertNotEqual(receipt['request_id'],executed['request_id'])
        self.assertEqual(executed['plan_hash'],prepared['plan_hash'])
        with self.assertRaises(ValueError):self.adapter.execute(prepared,self.binding)
        self.assertEqual([call[0] for call in self.client.calls].count('execute'),1)

    def test_preview_rejects_changed_program_or_environment_without_marking(self):
        receipt,prepared=self.prepared()
        prepared['program']['reference']['environment_context']['boundary_xy_m'][0]-=.1
        prepared['program']['plan_hash']=program_hash(prepared['program'])
        prepared['plan_hash']=prepared['program']['plan_hash']
        with self.assertRaises(ValueError):
            self.adapter.preview_validator(self.task,self.operation,prepared,self.binding)
        self.assertFalse(any(call[0] in ('mark','execute') for call in self.client.calls))

    def test_changed_ticket_after_preview_never_executes(self):
        receipt,prepared=self.prepared()
        self.adapter.preview_validator(self.task,self.operation,prepared,self.binding)
        self.client.view['prepared']['ticket_id']='foreign'
        with self.assertRaisesRegex(ValueError,'ticket changed'):
            self.adapter.execute(prepared,self.binding)
        self.assertFalse(any(call[0]=='execute' for call in self.client.calls))

    def test_preparation_rejection_uses_the_identity_bearing_backend_error(self):
        receipt,prepared=self.prepared()
        self.client.view['prepared']=None;self.client.view['program']=None
        self.client.view['prepare_error']='Measured start changed'
        self.client.view['state']['prepare_error']=dict(prepare_request_id=receipt['request_id'],
            ui_owner_id=self.client.owner_id,message='Measured start changed')
        feedback=self.adapter.poll(receipt,self.binding)
        self.assertEqual(feedback['phase'],'failed');self.assertIn('start changed',feedback['reason'])
        self.client.view['state']['prepare_error']['ui_owner_id']='foreign'
        self.assertEqual(self.adapter.poll(receipt,self.binding)['phase'],'preparing')

    def test_completion_uses_only_exact_terminal_record_and_unchanged_finish_time(self):
        receipt,prepared=self.executed();self.now+=1;self.client.terminal()
        first=self.adapter.poll(receipt,self.binding)
        self.assertEqual(first['phase'],'completed');self.assertTrue(first['stop_confirmed'])
        self.now+=.2;again=self.adapter.poll(receipt,self.binding)
        self.assertEqual(first['finished_monotonic_s'],again['finished_monotonic_s'])
        self.assertNotEqual(first['monotonic_s'],again['monotonic_s'])
        self.client.view['state']['last_execution']['request_id']='foreign'
        self.assertNotEqual(self.adapter.poll(receipt,self.binding)['phase'],'completed')

    def test_failure_recovery_and_session_change_never_become_success(self):
        receipt,prepared=self.executed()
        self.client.view['state']['stage']='local_recovery_moving'
        self.assertEqual(self.adapter.poll(receipt,self.binding)['phase'],'recovering')
        self.client.view['state']['stage']='obstacle_paused'
        self.assertEqual(self.adapter.poll(receipt,self.binding)['phase'],'paused')
        self.now+=.1;self.client.terminal(completed=False,error='wheel_feedback_stale')
        failed=self.adapter.poll(receipt,self.binding)
        self.assertEqual(failed['phase'],'failed');self.assertFalse(failed['completed'])
        self.client.view['state']['session_id']='restarted'
        self.assertEqual(self.adapter.poll(receipt,self.binding)['phase'],'unknown')
        self.assertTrue(self.adapter.manual_cancel_requested())

    def test_b_cancels_the_whole_task_even_during_local_dwell(self):
        runner=FacilityExecutionRunner(self.task,self.alignment,self.adapter,
            review_fn=self.adapter.review_fn,preview_validator=self.adapter.preview_validator,clock=lambda:self.now)
        runner.review(self.observation());runner.start(self.observation())
        # Skip no motor request: exercise local stage cancellation through real
        # task metadata and the persisted gamepad stop epoch.
        runner.index=next(i for i,op in enumerate(self.task['operations']) if op['kind']=='dwell')
        runner.tick(self.observation());self.assertEqual(runner.state,'dwelling')
        self.now+=.1;self.client.view['inputs']['operator_stop_monotonic_s']=self.now
        runner.tick(self.observation());self.assertEqual(runner.state,'cancelled')
        self.assertFalse(any(call[0] in ('prepare','execute') for call in self.client.calls))

    def test_previous_b_reason_is_not_replayed_as_a_new_stop_after_explicit_start(self):
        self.client.view['inputs'].update(operator_stop_monotonic_s=9.,reason='button_b')
        self.adapter.begin_task(self.binding,self.observation())
        self.assertFalse(self.adapter.manual_cancel_requested())
        self.now+=.1;self.client.view['inputs']['operator_stop_monotonic_s']=self.now
        self.assertTrue(self.adapter.manual_cancel_requested())

    def test_capture_is_availability_summary_not_fake_image_or_animal_analysis(self):
        self.adapter.begin_task(self.binding,self.observation())
        self.adapter.snapshot_reader=lambda:{'modalities':{'thermal':dict(valid=True,fresh=True,
            source_stamp_ns=int(self.now*1e9),data={'temperature':{'available':True,'min_c':21.,'max_c':31.,'center_c':25.}})}}
        captured=self.adapter.capture(self.operation,self.observation(),self.binding)
        self.assertTrue(captured['sources']['thermal']['available'])
        self.assertFalse(captured['sources']['rgb']['available'])
        self.assertFalse(captured['animal_assessment_performed']);self.assertFalse(captured['image_frames_saved'])
        self.assertEqual(captured['sources']['thermal']['temperature_deg_c']['max_c'],31.)
        self.assertTrue(all(call[0]=='poll' for call in self.client.calls))

    def test_stop_targets_only_the_clients_owned_execution(self):
        receipt,unused=self.executed()
        self.adapter.stop(receipt,self.binding)
        self.assertEqual(self.client.calls[-1],('stop',True))

    def test_idle_b_timestamp_persists_in_real_pure_gate_feedback(self):
        gate=MotionPlanGate('boot',0.)
        gate.step(now=1.,ready=True,generation=1,manual_armed=False,neutral=True,b=True)
        gate.step(now=1.1,ready=True,generation=1,manual_armed=False,neutral=True,b=False)
        row=gate.input_record(1.1,manual_armed=False,neutral=True,ready=True,sent_twist=[0.,0.,0.])
        self.assertEqual(row['operator_stop_monotonic_s'],1.)
        self.assertFalse(row['active']);self.assertFalse(row['awaiting_terminal'])

    def test_whole_lab_task_completes_via_real_core_compiler_runner_and_fake_feedback(self):
        profile=load_profile('lab',{'gesture_enabled':True})
        plan=make_lab_plan(profile)
        alignment=make_alignment(profile,plan['start_pose_xyyaw'],self.observation(),
            operator_confirmed=True,boundary_confirmed=True,now_ns=int(self.now*1e9))
        task=build_execution_task(plan,profile,alignment)
        adapter=FacilityExecutionAdapter(self.client,task,alignment,snapshot_reader=lambda:{},clock=lambda:self.now)
        runner=FacilityExecutionRunner(task,alignment,adapter,
            review_fn=adapter.review_fn,preview_validator=adapter.preview_validator,clock=lambda:self.now)
        runner.review(self.observation());runner.start(self.observation())
        seen=set()
        for _ in range(1200):
            self.now=round(self.now+.1,8)
            if runner.state=='running':
                receipt=runner.status()['current_receipt']
                if receipt['request_id'] not in seen:
                    seen.add(receipt['request_id'])
                    self.client.pose=self.client.view['program']['segments'][-1]['target_pose_xyyaw'][:]
                    self.client.terminal()
            # Deliberately no camera data; range drop occurs only while at the
            # capture checkpoint, never during navigation. Lab records the
            # missing capture and continues instead of inventing sensor data.
            capture_stage=(runner.operation or {}).get('kind')=='capture'
            runner.tick(self.observation(pose_xyyaw=self.client.pose[:],ranges_available=not capture_stage))
            if runner.state in ('completed','needs_replan','cancelled','requires_intervention'):
                break
        self.assertEqual(runner.state,'completed',runner.reason)
        self.assertEqual(len(runner.completed_operations),len(task['operations']))
        self.assertTrue({'navigate','aim','gesture','dwell','capture'}<=set(op['kind'] for op in task['operations']))
        captures=[op for op in runner.completed_operations if op['kind']=='capture']
        self.assertTrue(captures);self.assertTrue(all(op['outcome']=='unavailable' for op in captures))
        self.assertGreater(len(seen),3)
        self.assertEqual(sum(call[0]=='execute' for call in self.client.calls),len(seen))
        self.assertEqual(self.client.pose[:2],[0.,0.])
        self.assertFalse(any(call[0]=='stop' for call in self.client.calls))


if __name__=='__main__':
    unittest.main()
