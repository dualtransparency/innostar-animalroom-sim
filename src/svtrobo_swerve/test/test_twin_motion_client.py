"""Real compiled artifacts and temporary IPC, with no robot or GUI runtime."""
import copy
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import twin_motion_client as client_module
from twin_trial_client import atomic_document,read_document
from motion_program import compile_proposal,program_hash,preview_program
from twin_dashboard import preset_proposal,waypoint_proposal,inspect_compiled_preview
from twin_presets import PRESETS,ROUTES,get_preset,make_route_waypoints


def reference():
    positions={f'can{bus}:{joint}':0. for bus in (0,1) for joint in range(1,8)}
    maps={key:{'joint':key.replace(':','_'),'scale':1.} for key in positions}
    for bus in (0,1):
        for i in range(2,6):maps[f'can{bus}:hand:{i}']={'joint':f'hand{bus}_{i}','scale':-.005}
    return dict(boot_id='boot',odometry_identity={'boot_id':'boot','session_id':'odom','calibration_id':'cal'},
        odometry_config={'wheel_perimeter_m':.65,'driver_chassis_radius_m':.08,'wheel_xy_m':[[.173,.173],[.173,-.173],[-.173,.173],[-.173,-.173]],'calibration_id':'cal'},
        base_pose_xyyaw=[0.,0.,0.],native_arm_positions=positions,hands_raw={'can0':[250.]*6,'can1':[250.]*6},
        model_joint_positions={v['joint']:0. for v in maps.values()},native_to_model=maps,
        mapping_sha256='a'*64,captured_monotonic_s=10.)


class MotionClientTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.now=10.
        self.client=client_module.MotionPlanClient(self.temp.name,boot_id='boot',owner_id='ui',clock=lambda:self.now)
        self.state=dict(schema_version=1,kind=client_module.KIND,boot_id='boot',session_id='backend',monotonic_s=self.now,
            phase='aborted',stage='idle',can_prepare=True,can_execute=False,stop_confirmed=True,request_id=None)
        self.inputs=dict(schema_version=1,kind=client_module.INPUT_KIND,boot_id='boot',session_id='backend',monotonic_s=self.now,
            ready=True,neutral=True,manual_armed=False,active=False,awaiting_terminal=False,execution_enabled=False,arm_resident_owner=None,other_control_busy=False,sent_twist=[0.,0.,0.])
        self.publish();self.client.heartbeat();self.proposal=preset_proposal(get_preset('forward_20cm'));self.client.select(self.proposal)

    def publish(self):
        self.state['monotonic_s']=self.inputs['monotonic_s']=self.now
        atomic_document(self.client.path('state'),self.state);atomic_document(self.client.path('input'),self.inputs)

    def mark(self,plan_hash):
        self.client.mark_preview_checked(plan_hash,expected_key=('backend',self.state['prepared']['ticket_id'],plan_hash))

    def prepare(self,ticket='ticket-a'):
        request=self.client.prepare();program=compile_proposal(self.proposal,reference())
        self.state.update(stage='ready',can_execute=True,prepared=dict(ticket_id=ticket,plan_hash=program['plan_hash'],program=program,
            eligible=True,blockers=[],expires_monotonic_s=50.,prepare_request_id=request['request_id'],ui_owner_id='ui'))
        self.publish();return self.client.poll(),program

    def test_prepare_readonly_then_preview_then_exact_hash_execute_once(self):
        view,program=self.prepare();self.assertFalse(view['can_execute'])
        self.assertEqual(self.client.submitted[0]['action'],'prepare')
        inspect_compiled_preview(program,preview_program,set(reference()['model_joint_positions']))
        self.mark(program['plan_hash']);self.assertTrue(self.client.view()['can_execute'])
        request=self.client.execute()
        self.assertEqual(request['action'],'execute');self.assertTrue(request['preview_checked'])
        self.assertEqual(request['plan_hash'],program['plan_hash']);self.assertNotIn('program',request)
        before=self.client.path('request').read_bytes()
        with self.assertRaises(ValueError):self.client.execute()
        self.assertEqual(before,self.client.path('request').read_bytes())

    def test_manual_a_allows_stationary_preview_but_never_execute(self):
        self.inputs['manual_armed']=True;self.publish()
        self.assertTrue(self.client.poll()['can_prepare'])
        self.assertIn('执行前按 B',self.client.view()['reason'])
        view,program=self.prepare();self.mark(program['plan_hash'])
        view=self.client.poll();self.assertTrue(view['preview_checked'])
        self.assertTrue(view['can_prepare']);self.assertFalse(view['can_execute'])
        with self.assertRaisesRegex(ValueError,'执行前按 B'):self.client.execute()
        self.assertEqual([r['action'] for r in self.client.submitted],['prepare'])
        ticket=view['prepared']['ticket_id'];digest=program['plan_hash']
        self.inputs['manual_armed']=False;self.publish()
        self.assertTrue(self.client.poll()['can_execute'])
        executed=self.client.execute()
        self.assertEqual((executed['ticket_id'],executed['plan_hash']),(ticket,digest))

    def test_manual_a_preview_still_rejects_moving_unknown_or_occupied_inputs(self):
        self.inputs['manual_armed']=True
        for key,value in [('neutral',False),('ready',False),('sent_twist',[.01,0.,0.]),
                          ('other_control_busy',True),('arm_resident_owner','holding'),
                          ('active',True),('awaiting_terminal',True),('execution_enabled',True),
                          ('manual_armed',None),('manual_armed',1)]:
            with self.subTest(key=key,value=value):
                previous=copy.deepcopy(self.inputs);self.inputs[key]=value;self.publish()
                view=self.client.poll();self.assertFalse(view['can_prepare']);self.assertFalse(view['can_execute'])
                self.inputs=previous

    def test_new_ticket_in_same_backend_session_executes_after_previous_finished(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        self.state.update(stage='idle',can_execute=False,request_id=first['request_id']);self.inputs['request_id']=first['request_id'];self.state.pop('prepared');self.publish()
        unused,program=self.prepare('ticket-b');self.mark(program['plan_hash']);second=self.client.execute()
        self.assertEqual(first['session_id'],second['session_id']);self.assertNotEqual(first['ticket_id'],second['ticket_id'])

    def test_completed_patrol_large_history_does_not_disconnect_next_prepare(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        self.state.update(stage='idle',can_execute=False,request_id=None,prepared=None,
            last_execution=dict(request_id=first['request_id'],phase='finished',stop_confirmed=True,
                result=dict(completed=True,segments=[{'feedback':'x'*4100} for _ in range(23)])))
        self.inputs['request_id']=first['request_id'];self.publish();self.client.heartbeat(force=True)
        self.assertGreater(self.client.path('state').stat().st_size,64*1024)
        self.assertTrue(self.client.poll()['can_prepare'])
        changed=preset_proposal(get_preset('greet'));self.client.select(changed)
        request=self.client.prepare()
        self.assertEqual(request['proposal'],changed)
        self.assertEqual([r['action'] for r in self.client.submitted],['prepare','execute','prepare'])

    def test_motion_status_size_and_parse_failures_are_visible_and_never_ready(self):
        path=self.client.path('state')
        for raw in ('{}'+' '*(client_module.MAX_MOTION_DOCUMENT_BYTES+1),'{"monotonic_s": NaN}', '[]'):
            path.write_text(raw);view=self.client.poll()
            self.assertFalse(view['connected']);self.assertFalse(view['can_prepare']);self.assertFalse(view['can_execute'])
            self.assertIn('读取失败',view['reason'])
        self.publish();self.assertTrue(self.client.poll()['can_prepare'])

    def test_missed_terminal_retires_old_stop_target_and_allows_new_prepare(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        self.state.update(stage='idle',request_id=None,prepared=None,can_execute=False,
            last_execution=dict(session_id='backend',request_id=first['request_id'],phase='aborted',
                stop_confirmed=True,result={'error':'arms stopped: Speed: can0:1'}))
        self.inputs['request_id']=first['request_id'];self.publish()
        view=self.client.poll()
        self.assertTrue(view['stop_confirmed']);self.assertTrue(view['can_prepare'])
        self.assertFalse(view['can_stop']);self.assertIsNone(view['pending_request_id'])
        before=self.client.path('request').read_bytes();self.assertIsNone(self.client.stop())
        self.assertEqual(before,self.client.path('request').read_bytes())
        unused,program=self.prepare('next-ticket');self.mark(program['plan_hash']);second=self.client.execute()
        view=self.client.poll();self.assertFalse(view['stop_confirmed']);self.assertTrue(view['can_stop'])
        self.assertEqual(view['pending_request_id'],second['request_id'])
        self.assertEqual(self.client.stop()['target_request_id'],second['request_id'])

    def test_retired_owned_request_does_not_stop_a_foreign_new_execution_on_close(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        self.state.update(request_id=first['request_id'],stage='terminal');self.inputs['request_id']=first['request_id'];self.publish()
        self.assertTrue(self.client.poll()['stop_confirmed'])
        self.state.update(phase='running',stage='running',stop_confirmed=False,request_id='foreign')
        self.inputs.update(active=True,execution_enabled=True,request_id='foreign');self.publish()
        view=self.client.poll();self.assertTrue(view['can_stop']);self.assertIsNone(view['pending_request_id'])
        before=self.client.path('request').read_bytes();self.client.close()
        self.assertEqual(before,self.client.path('request').read_bytes())

    def test_stale_or_mismatched_terminal_does_not_resolve_pending_stop(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        last=dict(session_id='backend',request_id=first['request_id'],phase='aborted',stop_confirmed=True)
        for change in ({'session_id':'foreign'},{'request_id':'foreign'},{'stop_confirmed':False}):
            self.state['last_execution']=dict(last,**change);self.publish()
            view=self.client.poll();self.assertFalse(view['stop_confirmed']);self.assertTrue(view['can_stop'])
            self.assertEqual(view['pending_request_id'],first['request_id'])
        self.state['last_execution']=last;self.publish();self.now+=.3
        view=self.client.poll();self.assertFalse(view['stop_confirmed']);self.assertTrue(view['can_stop'])
        self.assertEqual(self.client.stop()['target_request_id'],first['request_id'])

    def test_expired_unaccepted_execution_retires_only_after_fresh_stopped_feedback(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);self.client.execute()
        self.now+=1.2;self.assertFalse(self.client.poll()['stop_confirmed'])
        self.publish();self.client.heartbeat(force=True)
        view=self.client.poll();self.assertTrue(view['stop_confirmed']);self.assertFalse(view['can_stop'])
        self.assertIsNone(view['pending_request_id']);self.assertTrue(view['can_prepare'])
        self.now+=.3
        self.assertFalse(self.client.poll()['stop_confirmed'])

    def restarted_backend(self,*,age=2.):
        self.now+=age
        self.state.update(session_id='restarted-backend',phase='aborted',stage='idle',
            request_id=None,prepared=None,prepare_error=None,can_prepare=True,
            can_execute=False,stop_confirmed=True)
        self.state.pop('last_execution',None)
        self.inputs.update(session_id='restarted-backend',request_id=None,active=False,
            awaiting_terminal=False,execution_enabled=False,sent_twist=[0.,0.,0.])
        self.publish();self.client.heartbeat(force=True)

    def test_restarted_backend_retires_unacknowledged_click_without_submitting_anything(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        before=self.client.path('request').read_bytes()
        proposal=copy.deepcopy(self.client.proposal);tickets=set(self.client.used_tickets)
        self.restarted_backend()
        view=self.client.poll()
        self.assertTrue(view['can_prepare']);self.assertTrue(view['stop_confirmed'])
        self.assertFalse(view['can_execute']);self.assertFalse(view['awaiting_submission_ack'])
        self.assertFalse(view['can_stop']);self.assertIsNone(view['pending_request_id'])
        self.assertIsNone(view['program']);self.assertIsNone(view['prepared'])
        self.assertIsNone(self.client.pending_prepare);self.assertIsNone(self.client.preview_key)
        self.assertFalse(self.client.last_execution_acknowledged,'A restart must not invent an old acknowledgement')
        self.assertEqual(self.client.last_owned_execution,first)
        self.assertEqual(self.client.proposal,proposal);self.assertEqual(self.client.used_tickets,tickets)
        self.assertEqual(self.client.path('request').read_bytes(),before)
        self.assertEqual([r['action'] for r in self.client.submitted],['prepare','execute'])
        with self.assertRaises(ValueError):self.client.execute()
        self.assertIsNone(self.client.stop());self.client.close()
        self.assertEqual(self.client.path('request').read_bytes(),before)

    def test_restarted_backend_also_retires_acknowledged_old_stop_target(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        self.state.update(phase='running',stop_confirmed=False,request_id=first['request_id'])
        self.inputs.update(active=True,awaiting_terminal=True,execution_enabled=True,request_id=first['request_id'])
        self.publish();self.client.poll();self.assertTrue(self.client.last_execution_acknowledged)
        self.restarted_backend()
        view=self.client.poll()
        self.assertTrue(view['can_prepare']);self.assertTrue(view['stop_confirmed'])
        self.assertFalse(view['can_stop']);self.assertIsNone(view['pending_request_id'])
        self.assertIsNone(self.client.program)

    def test_restart_during_prepare_clears_old_pending_and_requires_new_explicit_prepare(self):
        first=self.client.prepare();before=self.client.path('request').read_bytes()
        self.restarted_backend()
        view=self.client.poll()
        self.assertTrue(view['can_prepare']);self.assertFalse(view['can_execute'])
        self.assertIsNone(self.client.pending_prepare)
        self.assertEqual(self.client.path('request').read_bytes(),before)
        request=self.client.prepare()
        self.assertEqual(request['session_id'],'restarted-backend')
        self.assertNotEqual(request['request_id'],first['request_id'])
        self.assertEqual([r['action'] for r in self.client.submitted],['prepare','prepare'])

    def test_restart_does_not_retire_a_click_inside_its_acceptance_window(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        self.restarted_backend(age=.5)
        view=self.client.poll()
        self.assertFalse(view['can_prepare']);self.assertFalse(view['stop_confirmed'])
        self.assertEqual(view['pending_request_id'],first['request_id'])
        self.assertTrue(view['can_stop']);self.assertFalse(self.client.last_execution_stopped)
        self.now+=.61;self.publish();self.client.heartbeat(force=True)
        view=self.client.poll();self.assertTrue(view['can_prepare']);self.assertTrue(view['stop_confirmed'])

    def test_restart_requires_fresh_matching_stopped_arbitration_not_just_new_session(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);first=self.client.execute()
        self.restarted_backend()
        good_state,good_input=copy.deepcopy(self.state),copy.deepcopy(self.inputs)
        for mutation in ('session_mismatch','running','unconfirmed','fault','active','awaiting_terminal',
                         'execution_enabled','nonzero','not_ready','not_neutral','other_owner','arm_owner',
                         'stale_state','stale_input','old_boot'):
            with self.subTest(mutation=mutation):
                self.state,self.inputs=copy.deepcopy(good_state),copy.deepcopy(good_input)
                if mutation=='session_mismatch':self.inputs['session_id']='backend'
                elif mutation=='running':self.state['phase']='running'
                elif mutation=='unconfirmed':self.state['stop_confirmed']=False
                elif mutation=='fault':self.state['fault_latched']=True
                elif mutation in ('active','awaiting_terminal','execution_enabled'):self.inputs[mutation]=True
                elif mutation=='nonzero':self.inputs['sent_twist']=[.01,0.,0.]
                elif mutation=='not_ready':self.inputs['ready']=False
                elif mutation=='not_neutral':self.inputs['neutral']=False
                elif mutation=='other_owner':self.inputs['other_control_busy']=True
                elif mutation=='arm_owner':self.inputs['arm_resident_owner']='foreign'
                elif mutation=='old_boot':self.state['boot_id']='old'
                self.publish()
                if mutation=='stale_state':
                    self.state['monotonic_s']=self.now-1.;atomic_document(self.client.path('state'),self.state)
                elif mutation=='stale_input':
                    self.inputs['monotonic_s']=self.now-1.;atomic_document(self.client.path('input'),self.inputs)
                view=self.client.poll()
                self.assertFalse(view['can_prepare']);self.assertFalse(view['can_execute'])
                self.assertFalse(self.client.last_execution_stopped)
                self.assertEqual(view['pending_request_id'],first['request_id'])
        self.state,self.inputs=good_state,good_input;self.publish()
        self.assertTrue(self.client.poll()['can_prepare'])

    def test_late_old_prepared_response_after_restart_cannot_restore_execution(self):
        unused,program=self.prepare();self.mark(program['plan_hash'])
        old_prepared=copy.deepcopy(self.state['prepared']);self.client.execute()
        self.restarted_backend();self.client.poll()
        self.state.update(prepared=old_prepared,can_execute=True);self.publish()
        view=self.client.poll()
        self.assertIsNone(view['program']);self.assertFalse(view['can_execute'])
        self.assertIsNone(self.client.pending_prepare)
        new=self.client.prepare()
        self.assertEqual(new['session_id'],'restarted-backend')
        self.state['prepared']=dict(old_prepared,ticket_id='new-ticket',prepare_request_id=new['request_id'])
        self.publish();self.client.poll()
        self.client.mark_preview_checked(program['plan_hash'],
            expected_key=('restarted-backend','new-ticket',program['plan_hash']))
        second=self.client.execute()
        self.assertEqual(second['session_id'],'restarted-backend')
        self.assertEqual(second['ticket_id'],'new-ticket')

    def test_foreign_owner_or_prepare_id_cannot_supply_preview_artifact(self):
        for field,value in (('ui_owner_id','foreign'),('prepare_request_id','other')):
            self.prepare();self.state['prepared'][field]=value;self.publish();view=self.client.poll()
            self.assertIsNone(view['program']);self.assertFalse(view['can_execute'])
            with self.assertRaises(ValueError):self.mark(self.state['prepared']['plan_hash'])

    def test_matching_prepare_failure_surfaces_specific_reason_without_fake_program(self):
        request=self.client.prepare()
        self.state['prepare_error']={'prepare_request_id':request['request_id'],'ui_owner_id':'ui','message':'Route origin moved; select the route again'}
        self.publish();view=self.client.poll()
        self.assertIn('Route origin moved',view['reason']);self.assertIsNone(view['program']);self.assertFalse(view['can_execute'])
        self.assertTrue(view['can_prepare'])
        for field,value in (('ui_owner_id','foreign'),('prepare_request_id','foreign-request')):
            candidate=copy.deepcopy(self.state['prepare_error']);self.state['prepare_error'][field]=value;self.publish()
            self.assertNotIn('Route origin moved',self.client.poll()['reason']);self.state['prepare_error']=candidate
        changed=copy.deepcopy(self.proposal);changed['motion']['steps'][0]['dx_m']=.25;self.client.select(changed)
        self.assertIsNone(self.client.poll()['prepare_error'])

    def test_parameter_edit_revokes_old_ticket_and_late_prepare_response(self):
        unused,program=self.prepare();self.mark(program['plan_hash'])
        changed=copy.deepcopy(self.proposal);changed['motion']['steps'][0]['dx_m']=.25;self.client.select(changed)
        view=self.client.poll();self.assertIsNone(view['program']);self.assertFalse(view['can_execute'])

    def test_hash_or_program_tamper_invalidates_preview(self):
        unused,program=self.prepare();self.mark(program['plan_hash'])
        self.state['prepared']['program']['segments'][0]['dx_m']=.29;self.publish();view=self.client.poll()
        self.assertFalse(view['can_execute']);self.assertIsNone(view['program']);self.assertIn('编译程序拒绝',view['reason'])

    def test_ticket_expiry_and_old_boot_do_not_execute(self):
        unused,program=self.prepare();self.mark(program['plan_hash'])
        self.state['prepared']['expires_monotonic_s']=self.now;self.publish();self.assertFalse(self.client.poll()['can_execute'])
        self.state['boot_id']='old';self.publish();self.assertFalse(self.client.poll()['can_execute'])

    def test_pending_execute_cannot_be_overwritten_and_requires_fresh_idle_after_ttl(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);self.client.execute()
        original=self.client.path('request').read_bytes()
        with self.assertRaises(ValueError):self.client.prepare()
        with self.assertRaises(ValueError):self.client.select(preset_proposal(get_preset('greet')))
        self.assertEqual(original,self.client.path('request').read_bytes())
        self.now+=1.11;self.assertFalse(self.client.poll()['can_prepare'])
        self.inputs['sent_twist']=[.01,0.,0.];self.publish();self.client.heartbeat(force=True)
        self.assertFalse(self.client.poll()['can_prepare'])
        self.inputs['sent_twist']=[0.,0.,0.];self.publish()
        self.assertTrue(self.client.poll()['can_prepare'])
        self.assertFalse(self.client.view()['can_execute'])

    def test_other_control_and_unknown_nonzero_output_block_admission(self):
        unused,program=self.prepare();self.mark(program['plan_hash'])
        for key,value in [('other_control_busy',True),('sent_twist',[0.,.02,0.]),('sent_twist',None)]:
            before=copy.deepcopy(self.inputs);self.inputs[key]=value;self.publish()
            view=self.client.poll();self.assertFalse(view['can_prepare']);self.assertFalse(view['can_execute'])
            self.inputs=before

    def test_old_render_cannot_validate_replacement_ticket_with_identical_hash(self):
        unused,program=self.prepare();old_key=('backend','ticket-a',program['plan_hash'])
        self.state['prepared']['ticket_id']='ticket-new';self.publish()
        with self.assertRaises(ValueError):self.client.mark_preview_checked(program['plan_hash'],expected_key=old_key)
        self.assertFalse(self.client.poll()['can_execute'])

    def test_fault_flags_and_stale_input_deny_ready(self):
        unused,program=self.prepare();self.mark(program['plan_hash'])
        self.state['result']={'fault_latched':True};self.publish();self.assertFalse(self.client.poll()['can_execute'])
        self.state.pop('result');self.publish();self.now+=.3;self.assertFalse(self.client.poll()['can_execute'])

    def test_uncertain_write_consumes_only_this_ticket(self):
        unused,program=self.prepare();self.mark(program['plan_hash']);actual=client_module.atomic_document
        def uncertain(path,document):
            actual(path,document)
            if document.get('action')=='execute':raise OSError('uncertain completion')
        with patch.object(client_module,'atomic_document',side_effect=uncertain):
            with self.assertRaises(OSError):self.client.execute()
        with self.assertRaises(ValueError):self.client.execute()
        self.client.close();self.assertEqual(read_document(self.client.path('request'))['action'],'stop')

    def test_close_without_execute_only_stops_heartbeat(self):
        self.prepare();before=self.client.path('request').read_bytes();self.client.close()
        self.assertEqual(before,self.client.path('request').read_bytes());self.assertFalse(self.client.heartbeat(force=True))


class CompiledPreviewTests(unittest.TestCase):
    def test_all_fifteen_presets_compile_and_inspect_real_artifact(self):
        for preset in PRESETS:
            program=compile_proposal(preset_proposal(preset),reference())
            checked=inspect_compiled_preview(program,preview_program,set(reference()['model_joint_positions']))
            self.assertGreater(checked['samples'],0)
            self.assertEqual(program_hash(program),program['plan_hash'])

    def test_all_four_routes_share_frozen_observed_origin(self):
        ref=reference();snapshot={'boot_id':'boot','joint_positions_rad_m':{},'base_pose':{'valid':True,'xyz':[0.,0.,0.],
            'quaternion_wxyz':[1.,0.,0.,0.],'identity':ref['odometry_identity']}}
        for route in ROUTES:
            points=make_route_waypoints(route['id'],snapshot)
            proposal=waypoint_proposal(points,snapshot,source_type='route',identifier=route['id'],title=route['title'])
            program=compile_proposal(proposal,ref);checked=inspect_compiled_preview(program,preview_program)
            self.assertGreater(checked['samples'],0)
        unknown=waypoint_proposal([[.2,0.]],{'base_pose':{'valid':False}})
        self.assertIsNone(unknown['motion']['reference_pose_xyyaw'])
        with self.assertRaises(ValueError):compile_proposal(unknown,ref)

    def test_missing_model_mapping_cannot_be_marked_as_successfully_previewed(self):
        ref=reference();ref['native_to_model']={}
        program=compile_proposal(preset_proposal(get_preset('greet')),ref)
        with self.assertRaisesRegex(ValueError,'预览映射未完整'):inspect_compiled_preview(program,preview_program)


if __name__=='__main__':unittest.main()
