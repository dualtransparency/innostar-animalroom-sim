"""Local-first policy and proposal compilation, no cloud or physical control."""
import copy
import base64
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from facility_agent_core import plan_task, build_context, summarize_observations
from facility_agent_memory import AgentMemory

TARGET='OBS-1308-L-U-1'
class FakeCloud:
    def __init__(self, target=TARGET, action='plan_targets', evaluate=True):
        self.calls=0;self.target=target;self.action=action;self.evaluate=evaluate;self.last_prompt=''
    def run(self,prompt,handlers,**kwargs):
        self.calls+=1;self.last_prompt=prompt
        if self.evaluate and self.action=='plan_targets':handlers['evaluate_targets']([self.target])
        return {'decision':{'action':self.action,'target_ids':[self.target] if self.action=='plan_targets' else [],
            'reason':'Candidate reviewed','question':'Which cage?' if self.action=='clarify' else '', 'evidence':['local route']},
            'metrics':{'request_count':2,'model':'test-model'}}

class AgentCoreTests(unittest.TestCase):
    def request(self,intent='inspect '+TARGET,**kwargs):
        return dict(intent=intent,scenario='dog',context={},**kwargs)
    def test_exact_local_task_never_calls_cloud(self):
        cloud=FakeCloud();r=plan_task(self.request(),cloud=cloud)
        self.assertEqual(r['status'],'planned');self.assertEqual(r['source'],'local');self.assertEqual(cloud.calls,0)
        self.assertFalse(r['hardware_execution_eligible']);self.assertEqual(r['plan']['target']['id'],TARGET)
    def test_unknown_semantics_with_cloud_disabled_needs_input(self):
        c=FakeCloud();r=plan_task(self.request('先看左边靠近入口的上层',allow_cloud=False),cloud=c)
        self.assertEqual(r['status'],'needs_input');self.assertEqual(c.calls,0)
    def test_cloud_target_choice_still_uses_local_compiler(self):
        c=FakeCloud();r=plan_task(self.request('先看左边靠近入口的上层'),cloud=c)
        self.assertEqual(r['status'],'planned');self.assertEqual(r['source'],'cloud');self.assertEqual(c.calls,1)
        self.assertEqual(r['metrics']['tool_calls'],['evaluate_targets']);self.assertTrue(r['plan']['waypoints_xy_m'])
    def test_unknown_target_never_becomes_a_plan(self):
        c=FakeCloud('OBS-INVENTED');r=plan_task(self.request('Choose a cage'),cloud=c)
        self.assertEqual(r['status'],'unresolved');self.assertIsNone(r['plan'])
    def test_lower_camera_limit_cannot_be_overridden(self):
        c=FakeCloud('OBS-1308-L-D-1');r=plan_task(self.request('inspect OBS-1308-L-D-1'),cloud=c)
        self.assertEqual(r['status'],'unresolved');self.assertIsNone(r['plan'])
    def test_negative_instruction_is_not_an_exact_local_command(self):
        c=FakeCloud(action='clarify');r=plan_task(self.request('不要去 '+TARGET),cloud=c)
        self.assertEqual(c.calls,1);self.assertEqual(r['status'],'needs_input')
    def test_cached_semantic_decision_is_recompiled_without_second_cloud(self):
        with tempfile.TemporaryDirectory() as td:
            mem=AgentMemory(Path(td)/'memory.sqlite3');c=FakeCloud();req=self.request('看一下入口附近的上层笼位')
            a=plan_task(req,cloud=c,memory=mem);b=plan_task(req,cloud=c,memory=mem)
            self.assertEqual(a['status'],'planned');self.assertEqual(b['source'],'memory');self.assertEqual(c.calls,1)
            self.assertFalse(b['metrics']['cloud_called']);mem.close()
    def test_context_change_invalidates_cache_fingerprint(self):
        a=self.request('Choose a cage');b=copy.deepcopy(a);b['context']['start_pose']=[1.51,14.7,-1.57]
        self.assertNotEqual(build_context(a)[3],build_context(b)[3])
    def test_changed_image_invalidates_cache_without_raw_bytes_in_context(self):
        def req(data):
            return self.request('Compare this image',images=[{'source':'simulation_capture','capture_age_s':1,
                'mime_type':'image/jpeg','data_base64':base64.b64encode(b'\xff\xd8'+data+b'\xff\xd9').decode()}])
        a=build_context(req(b'first'));b=build_context(req(b'second'))
        self.assertNotEqual(a[3],b[3]);self.assertNotIn('data_base64',json.dumps(a[0]))
    def test_stale_odometry_and_unready_imu_yaw_are_not_evidence(self):
        now=2_000_000_000
        snap={'base_pose':{'valid':True,'source_stamp_ns':1,'xyz':[1,2,0]},
              'modalities':{'zed_imu':{'valid':True,'fresh':True,'source_stamp_ns':now,
                    'yaw_valid':False,'data':{'bias_ready':False,'yaw_rad':1,'vertical_wz_rad_s':.2}}}}
        evidence=summarize_observations(snap,now)
        self.assertFalse(evidence['odometry']['available']);self.assertIsNone(evidence['imu']['relative_yaw_rad'])
        req=self.request();req['context']['measured_summary']=evidence
        self.assertEqual(build_context(req)[0]['measured_evidence']['imu']['vertical_wz_rad_s'],.2)
    def test_blocked_mission_cannot_silently_drop_remaining_goal(self):
        req=self.request('Recover original mission',event='local_blocked')
        req['context']['remaining_target_ids']=[TARGET,'OBS-1308-R-U-1']
        r=plan_task(req,cloud=FakeCloud());self.assertEqual(r['status'],'needs_input');self.assertIsNone(r['plan'])
    def test_large_blocked_mission_preserves_every_obligation_without_cloud(self):
        req=self.request('Recover original mission',event='local_blocked')
        catalog=build_context(req)[2];targets=list(catalog)[:9]
        req['context']['remaining_target_ids']=targets;c=FakeCloud()
        self.assertEqual(build_context(req)[0]['mission']['remaining_target_ids'],targets)
        result=plan_task(req,cloud=c)
        self.assertEqual(result['status'],'needs_input');self.assertEqual(c.calls,0)
    def test_memory_failure_preserves_local_planning_without_unmetered_cloud(self):
        class BrokenMemory:
            def cached(self,*a,**kw):raise OSError('unavailable')
            def remember(self,*a,**kw):raise OSError('unavailable')
        cloud=FakeCloud();memory=BrokenMemory()
        self.assertEqual(plan_task(self.request(),cloud=cloud,memory=memory)['status'],'planned')
        self.assertEqual(plan_task(self.request('Choose a cage'),cloud=cloud,memory=memory)['status'],'needs_input')
        self.assertEqual(cloud.calls,0)
    def test_exhausted_local_recovery_routes_directly_to_strong_model(self):
        req=self.request('Recover original mission',event='local_blocked')
        req['context']['remaining_target_ids']=[TARGET]
        with patch('facility_agent_cloud.CloudReasoner',return_value=FakeCloud()) as factory:
            self.assertEqual(plan_task(req)['status'],'planned')
            self.assertEqual(factory.call_args.args[0]['model_role'],'strong')
            self.assertFalse(factory.call_args.args[0]['allow_fallback'])
    def test_cloud_cannot_reverse_explicit_order_after_local_failure(self):
        ids=[TARGET,'OBS-1308-R-U-1']
        class ReversedCloud:
            def run(self,*args,**kwargs):
                return {'decision':{'action':'plan_targets','target_ids':ids[::-1],'reason':'alternate order'}}
        with patch('facility_agent_core._compile',side_effect=ValueError('blocked original route')):
            result=plan_task(self.request(','.join(ids)),cloud=ReversedCloud())
        self.assertEqual(result['status'],'needs_input');self.assertIsNone(result['plan'])
    def test_failed_provider_attempts_are_reported(self):
        from facility_agent_cloud import CloudReasonerError
        class FailedCloud:
            def run(self,*args,**kwargs):
                error=CloudReasonerError('provider_failed','unavailable')
                error.metrics={'request_count':2,'tool_calls':0,'input_tokens':100}
                raise error
        result=plan_task(self.request('Choose a cage'),cloud=FailedCloud())
        self.assertEqual(result['status'],'unresolved');self.assertEqual(result['metrics']['cloud_request_count'],2)
    def test_measurements_are_not_registered_to_simulation(self):
        obs=summarize_observations({},now_ns=1000000000)
        self.assertFalse(obs['registered_to_facility_map']);self.assertIsNone(obs['range_channels']['front']['distance_m'])
        req=self.request();req['context']['measured_summary']=obs
        ctx=build_context(req)[0];self.assertEqual(ctx['source'],'simulation')
        self.assertEqual(ctx['measured_evidence']['source'],'measured_robot')
    def test_invalid_pose_rejected(self):
        req=self.request();req['context']['start_pose']=[0,float('nan'),0]
        with self.assertRaises(ValueError):build_context(req)
    def test_bounded_local_room_grammar(self):
        r=plan_task(self.request('巡检1308房间上层2个笼位'),cloud=FakeCloud())
        self.assertEqual(r['status'],'planned');self.assertEqual(r['source'],'local');self.assertEqual(len(r['plan']['target_ids']),2)

    def test_execution_geometry_and_alignment_are_cache_identity(self):
        from facility_execution import load_profile
        req=self.request();req['context']['execution_environment']={'profile':load_profile('lab'),
            'map_reference_xyyaw':[1.,2.,.3],'alignment_hash':'a'*64}
        initial=build_context(req)
        self.assertEqual(initial[0]['execution_environment']['semantic_domain'],'equipment_not_animals')
        self.assertFalse(initial[0]['execution_environment']['survey_verified'])
        changed=copy.deepcopy(req);changed['context']['execution_environment']['alignment_hash']='b'*64
        self.assertNotEqual(initial[3],build_context(changed)[3])
        self.assertNotEqual(initial[0]['execution_scope_hash'],build_context(changed)[0]['execution_scope_hash'])
        changed=copy.deepcopy(req);changed['context']['execution_environment']['profile']=load_profile('lab',{'width_m':3.2})
        self.assertNotEqual(initial[3],build_context(changed)[3])
        changed=copy.deepcopy(req);changed['context']['execution_environment']['map_reference_xyyaw'][2]=.4
        self.assertNotEqual(initial[3],build_context(changed)[3])

    def test_lab_preset_local_only_and_equipment_domain(self):
        cloud=FakeCloud();req={'scenario':'lab','intent':'lab verification route','context':{}}
        result=plan_task(req,cloud=cloud)
        self.assertEqual(result['status'],'planned');self.assertEqual(cloud.calls,0)
        self.assertEqual(result['plan']['kind'],'dengo_lab_mission')
        self.assertFalse(result['hardware_execution_eligible'])
        context=build_context(req)[0]
        self.assertFalse(context['capabilities']['animal_recognition'])
        self.assertEqual(context['measured_evidence']['thermal']['decision_role'],'record_only_no_target_selection')

    def test_lab_semantics_and_dynamic_recovery_are_explicitly_unsupported(self):
        cloud=FakeCloud()
        for intent,event in [('Find a sick animal','user_goal'),('lab verification route','local_blocked')]:
            result=plan_task({'scenario':'lab','intent':intent,'event':event,'context':{}},cloud=cloud)
            self.assertEqual(result['status'],'needs_input');self.assertIsNone(result['plan'])
        self.assertEqual(cloud.calls,0)

    def test_lab_start_never_relocates_map(self):
        result=plan_task({'scenario':'lab','intent':'lab preset','context':{'start_pose':[1.,0.,0.]}},cloud=FakeCloud())
        self.assertEqual(result['status'],'needs_input');self.assertIn('will not be shifted',result['reason'])

    def test_lab_raw_measured_image_rejected(self):
        request={'scenario':'lab','intent':'lab preset','context':{},'images':[
            {'source':'measured_robot','capture_age_s':0.,'mime_type':'image/jpeg',
             'data_base64':base64.b64encode(b'\xff\xd8test\xff\xd9').decode()}]}
        from facility_agent_cloud import CloudReasonerError
        with self.assertRaises(CloudReasonerError):build_context(request)

if __name__=='__main__':unittest.main()
