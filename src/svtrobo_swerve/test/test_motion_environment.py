"""Laboratory envelope regression tests. Fakes only; no interfaces or services."""
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from contextlib import ExitStack
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_environment as env
import motion_program
from motion_segment_control import SegmentController, SegmentControlError
from test_motion_program_compiler import reference, proposal, step, waypoint_proposal
from test_motion_segment_control import odom, reference as controller_reference, segment


def context(identity=None):
    return dict(schema_version=1,kind='facility_execution_environment',profile_id='lab',
        task_hash='a'*64,alignment_hash='b'*64,
        odometry_identity=copy.deepcopy(identity or {'boot_id':'boot','session_id':'odom','calibration_id':'cal'}),
        origin_odom_xyyaw=[0.,0.,0.],boundary_xy_m=[-.65,-1.5,7.35,1.5],
        exclusion_aabbs_xy_m=[[-.65,1.05,7.35,1.5]],
        footprint_radius_m=math.hypot(.6,.6)/2,gesture_radius_m=.70,
        clearance_m=.10,speed_limit_m_s=.12,range_policy='required')


class EnvironmentTests(unittest.TestCase):
    def test_protocol_rejects_changed_identity_and_unsafe_relaxation(self):
        source=context();validated=env.validate_context(source)
        source['boundary_xy_m'][2]=100
        self.assertEqual(validated['boundary_xy_m'][2],7.35)
        for key,value in [('range_policy','ignore'),('footprint_radius_m',.1),
                          ('speed_limit_m_s',.5),('task_hash','pretend'),('clearance_m',float('nan'))]:
            changed=context();changed[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):env.validate_context(changed)
        with self.assertRaises(ValueError):env.validate_context(context(),{'boot_id':'another'})

    def test_rigid_alignment_rotates_without_scaling(self):
        value=context();value['origin_odom_xyyaw']=[2.,3.,math.pi/2]
        actual=env.local_xy(value,[1.8,4.,0.])
        self.assertAlmostEqual(actual[0],1.);self.assertAlmostEqual(actual[1],.2)
        self.assertTrue(env.require_segment(value,[2.,3.,0.],[2.,4.,0.]))

    def test_swept_shelf_intersection_cannot_hide_between_clear_endpoints(self):
        value=context();value['exclusion_aabbs_xy_m']=[[2.,-.1,2.2,.1]]
        env.require_segment(value,[1.,0.,0.],[1.,0.,0.])
        env.require_segment(value,[3.,0.,0.],[3.,0.,0.])
        with self.assertRaisesRegex(ValueError,'shelf'):env.require_segment(value,[1.,0.,0.],[3.,0.,0.])

    def test_body_and_raised_arm_have_distinct_envelopes(self):
        value=context()
        self.assertTrue(env.require_segment(value,[0.,0.,0.],[.2,0.,0.]))
        with self.assertRaisesRegex(ValueError,'boundary'):env.require_segment(value,[0.,0.,0.],[0.,0.,0.],gesture=True)
        self.assertTrue(env.require_segment(value,[1.,0.,0.],[1.,0.,0.],gesture=True))

    def test_measured_and_commanded_braking_projection_protect_boundary(self):
        value=context();sample=dict(x_m=6.80,y_m=0.,yaw_rad=0.,vx_m_s=0.,vy_m_s=0.)
        env.require_live(value,sample)
        with self.assertRaisesRegex(ValueError,'boundary'):env.require_live(value,sample,[.12,0.,0.])
        sample['vx_m_s']=.12
        with self.assertRaisesRegex(ValueError,'boundary'):env.require_live(value,sample,[0.,0.,0.])
        sample.update(x_m=1.,vx_m_s=0.)
        with self.assertRaisesRegex(ValueError,'speed'):env.require_live(value,sample,[.13,0.,0.])

    def test_program_pins_environment_in_hash_and_does_not_mutate_ordinary_programs(self):
        ref=reference((0.,0.,0.));plain=motion_program.compile_proposal(proposal(),ref)
        request=proposal();request['environment_context']=context(ref['odometry_identity'])
        guarded=motion_program.compile_proposal(request,ref)
        self.assertEqual(guarded['reference']['environment_context'],request['environment_context'])
        self.assertNotEqual(guarded['plan_hash'],plain['plan_hash'])
        self.assertNotIn('environment_context',plain['reference']);self.assertNotIn('environment_context',ref)
        request['environment_context']['alignment_hash']='c'*64
        self.assertNotEqual(guarded['plan_hash'],motion_program.compile_proposal(request,ref)['plan_hash'])

    def test_program_rejects_speed_and_arm_envelope_but_ordinary_routes_unchanged(self):
        ref=reference((0.,0.,0.));request=waypoint_proposal([[.2,0.]],ref,speed_m_s=.2)
        motion_program.compile_proposal(request,ref)
        request['environment_context']=context(ref['odometry_identity'])
        with self.assertRaisesRegex(ValueError,'speed'):motion_program.compile_proposal(request,ref)
        request=proposal([step(dx_m=0.,arm_cue='right',elbow_delta_deg=20.)]);request['environment_context']=context(ref['odometry_identity'])
        with self.assertRaisesRegex(ValueError,'boundary'):motion_program.compile_proposal(request,ref)

    def test_controller_rechecks_measured_pose_and_retains_original_target(self):
        ref=controller_reference();ref['environment_context']=context(ref['odometry_identity'])
        controller=SegmentController(segment(),ref,'boot');controller.anchor(odom(),100.)
        with self.assertRaisesRegex(SegmentControlError,'environment_boundary'):
            controller.update(odom(100.02,y_m=.6),100.02,.02)
        self.assertEqual(controller.target,[.2,0.,0.]);self.assertEqual(controller.phase,'failed')

    def test_local_recovery_filters_unsafe_escape_and_rejoin(self):
        from route_recovery_runtime import LocalRecoveryExecution
        runtime=LocalRecoveryExecution();runtime.program={'reference':{'local_recovery_footprint_m':[.6,.6],
            'environment_context':context()}}
        runtime.local_planner=SimpleNamespace(plan=lambda *a,**k:{'action':'move','candidates':[
            {'id':'back','dx_m':-.2,'dy_m':0.,'executable':True},
            {'id':'forward','dx_m':.2,'dy_m':0.,'executable':True}]})
        sample={'x_m':0.,'y_m':0.,'yaw_rad':0.}
        result=runtime.local_plan(sample,{},[],100.,[1.,0.],[])
        self.assertFalse(result['candidates'][0]['executable'])
        self.assertEqual(result['candidates'][0]['reason'],'laboratory_boundary')
        self.assertTrue(result['candidates'][1]['executable'])
        runtime.local_planner=SimpleNamespace(plan=lambda *a,**k:{'action':'rejoin','candidates':[]})
        result=runtime.local_plan(sample,{},[],100.,[8.,0.],[])
        self.assertEqual(result['action'],'hold');self.assertEqual(result['reason'],'laboratory_boundary')

    def test_explicit_gesture_posture_blocker_is_preserved_without_base_only_fallback(self):
        import motion_plan_service as service
        ref=reference((1.,0.,0.));ref['boot_id']=ref['odometry_identity']['boot_id']=service.ipc.BOOT
        request=proposal([step(dx_m=0.,arm_cue='right',elbow_delta_deg=20.)])
        request['environment_context']=context(ref['odometry_identity'])
        server=service.MotionPlanServer.__new__(service.MotionPlanServer)
        server.clock=lambda:100.;server._heartbeat=lambda owner:True
        server.range_policy='required';server.obstacle_response='pause_resume'
        server.endpoint=SimpleNamespace(INPUT='fake-input')
        blocker={'code':'arm_pose','message':'Measured elbow is outside this gesture target range'}
        with ExitStack() as stack:
            for name,value in [('read_optional',{}),('preview_input',True),('load_route_range_policy','required'),
                               ('capture_reference',ref),('authorize_reference',None),('driver_configuration','offline'),
                               ('program_blockers',[blocker]),('program_warnings',[]),('route_range_status',{'action':'continue'})]:
                stack.enter_context(patch.object(service,name,return_value=value))
            fallback=stack.enter_context(patch.object(service,'base_only_route_proposal',side_effect=AssertionError('Gesture must not lose its cue')))
            server.prepare({'proposal':request,'ui_owner_id':'offline','request_id':'offline'},100.)
        self.assertFalse(server.prepared['eligible']);self.assertFalse(server.prepared['upper_body_skipped'])
        self.assertIn(blocker,server.prepared['blockers']);self.assertTrue(server.prepared['program']['needs_arms'])
        self.assertEqual(server.prepared['upper_body_failure_policy'],'stop_all');fallback.assert_not_called()


if __name__=='__main__':unittest.main()
