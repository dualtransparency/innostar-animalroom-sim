"""Execution environment/alignment/semantic contract tests, no hardware or IPC."""
import copy
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import facility_execution as f
import motion_program

NOW=100_000_000_000

def observation(pose=(5.,-2.,.7), **changes):
    result={'valid':True,'online':True,'pose_xyyaw':list(pose),'captured_monotonic_s':100.,'stationary':True,
            'odometry_identity':{'boot_id':'boot','session_id':'odom','calibration_id':'cal'},
            'ranges_available':True}
    result.update(changes);return result


def reference(pose):
    native={f'can{b}:{i}':.01*i for b in (0,1) for i in range(1,8)}
    mappings={key:dict(joint=key.replace(':','_'),scale=-1. if key.startswith('can0:') else 1.) for key in native}
    for b in (0,1):
        for finger in range(2,6):mappings[f'can{b}:hand:{finger}']=dict(joint=f'hand_{b}_{finger}',scale=-.005)
    return dict(boot_id='boot',odometry_identity=dict(boot_id='boot',session_id='odom',calibration_id='cal'),
        odometry_config=dict(wheel_perimeter_m=.647,driver_chassis_radius_m=.0875,
            wheel_xy_m=[[.175,.175],[.175,-.175],[-.175,.175],[-.175,-.175]],calibration_id='cal'),
        base_pose_xyyaw=list(pose),native_arm_positions=native,hands_raw={bus:[250.]*6 for bus in ('can0','can1')},
        model_joint_positions={m['joint']:.15 for m in mappings.values()},native_to_model=mappings,
        mapping_sha256='a'*64,captured_monotonic_s=100.)


class ExecutionTests(unittest.TestCase):
    def setUp(self):
        self.profile=f.load_profile('lab');self.plan=f.make_lab_plan(self.profile)
        self.obs=observation();self.alignment=f.make_alignment(self.profile,[0.,0.,0.],self.obs,
            operator_confirmed=True,boundary_confirmed=True,now_ns=NOW)
        self.task=f.build_execution_task(self.plan,self.profile,self.alignment)

    def rehash(self,document,key):
        document[key]=f._hash({k:v for k,v in document.items() if k!=key})

    def test_lab_profiles_exclude_semantic_image_matching(self):
        self.assertIn('record_only',self.profile['modality_roles']['rgb'])
        self.assertEqual(self.profile['range_policy'],'required')
        self.assertFalse(self.profile['dimensions_verified'])
        self.assertFalse(f.load_profile('animalroom')['physical_execution_supported'])
        with self.assertRaises(ValueError):f.load_profile('lab',{'range_policy':'skip_invalid'})

    def test_manual_alignment_preserves_rigid_pose_and_scale(self):
        expected=[self.obs['pose_xyyaw'][0]+2*math.cos(.7),self.obs['pose_xyyaw'][1]+2*math.sin(.7),.7]
        transformed=f.map_to_odom(self.alignment,[2.,0.,0.])
        for a,b in zip(transformed,expected):self.assertAlmostEqual(a,b)
        for a,b in zip(f.odom_to_map(self.alignment,transformed),[2.,0.,0.]):self.assertAlmostEqual(a,b)
        self.assertFalse(self.alignment['survey_verified']);self.assertFalse(self.alignment['drift_correction_available'])
        self.assertEqual(self.alignment['scale'],1.)

    def test_rotated_nonzero_map_anchor(self):
        anchor=[10.,20.,math.pi/2]
        alignment=f.make_alignment(self.profile,anchor,self.obs,operator_confirmed=True,boundary_confirmed=True,now_ns=NOW)
        point=[10.,22.,math.pi/2]
        self.assertAlmostEqual(math.dist(f.map_to_odom(alignment,point)[:2],self.obs['pose_xyyaw'][:2]),2.)
        for a,b in zip(f.odom_to_map(alignment,f.map_to_odom(alignment,point)),point):self.assertAlmostEqual(a,b)

    def test_alignment_requires_operator_boundary_and_stationary_confirmation(self):
        for op,bound,obs in [(False,True,self.obs),(True,False,self.obs),(True,True,observation(stationary=False))]:
            with self.subTest(op=op,bound=bound):
                with self.assertRaises(ValueError):f.make_alignment(self.profile,[0,0,0],obs,operator_confirmed=op,boundary_confirmed=bound,now_ns=NOW)
        with self.assertRaises(ValueError):f.make_alignment(f.load_profile('animalroom'),[0,0,0],self.obs,operator_confirmed=True,boundary_confirmed=True,now_ns=NOW)

    def test_stale_and_changed_session_reject_alignment(self):
        with self.assertRaises(ValueError):f.validate_alignment(self.alignment,observation(captured_monotonic_s=99.),now_ns=NOW)
        bad=observation();bad['odometry_identity']['session_id']='restarted'
        with self.assertRaises(ValueError):f.validate_alignment(self.alignment,bad,now_ns=NOW)
        moved=observation((5.03,-2.,.7))
        with self.assertRaises(ValueError):f.validate_alignment(self.alignment,moved,now_ns=NOW,require_at_start=True)

    def test_actual_snapshot_missing_range_stays_unknown(self):
        snap={'boot_id':'boot','base_pose':{'valid':True,'xyz':[0.,0.,0.],'yaw_rad':0.,'source_stamp_ns':NOW,
              'identity':self.obs['odometry_identity']},'modalities':{'wheel_odometry':{'data':{'vx_m_s':0.,'vy_m_s':0.,'wz_rad_s':0.}}}}
        obs=f.observation_from_snapshot(snap,NOW)
        self.assertTrue(obs['stationary']);self.assertFalse(obs['ranges_available'])
        self.assertIsNone(obs['range_channels']['front']['distance_m'])

    def test_lab_route_has_metered_geometry_and_full_workflow(self):
        self.assertAlmostEqual(self.task['distance_m'],9.)
        kinds={o['kind'] for o in self.task['operations']}
        self.assertTrue({'navigate','aim','gesture','dwell','capture'}<=kinds)
        self.assertEqual(len([o for o in self.task['operations'] if o['kind']=='capture']),4)
        self.assertFalse(self.task['hardware_execution_eligible'])
        for op in self.task['operations']:
            if op['kind']=='navigate':self.assertLessEqual(math.dist(op['start_pose_map_xyyaw'][:2],op['target_pose_map_xyyaw'][:2]),1.+1e-9)

    def test_route_cannot_be_scaled_to_fit_lab(self):
        plan=copy.deepcopy(self.plan);plan['legs'][0]['goal_pose_xyyaw'][0]=20.
        plan['legs'][0]['waypoints_xy_m'][-1][0]=20.;self.rehash(plan,'plan_hash')
        with self.assertRaisesRegex(ValueError,'does not fit'):f.build_execution_task(plan,self.profile)

    def test_shelf_collision_and_changed_dimensions_rejected(self):
        fence=self.task['geofence']
        self.assertFalse(f.point_clear(fence,[2.,1.,0.]))
        changed=f.load_profile('lab',{'width_m':3.5})
        with self.assertRaises(ValueError):f.build_execution_task(self.plan,changed,self.alignment)

    def test_navigation_goal_is_fixed_after_pose_correction(self):
        op=next((i,o) for i,o in enumerate(self.task['operations']) if o['kind']=='navigate')
        a=f.proposal_for_operation(self.task,op[0],self.obs,self.alignment,NOW)
        moved=observation((self.obs['pose_xyyaw'][0]+.05,self.obs['pose_xyyaw'][1],.7))
        b=f.proposal_for_operation(self.task,op[0],moved,self.alignment,NOW)
        self.assertEqual(a['proposal']['motion']['points_xy_m'],b['proposal']['motion']['points_xy_m'])
        self.assertNotEqual(a['proposal']['motion']['reference_pose_xyyaw'],b['proposal']['motion']['reference_pose_xyyaw'])

    def test_aim_is_chunked_and_compiles_with_existing_backend(self):
        index=next(i for i,o in enumerate(self.task['operations']) if o['kind']=='aim');op=self.task['operations'][index]
        pose=f.map_to_odom(self.alignment,op['start_pose_map_xyyaw']);obs=observation(pose)
        out=f.proposal_for_operation(self.task,index,obs,self.alignment,NOW)
        self.assertTrue(out['needs_repeat']);self.assertEqual(len(out['proposal']['motion']['steps']),4)
        program=motion_program.compile_proposal(out['proposal'],reference(pose))
        self.assertAlmostEqual(sum(s['yaw_rad'] for s in program['segments']),math.radians(60.))
        remaining_pose=program['segments'][-1]['target_pose_xyyaw']
        out2=f.proposal_for_operation(self.task,index,observation(remaining_pose),self.alignment,NOW)
        self.assertFalse(out2['needs_repeat'])
        self.assertAlmostEqual(sum(s['yaw_deg'] for s in out2['proposal']['motion']['steps']),30.)

    def test_native_gesture_uses_qualified_deltas_not_model_qpos(self):
        index=next(i for i,o in enumerate(self.task['operations']) if o['kind']=='gesture');op=self.task['operations'][index]
        pose=f.map_to_odom(self.alignment,op['start_pose_map_xyyaw'])
        result=f.proposal_for_operation(self.task,index,observation(pose),self.alignment,NOW)
        program=motion_program.compile_proposal(result['proposal'],reference(pose))
        segment=program['segments'][0]
        self.assertEqual(segment['elbow_delta_deg'],20.);self.assertEqual(segment['finger_raw_delta'],-24.)
        self.assertTrue(program['needs_arms']);self.assertTrue(program['needs_hands'])

    def test_aim_from_wrong_position_rejected(self):
        index=next(i for i,o in enumerate(self.task['operations']) if o['kind']=='aim')
        with self.assertRaisesRegex(ValueError,'Reach the observation'):f.proposal_for_operation(self.task,index,self.obs,self.alignment,NOW)

    def test_content_hash_and_environment_are_not_only_boolean_permissions(self):
        changed=copy.deepcopy(self.task);changed['operations'][0]['target_pose_map_xyyaw'][0]=99
        with self.assertRaises(ValueError):f.validate_task(changed)
        self.rehash(changed,'task_hash')
        with self.assertRaises(ValueError):f.validate_task(changed)
        changed=copy.deepcopy(self.task);changed['geofence']['boundary_xy_m'][2]=99;self.rehash(changed,'task_hash')
        with self.assertRaises(ValueError):f.validate_task(changed)

    def test_rehearsal_retains_goals_when_blocked_and_never_claims_real_sensing(self):
        good=f.rehearsal(self.task);self.assertTrue(good['passed']);self.assertFalse(good['physical_execution_performed'])
        bad=f.rehearsal(self.task,[{'kind':'blocked','operation_index':1}])
        self.assertFalse(bad['passed']);self.assertTrue(bad['remaining_operation_ids'])
        self.assertEqual(bad['state'],'needs_local_replan')
        pedestrian=f.rehearsal(self.task,[{'kind':'pedestrian','operation_index':1}])
        self.assertTrue(pedestrian['passed']);self.assertTrue(any(r['state']=='paused_for_pedestrian' for r in pedestrian['trace']))
        self.assertFalse(pedestrian['real_sensor_data_used'])
        self.assertTrue(all(row.get('sensor_data_available') is None for row in good['trace'] if row['kind']=='capture'))

if __name__=='__main__':unittest.main()
