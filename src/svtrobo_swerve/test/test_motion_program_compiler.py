"""Independent compiler boundaries and native-delta/FK consistency checks."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_program as compiler
from twin_presets import PRESETS, ROUTES, make_route_waypoints


def reference(pose=(1.2,-.7,.63)):
    native={f'can{b}:{i}':.01*i for b in (0,1) for i in range(1,8)}
    mappings={key:dict(joint=key.replace(':','_'),scale=-1. if key.startswith('can0:') else 1.) for key in native}
    for b in (0,1):
        for finger in range(2,6):mappings[f'can{b}:hand:{finger}']=dict(joint=f'hand_{b}_{finger}',scale=-.005)
    return dict(boot_id='boot',odometry_identity=dict(boot_id='boot',session_id='odom',calibration_id='cal'),
        odometry_config=dict(wheel_perimeter_m=.647,driver_chassis_radius_m=.0875,
            wheel_xy_m=[[.175,.175],[.175,-.175],[-.175,.175],[-.175,-.175]],calibration_id='cal'),
        base_pose_xyyaw=list(pose),native_arm_positions=native,
        hands_raw={bus:[250.]*6 for bus in ('can0','can1')},
        model_joint_positions={mapping['joint']:.15 for mapping in mappings.values()},native_to_model=mappings,
        mapping_sha256='a'*64,captured_monotonic_s=100.)


def step(**changes):
    result=dict(duration_s=5.,dx_m=.2,dy_m=0.,yaw_deg=0.,arm_cue='none',elbow_delta_deg=0.,
                hand_cue='none',finger_raw_delta=0.)
    result.update(changes);return result


def proposal(steps=None):
    return dict(schema_version=1,kind='motion_proposal',source=dict(type='preset',id='test',title='测试'),
                motion=dict(type='semantic_steps',steps=steps or [step()]))


def waypoint_proposal(points,ref,**changes):
    motion=dict(type='waypoints',points_xy_m=copy.deepcopy(points),heading_policy='face_next_segment',speed_m_s=.12,
        reference_odom_identity=copy.deepcopy(ref['odometry_identity']),reference_pose_xyyaw=list(ref['base_pose_xyyaw']))
    motion.update(changes)
    return dict(schema_version=1,kind='motion_proposal',source=dict(type='waypoints',id='test',title='路线'),motion=motion)


def snapshot(ref):
    x,y,yaw=ref['base_pose_xyyaw']
    return dict(boot_id=ref['boot_id'],joint_positions_rad_m={},base_pose=dict(valid=True,xyz=[x,y,0.],
        quaternion_wxyz=[math.cos(yaw/2),0.,0.,math.sin(yaw/2)],identity=ref['odometry_identity']))


class CompilerTests(unittest.TestCase):
    def assert_pose(self,actual,expected):
        for a,b in zip(actual,expected):self.assertAlmostEqual(a,b,places=9)

    def test_every_preset_preserves_semantic_fixed_world_endpoint(self):
        self.assertGreaterEqual(len(PRESETS),14)
        ref=reference()
        for preset in PRESETS:
            with self.subTest(preset=preset['id']):
                source=proposal(copy.deepcopy(preset['plan']['steps']))
                program=compiler.compile_proposal(source,ref)
                expected=list(ref['base_pose_xyyaw'])
                for row in source['motion']['steps']:
                    c,s=math.cos(expected[2]),math.sin(expected[2])
                    expected=[expected[0]+c*row['dx_m']-s*row['dy_m'],
                              expected[1]+s*row['dx_m']+c*row['dy_m'],expected[2]+math.radians(row['yaw_deg'])]
                self.assert_pose(program['segments'][-1]['target_pose_xyyaw'],expected)
                self.assertEqual(program['plan_hash'],compiler.program_hash(program))
                self.assertEqual(compiler.validate_program(program),program)
                last=compiler.preview_program(program,program['nominal_duration_s'])
                self.assertTrue(last['complete']);self.assertFalse(last['preview_warnings'])
                self.assert_pose(last['base_pose']['xyz'][:2],expected[:2])

    def test_all_four_routes_one_and_three_cycles_return_to_fixed_origin(self):
        ref=reference();snap=snapshot(ref)
        for route in ROUTES:
            for cycles in (1,3):
                with self.subTest(route=route['id'],cycles=cycles):
                    points=make_route_waypoints(route['id'],snap,cycles)
                    program=compiler.compile_proposal(waypoint_proposal(points,ref),ref)
                    self.assert_pose(program['segments'][-1]['target_pose_xyyaw'][:2],ref['base_pose_xyyaw'][:2])
                    self.assertLessEqual(sum(math.hypot(s['dx_m'],s['dy_m']) for s in program['segments']),3.+1e-9)
                    for row in program['segments']:
                        self.assertLessEqual(abs(row['yaw_rad']),math.pi/2+1e-9)
                        self.assertLessEqual(math.hypot(row['dx_m'],row['dy_m']),.3+1e-9)
                        self.assertLessEqual(math.dist(row['target_pose_xyyaw'][:2],ref['base_pose_xyyaw'][:2]),.5+1e-9)

    def test_mixed_semantic_step_is_separated_without_rebasing_endpoint(self):
        ref=reference();row=step(dx_m=.18,dy_m=.12,yaw_deg=15.,arm_cue='left',elbow_delta_deg=20.)
        program=compiler.compile_proposal(proposal([row]),ref)
        self.assertEqual([s['base_type'] for s in program['segments']],['rotate','translate'])
        c,s=math.cos(ref['base_pose_xyyaw'][2]),math.sin(ref['base_pose_xyyaw'][2])
        end=[ref['base_pose_xyyaw'][0]+c*.18-s*.12,ref['base_pose_xyyaw'][1]+s*.18+c*.12,
             ref['base_pose_xyyaw'][2]+math.radians(15.)]
        self.assert_pose(program['segments'][-1]['target_pose_xyyaw'],end)
        self.assertEqual(program['segments'][1]['start_pose_xyyaw'],program['segments'][0]['target_pose_xyyaw'])
        self.assertNotAlmostEqual(program['segments'][1]['dx_m'],.18)

    def test_u_turn_splits_into_two_bounded_quarter_turns(self):
        ref=reference((0.,0.,0.))
        program=compiler.compile_proposal(waypoint_proposal([[-.2,0.]],ref),ref)
        self.assertEqual([s['base_type'] for s in program['segments']],['rotate','rotate','translate'])
        self.assert_pose(program['segments'][-1]['target_pose_xyyaw'][:2],[-.2,0.])
        for row in program['segments'][:2]:self.assertAlmostEqual(abs(row['yaw_rad']),math.pi/2)

    def test_native_positive_elbows_negative_fingers_and_model_scale_match(self):
        ref=reference();row=step(dx_m=0.,arm_cue='both',elbow_delta_deg=25.,hand_cue='both',finger_raw_delta=-32.)
        program=compiler.compile_proposal(proposal([row]),ref);duration=program['segments'][0]['duration_s']
        sample=compiler.sample_segment(program,0,duration/2);frame=compiler.preview_program(program,duration/2)
        self.assertEqual(compiler.active_joints(program),('can0:4','can1:4'))
        for key in ('can0:4','can1:4'):
            self.assertAlmostEqual(sample['arm_delta_rad'][key],math.radians(25.))
            mapping=ref['native_to_model'][key]
            self.assertAlmostEqual(frame['joints'][mapping['joint']],.15+mapping['scale']*math.radians(25.))
        for bus in ('can0','can1'):
            self.assertEqual(sample['hand_delta_raw'][bus][:2],[0.,0.])
            self.assertEqual(sample['hand_delta_raw'][bus][2:],[-32.]*4)
        for t in (0.,duration,duration+1.):
            sample=compiler.sample_segment(program,0,t)
            self.assertTrue(all(v==0 for v in sample['arm_delta_rad'].values()))
            self.assertTrue(all(all(v==0 for v in values) for values in sample['hand_delta_raw'].values()))
        self.assertEqual(compiler.preview_program(program,duration)['joints'],ref['model_joint_positions'])

    def test_hands_alone_require_arm_holding_without_moving_elbows(self):
        program=compiler.compile_proposal(proposal([step(dx_m=0.,hand_cue='right',finger_raw_delta=-20.)]),reference())
        self.assertTrue(program['needs_arms']);self.assertTrue(program['needs_hands'])
        self.assertEqual(compiler.active_joints(program),())

    def test_limb_rates_never_exceed_native_limits(self):
        program=compiler.compile_proposal(proposal([step(dx_m=0.,duration_s=3.,arm_cue='both',elbow_delta_deg=25.,
                                                          hand_cue='both',finger_raw_delta=-32.)]),reference())
        row=program['segments'][0]
        self.assertLessEqual(math.pi*math.radians(25.)/row['duration_s'],.5+1e-10)
        self.assertLessEqual(math.pi*32./row['duration_s'],32.+1e-10)
        for fraction in (.0,.25,.5,.75,1.):
            sample=compiler.sample_segment(program,0,row['duration_s']*fraction)
            self.assertTrue(all(abs(v)<=.5+1e-10 for v in sample['arm_velocity_rad_s'].values()))

    def test_source_inputs_validation_return_and_preview_are_detached(self):
        ref=reference();source=proposal();program=compiler.compile_proposal(source,ref)
        source['motion']['steps'][0]['dx_m']=99.;ref['base_pose_xyyaw'][0]=99.
        self.assertNotEqual(program['segments'][0]['dx_m'],99.)
        validated=compiler.validate_program(program);validated['reference']['base_pose_xyyaw'][0]=99.
        self.assertNotEqual(program['reference']['base_pose_xyyaw'][0],99.)
        frame=compiler.preview_program(program,0.);frame['joints'].clear()
        self.assertTrue(program['reference']['model_joint_positions'])

    def test_program_hash_changes_with_any_bound_reference_or_command(self):
        original=compiler.compile_proposal(proposal(),reference())
        cases=[('title',lambda p:p['source'].update(title='changed')),
               ('pose',lambda p:p['reference']['base_pose_xyyaw'].__setitem__(0,0.)),
               ('mapping',lambda p:p['reference'].update(mapping_sha256='b'*64)),
               ('calibration',lambda p:p['reference']['odometry_config'].update(driver_chassis_radius_m=.245)),
               ('delta',lambda p:p['segments'][0].update(dx_m=.1))]
        for name,change in cases:
            with self.subTest(name=name):
                candidate=copy.deepcopy(original);change(candidate)
                self.assertNotEqual(compiler.program_hash(candidate),original['plan_hash'])
                with self.assertRaises(ValueError):compiler.validate_program(candidate)

    def test_structural_or_semantic_mutation_still_rejected_after_rehash(self):
        original=compiler.compile_proposal(proposal(),reference())
        for change in (lambda p:p.update(extra='arbitrary command'),lambda p:p['segments'][0].update(index=True),
                       lambda p:p['segments'][0].update(base_type='shell'),lambda p:p['segments'][0].update(duration_s=99.),
                       lambda p:p['segments'][0].update(dx_m=.1),lambda p:p.update(needs_arms=True),
                       lambda p:p['limits'].update(command_wheel_speed_m_s=1.)):
            candidate=copy.deepcopy(original);change(candidate);candidate['plan_hash']=compiler.program_hash(candidate)
            with self.assertRaises(ValueError):compiler.validate_program(candidate)

    def test_invalid_config_or_identity_rejected_before_compile(self):
        cases=[lambda r:r['odometry_config'].update(wheel_perimeter_m=math.nan),
               lambda r:r['odometry_config'].update(wheel_perimeter_m=0.),
               lambda r:r['odometry_config'].update(wheel_perimeter_m=True),
               lambda r:r['odometry_config'].update(driver_chassis_radius_m=math.inf),
               lambda r:r['odometry_config'].update(driver_chassis_radius_m=.001),
               lambda r:r['odometry_config'].update(wheel_xy_m=[[0.,0.]]*4),
               lambda r:r['odometry_config'].update(wheel_xy_m=[[math.nan,.175]]*4),
               lambda r:r['odometry_config'].update(calibration_id='other'),
               lambda r:r['odometry_identity'].update(boot_id='other'),
               lambda r:r['odometry_identity'].update(session_id=None),
               lambda r:r['native_to_model']['can0:4'].update(scale=0.),
               lambda r:r['native_to_model']['can0:4'].update(scale=math.nan),
               lambda r:r['hands_raw']['can0'].__setitem__(3,256.),
               lambda r:r['base_pose_xyyaw'].__setitem__(2,math.nan)]
        for change in cases:
            ref=reference();change(ref)
            with self.assertRaises(ValueError):compiler.compile_proposal(proposal(),ref)

    def test_nonfinite_and_unknown_proposal_commands_rejected(self):
        for change in (dict(dx_m=math.nan),dict(dy_m=math.inf),dict(yaw_deg=math.nan),dict(duration_s=True),
                       dict(elbow_delta_deg=26.),dict(finger_raw_delta=-33.),dict(arm_cue='torque'),
                       dict(hand_cue='none',finger_raw_delta=-1.),dict(script='anything')):
            with self.subTest(change=change):
                with self.assertRaises(ValueError):compiler.compile_proposal(proposal([step(**change)]),reference())
        with self.assertRaises(ValueError):compiler.compile_proposal(dict(proposal(),schema_version=True),reference())

    def test_huge_finite_waypoint_is_bounded_before_segment_generation(self):
        ref=reference((0.,0.,0.))
        for points in ([[1e100,0.]],[[1e308,-1e308]],[[1000.,0.]]):
            with self.subTest(points=points):
                with self.assertRaises(ValueError):compiler.compile_proposal(waypoint_proposal(points,ref),ref)

    def test_waypoint_path_origin_count_and_heading_policy_limits(self):
        ref=reference((0.,0.,0.))
        for points,extra in (([[.2,0.]]*257,{}),([[.01,0.]],{}),
                ([[.2,0.]],dict(heading_policy='instant')),([[.2,0.]],dict(speed_m_s=math.inf)),
                ([[.2,0.]],dict(reference_pose_xyyaw=[.011,0.,0.])),
                ([[.2,0.]],dict(reference_odom_identity=dict(ref['odometry_identity'],session_id='other')))):
            with self.subTest(points=points,extra=extra):
                with self.assertRaises(ValueError):compiler.compile_proposal(waypoint_proposal(points,ref,**extra),ref)

    def test_long_route_uses_bounded_segments_without_old_radius_or_three_metre_cap(self):
        ref=reference((0.,0.,0.));points=[[2.,0.],[2.,2.],[0.,2.],[0.,0.]]
        program=compiler.compile_proposal(waypoint_proposal(points,ref),ref)
        self.assertAlmostEqual(sum(math.hypot(s['dx_m'],s['dy_m']) for s in program['segments']),8.)
        self.assertTrue(all(math.hypot(s['dx_m'],s['dy_m'])<=1.+1e-9 for s in program['segments']))
        self.assert_pose(program['segments'][-1]['target_pose_xyyaw'][:2],[0.,0.])
        self.assertIsNone(program['limits']['max_translation_path_m'])
        self.assertEqual(compiler.validate_program(program),program)

    def test_route_cues_match_native_deltas_and_do_not_move_unqualified_joints(self):
        ref=reference((0.,0.,0.))
        program=compiler.compile_proposal(waypoint_proposal([[.5,0.],[.5,.2]],ref,upper_body_cue='gentle_wave'),ref)
        self.assertTrue(program['needs_arms']);self.assertTrue(program['needs_hands'])
        translations=[s for s in program['segments'] if s['base_type']=='translate']
        self.assertEqual([s['arm_cue'] for s in translations],['left','right'])
        for row in program['segments']:
            sample=compiler.sample_segment(program,row['index'],row['duration_s']/2)
            if row['base_type']=='rotate':self.assertTrue(all(v==0 for v in sample['arm_delta_rad'].values()))
            else:
                bus='can0' if row['arm_cue']=='left' else 'can1'
                self.assertAlmostEqual(sample['arm_delta_rad'][bus+':4'],math.radians(25.))
                self.assertEqual(sample['hand_delta_raw'][bus],[0.,0.,-32.,-32.,-32.,-32.])
                frame=compiler.preview_program(program,sum(s['duration_s'] for s in program['segments'][:row['index']])+row['duration_s']/2)
                self.assertFalse(frame['preview_warnings'])
                key=bus+':4';mapping=ref['native_to_model'][key]
                self.assertAlmostEqual(frame['joints'][mapping['joint']],.15+mapping['scale']*math.radians(25.))
            end=compiler.sample_segment(program,row['index'],row['duration_s'])
            self.assertTrue(all(v==0 for v in end['arm_delta_rad'].values()))
        with self.assertRaises(ValueError):compiler.compile_proposal(waypoint_proposal([[.2,0.]],ref,upper_body_cue='free_torque'),ref)

    def test_small_heading_error_after_patrol_does_not_block_next_route(self):
        ref=reference((0.,0.,math.radians(.8)))
        program=compiler.compile_proposal(waypoint_proposal([[.25,0.]],ref),ref)
        self.assertEqual(len(program['segments']),1)
        row=program['segments'][0]
        self.assertEqual(row['base_type'],'translate')
        self.assert_pose(row['target_pose_xyyaw'],[.25,0.,math.radians(.8)])
        self.assertLess(abs(row['dy_m']),.005)

    def test_missing_preview_mapping_is_explicit_warning_not_fake_joint(self):
        ref=reference();ref['native_to_model'].pop('can0:4')
        program=compiler.compile_proposal(proposal([step(dx_m=0.,arm_cue='left',elbow_delta_deg=20.)]),ref)
        frame=compiler.preview_program(program,program['nominal_duration_s']/2)
        self.assertTrue(any('can0:4' in text for text in frame['preview_warnings']))
        self.assertEqual(frame['joints']['can0_4'],ref['model_joint_positions']['can0_4'])

    def test_sampler_rejects_invalid_indices_and_nonfinite_time(self):
        program=compiler.compile_proposal(proposal(),reference())
        for index,time in ((True,0.),(-1,0.),(1,0.),(0,math.nan),(0,math.inf)):
            with self.assertRaises(ValueError):compiler.sample_segment(program,index,time)
        with self.assertRaises(ValueError):compiler.preview_program(program,-1.)


class SpeedContractTests(unittest.TestCase):
    def route(self,speed):
        ref=reference((0.,0.,0.))
        return compiler.compile_proposal(waypoint_proposal([[2.,0.],[2.,.2]],ref,speed_m_s=speed),ref)

    def test_requested_translation_cap_is_pinned_without_raising_rotation_or_presets(self):
        program=self.route(.5)
        self.assertEqual(program['compiler_version'],'4')
        translations=[s for s in program['segments'] if s['base_type']=='translate']
        self.assertEqual(len(translations),3)
        self.assertEqual(translations[-1]['target_pose_xyyaw'][:2],[2.,.2])
        for row in program['segments']:
            self.assertEqual(row['speed_limit_m_s'],.5 if row['base_type']=='translate' else .05)
            self.assertLessEqual(math.hypot(row['dx_m'],row['dy_m']),1.+1e-9)
        self.assertLess(program['nominal_duration_s'],self.route(.05)['nominal_duration_s'])
        preset=compiler.compile_proposal(proposal([step(),step(dx_m=0.)]),reference())
        self.assertEqual([s['speed_limit_m_s'] for s in preset['segments']],[.05,0.])

    def test_speed_is_hash_bound_and_invalid_or_old_compiled_contract_requires_repreview(self):
        original=self.route(.5)
        modified=copy.deepcopy(original);modified['segments'][0]['speed_limit_m_s']=.1
        self.assertNotEqual(compiler.program_hash(modified),original['plan_hash'])
        with self.assertRaises(ValueError):compiler.validate_program(modified)
        for change in (lambda p:p['segments'][0].update(speed_limit_m_s=.50001),
                       lambda p:p['segments'][0].update(speed_limit_m_s=True),
                       lambda p:p['segments'][0].pop('speed_limit_m_s'),
                       lambda p:p.update(compiler_version='2'), lambda p:p.update(compiler_version='3')):
            modified=copy.deepcopy(original);change(modified);modified['plan_hash']=compiler.program_hash(modified)
            with self.assertRaises(ValueError):compiler.validate_program(modified)
        for value in (.50001,.019,True,math.nan,math.inf):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):self.route(value)

    def test_arrival_modes_are_hash_bound_and_cannot_be_changed_in_old_preview(self):
        program = self.route(.15)
        self.assertEqual(program['limits']['navigation_final_position_tolerance_m'], .015)
        self.assertEqual(program['limits']['precision_final_position_tolerance_m'], .005)
        altered = copy.deepcopy(program)
        altered['limits']['navigation_final_position_tolerance_m'] = .02
        self.assertNotEqual(compiler.program_hash(altered), program['plan_hash'])
        altered['plan_hash'] = compiler.program_hash(altered)
        with self.assertRaisesRegex(ValueError, 'Unknown program limits'):
            compiler.validate_program(altered)


if __name__ == '__main__':unittest.main()
