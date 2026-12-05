"""Measured rigid registration and compiler-shaped export; no robot interfaces."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import animalroom_registration as reg
from motion_program import compile_proposal


IDENTITY=dict(boot_id='fixture-boot',session_id='fixture-session',calibration_id='fixture-calibration')


def measured():
    return reg.fit_registration([[10,20],[10,21],[9,20]],[[0,0],[1,0],[0,1]],
        dict(survey_id='measured-fixture',survey_verified=True,source_values_verified=True,
             map_revision='fixture-map-v1',map_sha256='a'*64,odometry_identity=IDENTITY))


def mission(points=None):
    value=dict(schema_version=1,kind='dengo_inspection_mission',source_revision='fixture-map-v1',
        scene_sha256='a'*64,start_pose_xyyaw=[10,20,math.pi/2],goal_pose_xyyaw=[10,22,math.pi/2],
        target=dict(id='cage-1',room_id='room-1',cage_id='cage-1',compartment_id='upper'),
        waypoints_xy_m=points or [[10,20],[10,21],[10,22]],speed_m_s=.2,dwell_s=10,
        gesture=True,crossed_door_ids=['door-1'])
    value['plan_hash']=reg._hash(value)
    return value


def localization():
    return dict(pose_xyyaw=[0.,0.,0.],captured_unix_s=100.,odometry_identity=IDENTITY,
                source_values_verified=True)


def geometry(plan,passed=True):
    value=dict(plan_hash=plan['plan_hash'],map_sha256=plan['scene_sha256'],model_sha256='b'*64,
               passed=passed,dynamics_validated=False)
    value['report_hash']=reg._hash(value)
    return value


def reference(pose):
    return dict(boot_id=IDENTITY['boot_id'],odometry_identity=IDENTITY,
        odometry_config=dict(wheel_perimeter_m=.64,driver_chassis_radius_m=.24,
            wheel_xy_m=[[.173,.173],[.173,-.173],[-.173,.173],[-.173,-.173]],
            calibration_id=IDENTITY['calibration_id']),base_pose_xyyaw=pose,
        native_arm_positions={},hands_raw={},model_joint_positions={},native_to_model={},
        mapping_sha256='b'*64,captured_monotonic_s=10.)


class RegistrationTests(unittest.TestCase):
    def test_rigid_fit_rotates_poses_and_inverse_without_scale(self):
        fitted=measured()
        self.assertAlmostEqual(fitted['yaw_rad'],math.pi/2)
        self.assertEqual(fitted['translation_xy_m'],[10.,20.])
        self.assertAlmostEqual(fitted['rms_error_m'],0.)
        self.assertEqual(fitted['scale'],1.)
        transformed=reg.transform_pose(fitted,[11.,22.,math.pi])
        for a,b in zip(transformed,[2.,-1.,math.pi/2]):self.assertAlmostEqual(a,b)
        for a,b in zip(reg.transform_pose(fitted,transformed,'odom_to_map'),[11.,22.,math.pi]):
            self.assertAlmostEqual(a,b)

    def test_scale_mismatch_is_residual_not_fitted_away(self):
        fitted=reg.fit_registration([[0,0],[2,0],[0,2]],[[0,0],[1,0],[0,1]])
        self.assertEqual(fitted['scale'],1.)
        self.assertGreater(fitted['rms_error_m'],.5)
        self.assertFalse(reg.qualify_registration(fitted,None,now_s=100.)['qualified'])

    def test_invalid_points_and_tampered_transform_rejected(self):
        for a,b in [([[0,0]],[[0,0]]),([[0,0],[0,0]],[[0,0],[1,0]]),
                    ([[0,0],[math.nan,1]],[[0,0],[1,0]])]:
            with self.assertRaises(ValueError):reg.fit_registration(a,b)
        fitted=measured();fitted['yaw_rad']=0.
        fitted['registration_hash']=reg._hash({k:v for k,v in fitted.items() if k!='registration_hash'})
        with self.assertRaisesRegex(ValueError,'differs'):reg.validate_registration(fitted)

    def test_qualification_requires_identity_freshness_and_source_attestations(self):
        fitted=measured();loc=localization()
        self.assertTrue(reg.qualify_registration(fitted,loc,now_s=101.,map_sha256='a'*64,map_revision='fixture-map-v1')['qualified'])
        for changed in [dict(captured_unix_s=80.),dict(captured_unix_s=102.),
                        dict(source_values_verified=False),dict(odometry_identity={**IDENTITY,'session_id':'other'})]:
            self.assertFalse(reg.qualify_registration(fitted,{**loc,**changed},now_s=101.)['qualified'])
        self.assertFalse(reg.qualify_registration(fitted,loc,now_s=101.,map_sha256='wrong')['qualified'])

    def test_template_is_explicitly_unverified_and_can_be_loaded_when_completed(self):
        template=reg.registration_template('dog')
        self.assertFalse(template['metadata']['source_values_verified'])
        self.assertFalse(template['localization']['source_values_verified'])
        template.update(map_points_xy_m=measured()['map_points_xy_m'],odom_points_xy_m=measured()['odom_points_xy_m'])
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'survey.json';path.write_text(json.dumps(template))
            fitted=reg.load_registration(path)
            self.assertFalse(reg.qualify_registration(fitted,reg.load_localization(path),now_s=101.)['qualified'])

    def test_atomic_save_round_trip_and_runtime_paths_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'registration.json'
            reg.save_registration(path,measured())
            self.assertEqual(reg.load_registration(path),measured())
            self.assertEqual(list(Path(folder).glob('*.tmp')),[])
        for path in ['/run/dengo/route.json','/dev/null','/proc/test.json','/sys/test.json']:
            with self.assertRaises(ValueError):reg.save_registration(path,measured())

    def test_export_rotated_waypoints_compile_and_preserve_semantics(self):
        plan=mission()
        with patch('socket.socket',side_effect=AssertionError('No IPC')):
            result=reg.export_mission_proposals(plan,measured(),localization(),now_s=101.,validation_report=geometry(plan))
        self.assertTrue(result['qualification']['qualified'])
        self.assertFalse(result['hardware_execution_eligible'])
        self.assertFalse(result['dispatched'])
        self.assertEqual(result['target_ids'],['cage-1'])
        self.assertEqual(result['proposals'][0]['compartment_id'],'upper')
        proposal=result['proposals'][0]['proposal']
        self.assertAlmostEqual(proposal['motion']['points_xy_m'][-1][0],2.)
        self.assertAlmostEqual(proposal['motion']['points_xy_m'][-1][1],0.)
        program=compile_proposal(proposal,reference(proposal['motion']['reference_pose_xyyaw']))
        self.assertFalse(program['needs_arms'])
        self.assertAlmostEqual(program['segments'][-1]['target_pose_xyyaw'][0],2.)
        self.assertIn('arm_hand_gesture',result['unsupported_execution'])

    def test_export_chunks_bound_existing_compiler_and_require_fresh_references(self):
        plan=mission([[10,20],[10,160]])
        result=reg.export_mission_proposals(plan,measured(),localization(),now_s=101.,validation_report=geometry(plan))
        self.assertGreater(len(result['proposals']),1)
        for entry in result['proposals']:
            proposal=entry['proposal']
            program=compile_proposal(proposal,reference(proposal['motion']['reference_pose_xyyaw']))
            self.assertLessEqual(len(program['segments']),256)
            self.assertTrue(entry['requires_fresh_reference'])

    def test_missing_registration_or_unbound_geometry_exports_blocked_review(self):
        plan=mission()
        result=reg.export_mission_proposals(plan,None,{},validation_report=geometry(plan))
        self.assertFalse(result['qualification']['qualified']);self.assertEqual(result['proposals'],[])
        report=geometry(plan);report['plan_hash']='wrong'
        result=reg.export_mission_proposals(plan,measured(),localization(),now_s=101.,validation_report=report)
        self.assertFalse(result['qualification']['qualified'])


if __name__=='__main__':unittest.main()
