"""Bounded kinematic geometry checks using a tiny model, never full facilities."""
import copy
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import animalroom_validation as validation
import test_animalroom_scene as scene_fixture
mujoco=scene_fixture.mujoco


def mission():
    value=dict(kind='dengo_inspection_mission',start_pose_xyyaw=[1,2,0],
        target=dict(id='target',position=[1,2,-1]),distance_m=.5,duration_s=4.,
        stages=[dict(kind='navigate',duration_s=4.)],scene_sha256='fixture-map')
    value['plan_hash']=validation._hash(value)
    return value


class FixtureRun:
    joint_value=.25
    def __init__(self,plan,initial_joints=None):self.elapsed_s=0.
    @property
    def door_fractions(self):return {'door':.5}
    def frame(self):
        return dict(joints={'finger':self.joint_value},base_pose=dict(
            xyz=[1+self.elapsed_s/8,2,0],quaternion_wxyz=[1,0,0,0]))


@unittest.skipIf(mujoco is None,'Requires existing whole-robot MuJoCo environment')
class GeometryTests(unittest.TestCase):
    def pose(self):
        pose=scene_fixture.OwnershipTests().adapter()
        pose.scene['bounds']=[-5,-5,5,5]
        pose.scene['boxes']=[]
        pose.metadata['scene_sha256']='fixture-map'
        return pose

    def test_validation_uses_private_data_and_preserves_every_live_state(self):
        pose=self.pose();pose.set_door_fraction('door',.8)
        pose.set_environment_time(3.);pose.data.ctrl[:]=.7
        before={key:getattr(pose.data,key).copy() for key in ('qpos','qvel','ctrl','mocap_pos','mocap_quat','xpos')}
        original=pose.data
        with patch('animalroom_mission.InspectionRun',FixtureRun),patch('socket.socket',side_effect=AssertionError('No IPC')):
            report=validation.validate_plan(pose,mission(),max_samples=8)
        self.assertTrue(report['passed'],report)
        self.assertLessEqual(report['evidence']['sample_count'],8)
        self.assertFalse(report['dynamics_validated'])
        self.assertFalse(report['hardware_execution_eligible'])
        self.assertIs(pose.data,original)
        for key,value in before.items():self.assertEqual(getattr(pose.data,key).tolist(),value.tolist(),key)
        self.assertEqual(pose.data.time,3.)

    def test_collision_and_range_violations_are_evidenced(self):
        pose=self.pose()
        pose.scene['boxes']=[dict(id='cage',center=[1.4,2,.3],size=[.1,.1,.5])]
        with patch('animalroom_mission.InspectionRun',FixtureRun),patch.object(FixtureRun,'joint_value',1.5):
            report=validation.validate_plan(pose,mission(),8)
        self.assertFalse(report['passed'])
        self.assertIn('finger',report['evidence']['joint_range_violations'])
        self.assertEqual(report['evidence']['collision_candidates'][0]['map_box'],'cage')

    def test_runtime_obstacles_are_atomic_copied_and_screened(self):
        pose=self.pose();items=[dict(id='cart',x=1.3,y=2.,radius_m=.1)]
        pose.set_obstacles(items);items[0]['x']=99
        self.assertEqual(pose.obstacles[0]['x'],1.3)
        with self.assertRaises(ValueError):pose.set_obstacles([dict(id='cart',x=math.nan,y=0.,radius_m=.1)])
        self.assertEqual(pose.obstacles[0]['x'],1.3)
        with patch('animalroom_mission.InspectionRun',FixtureRun):report=validation.validate_plan(pose,mission(),8)
        self.assertFalse(report['passed'])
        self.assertTrue(any(h['map_box']=='obstacle/cart' for h in report['evidence']['collision_candidates']))

    def test_wrong_map_and_invalid_hash_return_blockers_without_mutation(self):
        pose=self.pose();plan=mission();plan['scene_sha256']='wrong'
        plan['plan_hash']=validation._hash({k:v for k,v in plan.items() if k!='plan_hash'})
        with patch('animalroom_mission.InspectionRun',side_effect=AssertionError('Must fail before replay')):
            report=validation.validate_plan(pose,plan,8)
        self.assertFalse(report['passed']);self.assertIn('map differs',report['blockers'][0])

    def test_patrol_multiple_legs_budget_and_camera_uncalibrated(self):
        pose=self.pose();leg=mission()
        plan=dict(kind='dengo_patrol_mission',legs=[leg,copy.deepcopy(leg)],scene_sha256='fixture-map')
        plan['plan_hash']=validation._hash(plan)
        with patch('animalroom_mission.InspectionRun',FixtureRun):report=validation.validate_plan(pose,plan,8)
        self.assertTrue(report['passed'],report)
        self.assertEqual(len(report['evidence']['camera_views']),2)
        self.assertTrue(all(not v['calibrated'] for v in report['evidence']['camera_views']))

    def test_sensor_assembly_does_not_occlude_its_own_ray_but_wall_does(self):
        xml=scene_fixture.FIXTURE.replace('<camera name="robot/dengo_left_estimated" fovy="70"/>',
            '''<body name="robot/zed2i_mount_link" pos="0 0 1">
            <geom name="robot/zed2i_camera_glass" type="box" pos="0 0 -.003" size=".05 .05 .001" rgba="1 1 1 .25"/>
            <body name="robot/zed2i_left_optical_frame"><camera name="robot/dengo_left_estimated" fovy="70"/></body></body>''')
        xml=xml.replace('<worldbody>','<worldbody><geom name="real_wall" pos="1 2 .5" type="box" size=".2 .2 .05"/>')
        pose=scene_fixture.OwnershipTests().adapter(xml)
        result=validation._camera_view(pose,dict(id='target',position=[1,2,-1]))
        self.assertEqual(result['center_ray_hit_geom'],'real_wall')
        self.assertEqual(result['excluded_sensor_assembly'],'robot/zed2i_mount_link')
        self.assertTrue(result['center_ray_interrupted'])
        self.assertFalse(result['physical_visibility_verified'])

    def test_arm_motion_padding_does_not_expand_base_and_yaw_uses_actual_reach(self):
        low=np.array([[-.3,-.3,.1],[-.1,-.1,1.]])
        high=np.array([[.3,.3,.5],[.1,.1,1.2]])
        previous=dict(joints={'openarm_right_joint4':0.},base_pose=dict(xyz=[0,0,0],quaternion_wxyz=[1,0,0,0]))
        frame=copy.deepcopy(previous);frame['joints']['openarm_right_joint4']=.5
        pad=validation._sweep_padding(low,high,frame,low,high,previous,[[],['openarm_right_joint4']])
        self.assertAlmostEqual(pad[0],.01)
        self.assertGreater(pad[1],pad[0])
        frame=copy.deepcopy(previous);angle=math.pi/4
        frame['base_pose']['quaternion_wxyz']=[math.cos(angle/2),0,0,math.sin(angle/2)]
        pad=validation._sweep_padding(low,high,frame,low,high,previous,[[],[]])
        self.assertAlmostEqual(pad[0],.01+math.hypot(.3,.3)*(1-math.cos(angle/2)))
        self.assertLess(pad[0],.05)

    def test_sample_cap_keeps_stage_boundaries_and_does_not_cut_corners(self):
        plan=mission();plan['stages']=[dict(kind='navigate',duration_s=1.1),
            dict(kind='turn',duration_s=1.3),dict(kind='navigate',duration_s=1.6)]
        plan['distance_m']=20
        schedule,capped=validation._sample_schedule([plan],8)
        self.assertTrue(capped)
        self.assertIn((0,1.1),schedule)
        self.assertTrue(any(index==0 and abs(t-2.4)<1e-10 for index,t in schedule))


if __name__=='__main__':unittest.main()
