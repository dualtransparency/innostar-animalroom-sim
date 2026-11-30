"""Current contracts: bounded 6D motion, economical ordering, smooth lift and IR/GT."""
import json
from pathlib import Path
import unittest
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
from sim.animal_motion import AnimalMotion, slerp
from sim.agents import TaskAgent, Pose
from sim.gaze import GazeAgent, LiftMotionProfile
from sim.multimodal import MultiModalSensors, project

ROOT=Path(__file__).resolve().parents[1]

class MotionPlanningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.scene=json.loads((ROOT/'assets/scene.json').read_text())
    def test_random_initial_pose_reproducible_and_seed_changes_it(self):
        a=AnimalMotion(None,self.scene,seed=14);b=AnimalMotion(None,self.scene,seed=14);c=AnimalMotion(None,self.scene,seed=15)
        np.testing.assert_array_equal(a.positions,b.positions)
        np.testing.assert_array_equal(a.quaternions,b.quaternions)
        self.assertGreater(np.max(np.abs(a.positions-c.positions)),.05)
        self.assertGreater(np.max(np.abs(a.quaternions-c.quaternions)),.2)
    def test_six_dof_motion_is_smooth_and_stays_in_all_compartments(self):
        motion=AnimalMotion(None,self.scene,seed=8);previous=motion.positions.copy();start=motion.quaternions.copy()
        for now in np.arange(.02,12,.02):
            p,q=motion.sample(now);rot=Rotation.from_quat(np.roll(q,-1,axis=1)).as_matrix()
            corners=np.einsum('nij,nkj->nki',rot,motion.corners)+p[:,None,:]
            self.assertTrue(np.all(corners>=motion.lo[:,None,:]))
            self.assertTrue(np.all(corners<=motion.hi[:,None,:]))
            self.assertLess(np.linalg.norm(p-previous,axis=1).max(),.015)
            previous=p
        self.assertGreater(np.max(np.abs(q-start)),.2)
        self.assertGreater(np.std(q[:,1]),.01);self.assertGreater(np.std(q[:,2]),.01)
    def test_lift_conscious_order_halves_vertical_travel(self):
        targets=TaskAgent(self.scene,self.scene['robot_spawn']).targets
        heights=[.7]+[t['position'][2] for t in targets]
        self.assertEqual(len(targets),164)
        self.assertAlmostEqual(float(np.abs(np.diff(heights)).sum()),82.)
        self.assertEqual([t['compartment_id'].split('-')[2] for t in targets[:8]],['D','U','U','D','D','U','U','D'])
    def test_lift_cruises_at_constant_speed_without_overshoot(self):
        profile=LiftMotionProfile(.2,.12,.4);p=[];v=[]
        for _ in range(6000):
            p.append(profile.step(1.2,.002));v.append(profile.velocity)
        self.assertLessEqual(max(p),1.2+1e-10)
        self.assertLessEqual(max(np.abs(v)),.12000001)
        self.assertLessEqual(max(np.abs(np.diff(v))),.00080001)
        np.testing.assert_allclose(np.diff(p[600:2500])/.002,.12,atol=1e-8)
        self.assertAlmostEqual(p[-1],1.2)
    def test_projection_matches_optical_convention(self):
        uv,z=project([[0,0,-2],[1,0,-2],[0,1,-2]],[0,0,0],np.eye(3),640,360,70)
        np.testing.assert_allclose(uv[0],[320,180]);self.assertGreater(uv[1,0],320);self.assertLess(uv[2,1],180)
        np.testing.assert_array_equal(z,[2,2,2])

class MultimodalRenderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=mujoco.MjModel.from_xml_path(str(ROOT/'assets/animalroom.xml'))
        cls.scene=json.loads((ROOT/'assets/scene.json').read_text());cls.spec=json.loads((ROOT/'robot/robot_spec.json').read_text())
    def setUp(self):
        self.data=mujoco.MjData(self.model);mujoco.mj_resetDataKeyframe(self.model,self.data,0)
        target=self.scene['inspection_targets'][0];x,y,yaw=target['approach']
        for n,value in zip(self.spec['base_joints'],[x,y,yaw]):self.data.joint(n).qpos[0]=value
        commands=GazeAgent(self.spec).command(Pose(x,y,yaw),target['position'],dict(torso_lift=.2,head_pan=0,head_tilt=0))[0]
        for n,value in commands.items():self.data.joint(n).qpos[0]=value
        self.motion=AnimalMotion(self.model,self.scene);self.motion.update(self.data,0.);mujoco.mj_forward(self.model,self.data)
        self.sensors=MultiModalSensors(self.model,self.scene,gui=False,width=320,height=180,thermal={'noise_std_c':0.})
    def tearDown(self):self.sensors.set_night(False);self.sensors.close()
    def test_gt_boxes_and_6d_landmarks_follow_the_moving_animal(self):
        first=self.sensors.capture_modalities(self.model,self.data)
        self.assertTrue(first['annotations'])
        for label in first['annotations']:
            x0,y0,x1,y1=label['bbox_xyxy'];self.assertTrue(0<=x0<=x1<320 and 0<=y0<=y1<180)
            self.assertEqual(len(label['keypoints']),16)
        self.motion.update(self.data,3.);mujoco.mj_forward(self.model,self.data)
        second=self.sensors.capture_modalities(self.model,self.data)
        self.assertGreater(np.abs(first['rgb'].astype(float)-second['rgb']).mean(),.5)
        self.assertGreater(np.abs(first['depth_m']-second['depth_m']).mean(),.001)
        a={v['animal_id']:v for v in first['annotations']};b={v['animal_id']:v for v in second['annotations']}
        common=next(iter(a.keys()&b.keys()))
        self.assertNotEqual(a[common]['pose_world'],b[common]['pose_world'])
    def test_night_darkens_rgb_but_not_synthetic_lwir(self):
        day=self.sensors.capture_modalities(self.model,self.data);self.sensors.set_night(True)
        night=self.sensors.capture_modalities(self.model,self.data)
        self.assertLess(night['rgb'].mean(),day['rgb'].mean()*.65)
        np.testing.assert_allclose(night['thermal_apparent_c'],day['thermal_apparent_c'],equal_nan=True)
        t=day['thermal_apparent_c'];self.assertGreater(np.nanmax(t),30.);self.assertLess(np.nanmax(t),35.1)
        self.assertTrue(day['thermal_metadata']['not_body_temperature'])
    def test_no_animal_joint_or_keyframe_animation(self):
        self.assertEqual(self.model.nmocap,164);self.assertEqual(self.model.nq,31)
        for item in self.scene['animal_instances']:self.assertEqual(self.model.body(item['id']).jntnum[0],0)

if __name__=='__main__':unittest.main()
