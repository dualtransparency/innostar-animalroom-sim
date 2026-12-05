"""Gaze frame composition and uninterrupted simulation-time dwell contract."""
import json
import math
from pathlib import Path
import unittest
import numpy as np
from sim.agents import Pose, NavigationAgent
from sim.gaze import GazeAgent, DwellTimer, rz, tilt_rotation, camera_self_occluded

class GazeTests(unittest.TestCase):
    def setUp(self):
        spec=json.loads((Path(__file__).resolve().parents[1]/'robot/robot_spec.json').read_text())
        self.gaze=GazeAgent(spec)
        self.joints={'torso_lift':1.,'head_pan':0.,'head_tilt':0.}

    def test_side_target_uses_head_not_base(self):
        commands,omega,_=self.gaze.command(Pose(0,0,0),[.3,1.5,1.8],self.joints)
        self.assertEqual(omega,0.)
        self.assertGreater(commands['head_pan'],1.)
        self.assertEqual(commands['torso_lift'],1.25)
        self.assertTrue(self.gaze.command(Pose(0,0,0),[.3,1.5,1.8],commands)[2])

    def test_chassis_rotation_composes_with_gimbal(self):
        target=np.array([.5,1.8,1.2])
        a=self.gaze.command(Pose(0,0,0),target,self.joints)[0]
        yaw=.71;origin=np.array([2.,-3.,0])
        b=self.gaze.command(Pose(2,-3,yaw),origin+rz(yaw)@target,self.joints)[0]
        for joint in a:self.assertAlmostEqual(a[joint],b[joint],places=8)

    def test_extrinsic_optical_axis_points_to_target(self):
        for target in ([.5,1.8,.6],[.2,-1.6,1.85]):
            c,_,_=self.gaze.command(Pose(0,0,0),target,self.joints)
            rotation=rz(c['head_pan'])@tilt_rotation(c['head_tilt'])
            camera=self.gaze.pivot+[0,0,c['torso_lift']]+rz(c['head_pan'])@self.gaze.pan_to_tilt+rotation@self.gaze.offset
            ray=np.asarray(target)-camera;ray/=np.linalg.norm(ray)
            self.assertGreater(float(ray@rotation[:,0]),.99999)

    def test_rear_target_requests_limited_base_correction(self):
        _,omega,ready=self.gaze.command(Pose(0,0,0),[-2,0,1.2],self.joints)
        self.assertGreater(abs(omega),0.)
        self.assertLessEqual(abs(omega),.5)
        self.assertFalse(ready)

    def test_arrival_does_not_force_cage_facing_yaw(self):
        nav=NavigationAgent([np.array([0,0])],None)
        self.assertEqual(nav.command(Pose(0,0,math.pi)),(0,0,True))

    def test_arrival_hysteresis_tolerates_small_localization_correction(self):
        nav=NavigationAgent([np.array([0,0])],None)
        self.assertTrue(nav.command(Pose(.099,0,0))[2])
        self.assertTrue(nav.command(Pose(.101,0,0))[2])
        self.assertTrue(nav.command(Pose(.15,0,0))[2])
        self.assertFalse(nav.command(Pose(.19,0,0))[2])

    def test_occluded_side_view_requests_base_correction(self):
        _,omega,ready=self.gaze.command(Pose(0,0,0),[1,1,1.2],self.joints,True)
        self.assertGreater(abs(omega),0.)
        self.assertFalse(ready)

    def test_camera_lens_does_not_falsely_occlude_itself(self):
        import mujoco
        path=Path(__file__).resolve().parents[1]/'robot/mobile_aloha.xml'
        model=mujoco.MjModel.from_xml_path(str(path));data=mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model,data,model.key('neutral_pose').id)
        camera=model.camera('zed_left').id
        data.qpos[model.joint('torso_lift').qposadr[0]]=.2
        group=np.array([1,1,1,0,1,1],dtype=np.uint8)
        for angle in np.linspace(-1.19,-1.18,20):
            data.qpos[model.joint('head_pan').qposadr[0]]=angle
            mujoco.mj_forward(model,data)
            self.assertFalse(camera_self_occluded(model,data,camera,set(range(model.ngeom)),group))

    def test_thirty_continuous_seconds_required(self):
        timer=DwellTimer(30)
        self.assertEqual(timer.update(10,True),(0.,False))
        self.assertFalse(timer.update(39.99,True)[1])
        self.assertTrue(timer.update(40,True)[1])
        self.assertEqual(timer.update(41,False),(0.,False))
        timer.update(42,True)
        self.assertFalse(timer.update(71,True)[1])
        self.assertTrue(timer.update(72,True)[1])
        timer.reset();self.assertIsNone(timer.start)

if __name__=='__main__':unittest.main()
