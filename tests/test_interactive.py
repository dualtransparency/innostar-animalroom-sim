"""Current mission restart, scene graph, camera and recording contracts."""
import io,json,math,tempfile,unittest
from pathlib import Path
from contextlib import redirect_stdout
from unittest.mock import patch
import numpy as np
import mujoco
from sim.agents import MapAgent,PathAgent,Pose
from sim.mission_options import resolve_mission,RestartRequest
from sim.scene_graph_view import SceneGraphView
from sim.window_recording import WindowRecording
from sim.run_inspection import set_main_camera,main
ROOT=Path(__file__).resolve().parents[1]

class MissionOptionsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=json.loads((ROOT/'assets/scene.json').read_text());cls.world=MapAgent(cls.scene,robot_radius=.45)
    def test_all_room_priorities_and_all_safe_door_spawns(self):
        planner=PathAgent(self.world)
        for room in ['W321','W322','W323']:
            for door in [None]+[d['id'] for d in self.scene['doors']]:
                spawn,targets=resolve_mission(self.scene,self.world,first_room=room,start_door=door)
                self.assertEqual(targets[0]['room_id'],room);self.assertTrue(targets[0]['cage_id'].endswith('-1'))
                self.assertEqual(len({t['compartment_id'] for t in targets}),164)
                self.assertTrue(planner.plan(spawn[:2],targets[0]['approach'][:2]))
    def test_scope_filters_and_invalid_options(self):
        spawn,targets=resolve_mission(self.scene,self.world,scope='room',first_room='W321',start_door='D-W321')
        self.assertEqual(len(targets),44)
        door=next(d for d in self.scene['doors'] if d['id']=='D-W321')
        np.testing.assert_allclose(spawn,[door['center'][0]-.9,door['center'][1],0])
        for options in [dict(first_room='W999'),dict(start_door='D-NO'),dict(scope='room'),dict(first_room='W321',rooms=['W323'])]:
            with self.assertRaises(ValueError):resolve_mission(self.scene,self.world,**options)

class SceneGraphTests(unittest.TestCase):
    def setUp(self):self.graph=SceneGraphView(json.loads((ROOT/'assets/scene_graph.json').read_text()))
    def test_real_ids_highlights_pan_zoom_and_focus(self):
        g=self.graph;g.set_context(current='W321-R-D-1',next_node='W321-R-U-1',target='W321-R-D-1',next_target='W321-R-U-1',space='W321')
        im=g.render(364,180);self.assertEqual(im.shape,(180,364,3))
        self.assertIn('SIM-W321-R-D-1',g.visible);self.assertIn('OBS-W321-R-U-1',g.visible)
        self.assertTrue(g.visible<=g.nodes.keys())
        center=g.center.copy();g.pan(30,-10);self.assertFalse(g.auto_focus);self.assertFalse(np.allclose(g.center,center))
        cursor=np.array([70,40]);before=g.center+(cursor-np.array(g.size)/2)/g.zoom
        g.zoom_at(2,*cursor);after=g.center+(cursor-np.array(g.size)/2)/g.zoom
        np.testing.assert_allclose(before,after)
        g.focus();g.render(364,180);self.assertTrue(g.auto_focus)
        n=g.current;px,py=g.screen(n);self.assertEqual(g.pick(px,py),n)
    def test_all_nodes_and_door_context(self):
        g=self.graph;g.set_context(current='D-W321',next_node='W321-R-D-1',target='W321-R-D-1',space='W307')
        g.render(364,180);self.assertIn('D-W321',g.visible);self.assertIn('W321',g.visible)
        g.show_all();g.render(364,180);self.assertEqual(len(g.visible),604);self.assertFalse(g.auto_focus)
        g.focus();g.render(364,180);self.assertGreater(g.zoom,.004)
        g.toggle_full();self.assertFalse(g.full)

class CameraAndRecordingTests(unittest.TestCase):
    def test_front_camera_faces_robot_and_tracks_heading(self):
        model=mujoco.MjModel.from_xml_path(str(ROOT/'robot/mobile_aloha.xml'));data=mujoco.MjData(model);mujoco.mj_forward(model,data)
        camera=mujoco.MjvCamera();overview=mujoco.MjvCamera();scene=mujoco.MjvScene(model,maxgeom=5000)
        for yaw in [0,math.pi/2,-1.3]:
            pose=Pose(3,4,yaw);set_main_camera(camera,'front',pose,overview,True)
            mujoco.mjv_updateScene(model,data,mujoco.MjvOption(),None,camera,mujoco.mjtCatBit.mjCAT_ALL,scene)
            midpoint=(scene.camera[0].pos+scene.camera[1].pos)/2
            direction=midpoint[:2]-pose.xy;direction/=np.linalg.norm(direction)
            np.testing.assert_allclose(direction,[math.cos(yaw),math.sin(yaw)],atol=1e-6)
    def test_recording_frames_resize_duration_and_sidecar(self):
        import imageio.v2 as imageio
        with tempfile.TemporaryDirectory() as folder:
            recorder=WindowRecording(folder,fps=10);recorder.start(now=100.)
            recorder.append(np.full((100,160,3),[210,30,40],np.uint8),0.,now=100.)
            recorder.append(np.full((200,160,3),[30,210,40],np.uint8),.2,now=100.55)
            path=recorder.stop();metadata=json.loads(path.with_suffix('.json').read_text())
            self.assertEqual(metadata['frames'],6);self.assertEqual(metadata['size'],[160,100])
            reader=imageio.get_reader(str(path));self.assertEqual(reader.count_frames(),6)
            self.assertEqual(reader.get_data(5).shape,(100,160,3));reader.close()

class RestartIntegrationTests(unittest.TestCase):
    def test_restart_while_paused_saves_old_run_and_returns_new_options(self):
        class Controls:
            alive=True
            def __init__(self,*a,**k):self.frame=0
            def set_joint_state(self,*a):pass
            def set_night(self,*a):pass
            def close(self):pass
            def poll_controls(self):
                self.frame+=1
                return dict(mode='auto',paused=True,camera_follow=True,twist=(0.,0.),joint_targets={},
                    restart=dict(first_room='W321',start_door='D-W321',scope='room',ui=True))
        with tempfile.TemporaryDirectory() as folder:
            with patch('sim.multimodal.MultiModalSensors',Controls),redirect_stdout(io.StringIO()):
                request=main(['--headless','--capture-evidence','--max-targets','1','--output',folder])
            self.assertIsInstance(request,RestartRequest)
            result=json.loads((Path(folder)/'inspection_results.json').read_text())
            self.assertEqual(result['status'],'restarted');self.assertEqual(result['simulation_time_s'],0)
            self.assertFalse(result['failures']);self.assertEqual(request.options['first_room'],'W321')

if __name__=='__main__':unittest.main()
