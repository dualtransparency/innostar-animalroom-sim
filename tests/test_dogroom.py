"""Separate dog assets, mirrored portals, animal envelopes and semantic plans."""
import json,math,unittest
from pathlib import Path
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
from sim.agents import MapAgent,PathAgent,Pose
from sim.mission_options import resolve_mission
from sim.doors import DoorSystem,PortalNavigator,door_frame
from sim.animal_motion import AnimalMotion
from sim.scene_graph_view import SceneGraphView

ROOT=Path(__file__).resolve().parents[1]

class DogRoomTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=json.loads((ROOT/'assets/dogroom/scene.json').read_text())
        cls.graph=json.loads((ROOT/'assets/dogroom/scene_graph.json').read_text())
        cls.model=mujoco.MjModel.from_xml_path(str(ROOT/'assets/dogroom/dogroom.xml'))
        cls.world=MapAgent(cls.scene,robot_radius=.45);cls.planner=PathAgent(cls.world)

    def test_counts_dimensions_and_references(self):
        nodes={n['id']:n for n in self.graph['nodes']}
        self.assertEqual(len(nodes),len(self.graph['nodes']))
        self.assertEqual({r['id'] for r in self.scene['rooms']},{'1307','1308','1309','1310'})
        self.assertEqual(sum(n['type']=='cage_unit' for n in nodes.values()),40)
        self.assertEqual(len(self.scene['inspection_targets']),80)
        self.assertEqual(self.model.nmocap,80)
        self.assertEqual(len([l for l in self.scene['labels'] if l.get('physical_plate')]),120)
        for e in self.graph['edges']:self.assertIn(e['source'],nodes);self.assertIn(e['target'],nodes)
        for n in nodes.values():
            if n['type']=='cage_unit':self.assertEqual(n['dimensions'],[1.08,.93,2.24])
        for r in self.scene['rooms']:
            self.assertAlmostEqual(r['bounds'][2]-r['bounds'][0],7.5)
            self.assertAlmostEqual(r['length_extension_m'],1.9736)
            self.assertEqual(sum(t['room_id']==r['id'] for t in self.scene['inspection_targets']),20)

    def test_all_door_start_and_room_options(self):
        for room in self.scene['rooms']:
            for did in [None]+[d['id'] for d in self.scene['doors']]:
                spawn,targets=resolve_mission(self.scene,self.world,first_room=room['id'],start_door=did)
                self.assertEqual(targets[0]['room_id'],room['id'])
                self.assertTrue(targets[0]['cage_id'].endswith('-1'))
                self.assertEqual(len({t['compartment_id'] for t in targets}),80)
                self.assertTrue(self.planner.plan(spawn[:2],targets[0]['approach'][:2]))
            _,targets=resolve_mission(self.scene,self.world,first_room=room['id'],scope='room')
            self.assertEqual(len(targets),20)

    def test_mirrored_door_feedback_and_staging(self):
        data=mujoco.MjData(self.model);mujoco.mj_resetDataKeyframe(self.model,data,0)
        for name,v in zip(['base_x','base_y','base_yaw'],self.scene['robot_spawn']):data.joint(name).qpos[0]=v
        system=DoorSystem(self.model,data,self.scene);safe=Pose(-20,-20,0)
        try:
            for d in self.scene['doors']:
                self.assertEqual(system.status(d['id'])['state'],'CLOSED')
                self.assertFalse(system.clear(d['id'],Pose(*d['center'],0)))
                n=door_frame(d)[:,0];center=np.array(d['center'])
                outside=center-.9*n;inside=center+2.25*n
                for p in [outside,inside]:
                    self.assertTrue(self.world.free(self.world.cell(p)),(d['id'],p))
                    self.assertTrue(system.clear(d['id'],Pose(*p,0)))
                nav=PortalNavigator(self.planner,system,outside,inside)
                self.assertEqual(nav.crossings,[(d['id'],1)])
                nav=PortalNavigator(self.planner,system,inside,outside)
                self.assertEqual(nav.crossings,[(d['id'],-1)])
                system.request(d['id'],'OPEN',safe)
            for _ in range(3000):system.step(.002,safe);mujoco.mj_step(self.model,data)
            for d in self.scene['doors']:
                self.assertEqual(system.status(d['id'])['state'],'OPEN',d['id']);system.request(d['id'],'CLOSE',safe)
            for _ in range(3000):system.step(.002,safe);mujoco.mj_step(self.model,data)
            for d in self.scene['doors']:self.assertEqual(system.status(d['id'])['state'],'CLOSED',d['id'])
            self.assertEqual(sum(w.number for w in data.warning),0)
        finally:system.close()

    def test_beagle_smooth_six_dof_stays_in_cage(self):
        motion=AnimalMotion(None,self.scene);initial=motion.positions.copy();initial_q=motion.quaternions.copy()
        for t in np.linspace(0,120,241):
            p,q=motion.sample(t)
            rot=Rotation.from_quat(np.roll(q,-1,axis=1)).as_matrix()
            corners=np.einsum('nij,nkj->nki',rot,motion.corners)+p[:,None,:]
            self.assertTrue(np.all(corners>=motion.lo[:,None,:]-.00001))
            self.assertTrue(np.all(corners<=motion.hi[:,None,:]+.00001))
        self.assertFalse(np.allclose(initial,p));self.assertFalse(np.allclose(initial_q,q))
        for a in self.scene['animal_instances']:
            self.assertEqual(a['species'],'beagle');self.assertEqual(len(a['skeleton_local']),19)
        a=motion.sample(120.)[0];b=motion.sample(120.001)[0]
        self.assertLess(np.max(np.linalg.norm(b-a,axis=1)),.002)

    def test_graph_and_observation_range(self):
        g=SceneGraphView(self.graph)
        g.set_context(current='1308-L-D-1',next_node='1308-L-U-1',target='1308-L-D-1',space='1308')
        self.assertEqual(g.render(320,150).shape,(150,320,3))
        self.assertIn('SIM-1308-L-D-1',g.visible)
        self.assertEqual({round(t['position'][2],2) for t in self.scene['inspection_targets']},{.6,1.62})
        for t in self.scene['inspection_targets']:
            self.assertTrue(self.world.free(self.world.cell(t['approach'][:2])))
            self.assertTrue(.5<=t['position'][2]<=1.75)

if __name__=='__main__':unittest.main()
