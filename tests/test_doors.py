"""Door protocol, physical hinges, portal clearance and layout contracts."""
import json, math, unittest
from pathlib import Path
import mujoco
import numpy as np
from sim.doors import DoorSystem, DoorFault, PortalNavigator
from sim.agents import Pose, MapAgent, PathAgent, TaskAgent
ROOT=Path(__file__).resolve().parents[1]

class DoorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=json.loads((ROOT/'assets/scene.json').read_text())
        cls.model=mujoco.MjModel.from_xml_path(str(ROOT/'assets/animalroom.xml'))
        cls.planner=PathAgent(MapAgent(cls.scene,robot_radius=.45))
    def setUp(self):
        self.data=mujoco.MjData(self.model);mujoco.mj_resetDataKeyframe(self.model,self.data,0)
        self.system=DoorSystem(self.model,self.data,self.scene)
        self.pose=Pose(-10,-10,0)
    def tearDown(self):self.system.close()
    def test_initial_closed_and_all_safe_staging_points(self):
        for d in self.scene['doors']:
            self.assertEqual(self.system.status(d['id'])['state'],'CLOSED')
            x,y=d['center']
            for p in [Pose(x-.9,y,0),Pose(x+2.25,y,0)]:
                self.assertTrue(self.system.clear(d['id'],p))
                self.assertTrue(self.planner.world.free(self.planner.world.cell(p.xy)),d['id'])
    def test_protocol_idempotency_and_rejection(self):
        did=self.scene['doors'][0]['id']
        message=dict(protocol=self.system.protocol,sequence=1,door_id=did,action='OPEN')
        first=self.system.handle(message,self.pose)
        self.assertEqual(first,self.system.handle(message,self.pose));self.assertEqual(len(self.system.events),1)
        self.assertFalse(self.system.handle(dict(message,action='CLOSE'),self.pose)['ok'])
        self.assertFalse(self.system.handle(dict(message,protocol='wrong',sequence=2),self.pose)['ok'])
        x,y=self.scene['doors'][0]['center']
        with self.assertRaises(DoorFault):self.system.request(did,'CLOSE',Pose(x,y,0))
    def test_local_socket_roundtrip_and_measured_open_close(self):
        # All five move simultaneously: catches wall/jamb hinge placement errors.
        for d in self.scene['doors']:self.system.request(d['id'],'OPEN',self.pose)
        for _ in range(3000):self.system.step(.002,self.pose);mujoco.mj_step(self.model,self.data)
        for d in self.scene['doors']:
            self.assertEqual(self.system.request(d['id'],'STATUS',self.pose)['state'],'OPEN',d['id'])
            self.system.request(d['id'],'CLOSE',self.pose)
        for _ in range(3000):self.system.step(.002,self.pose);mujoco.mj_step(self.model,self.data)
        for d in self.scene['doors']:self.assertEqual(self.system.status(d['id'])['state'],'CLOSED')
    def test_closing_obstruction_reopens(self):
        d=self.scene['doors'][0];did=d['id'];x,y=d['center']
        self.data.joint(d['joint']).qpos[0]=1.
        self.system.step(.002,Pose(x+.5,y,0))
        self.assertGreater(self.system.goals[did],1.)
        self.assertEqual(self.system.events[-1]['event'],'safety_reopen')
    def test_waits_for_feedback_not_ack_and_times_out(self):
        target=TaskAgent(self.scene,self.scene['robot_spawn']).targets[0]
        nav=PortalNavigator(self.planner,self.system,self.scene['robot_spawn'][:2],target['approach'][:2])
        self.assertEqual(nav.crossings[0][0],'D-W309')
        p=Pose(*nav.entry,0);self.assertEqual(nav.command(p),(0.,0.,False))
        self.assertEqual(nav.phase,'WAIT_OPEN')
        self.assertEqual(nav.command(p),(0.,0.,False));self.assertEqual(nav.phase,'WAIT_OPEN')
        self.data.time=16
        with self.assertRaises(DoorFault):nav.command(p)
    def test_room_start_is_first_bay_and_extensions_explicit(self):
        targets=TaskAgent(self.scene,self.scene['robot_spawn']).targets;seen=set()
        for target in targets:
            if target['room_id'] not in seen:
                self.assertTrue(target['cage_id'].endswith('-1'));seen.add(target['room_id'])
        for r in self.scene['rooms']:
            self.assertAlmostEqual(r['bounds'][2]-r['original_cad_bounds'][2],r['length_extension_m'])
            for t in targets:
                if t['room_id']==r['id']:self.assertLessEqual(t['position'][0]+.4,r['bounds'][2]-.15+1e-5)

if __name__=='__main__':unittest.main()
