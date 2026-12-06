"""Pure timeline/position narration checks. No devices, Qt, TTS, or control."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from engineer_simulation_narration import SimulationNarrator, room_at_point


class Run:
    def __init__(self):
        self.run_id='sim-fixture'
        self.xy=[0.,0.]
        self.plan={'source':'simulation','kind':'dengo_inspection_mission','scenario':'dog',
                   'goal_pose_xyyaw':[5.,1.,0.],
                   'target':{'id':'OBS-1307-L-U-1','room_id':'1307','compartment_id':'1307-L-U-1',
                             'approach':[5.,1.,0.],'cage_id':'1307-L-1'},
                   'stages':[{'kind':'door_open','door_id':'D-1306'},
                             {'kind':'door_open','door_id':'D-1307'},
                             {'kind':'navigate'},{'kind':'turn'},{'kind':'navigate'},
                             {'kind':'aim'},{'kind':'door_close','door_id':'D-1307'},
                             {'kind':'gesture'},{'kind':'observe'}]}
    def frame(self):return {'base_pose':{'xyz':[*self.xy,0.]}}


class NarrationTests(unittest.TestCase):
    def setUp(self):
        self.run=Run();self.observer=SimulationNarrator()
        self.scene={'rooms':[{'id':'1307','bounds':[4.,0.,7.,3.]},
                             {'id':'1308','bounds':[1.,0.,3.,3.]}]}
    def observe(self,index,state='running',**extra):
        status={'source':'simulation','hardware_execution_eligible':False,
                'state':state,'stage_index':index,'stage':self.run.plan['stages'][index]['kind'],
                'room_id':'1307','target_id':'OBS-1307-L-U-1',**extra}
        return self.observer.observe(self.run,status,self.scene)
    def keys(self,events):return [event['key'] for event in events]
    def test_first_door_is_announced_and_each_door_has_its_real_id(self):
        a=self.observe(0);b=self.observe(1)
        self.assertEqual(self.keys(a),['sim_door_open'])
        self.assertEqual(a[0]['details']['door_id'],'D-1306')
        self.assertEqual(b[0]['details']['door_id'],'D-1307')
        self.assertNotEqual(a[0]['identity'],b[0]['identity'])
        self.assertEqual(self.observe(1),[])
    def test_pause_resume_does_not_repeat_same_stage(self):
        self.observe(0)
        self.assertEqual(self.observe(0,state='paused'),[])
        self.assertEqual(self.observe(0),[])
    def test_navigation_collapses_interleaved_turn_segments(self):
        self.assertEqual(self.keys(self.observe(2)),['sim_walking'])
        self.assertEqual(self.observe(3),[])
        self.assertEqual(self.observe(4),[])
    def test_room_entry_uses_actual_xy_not_destination_metadata(self):
        self.observe(2);self.run.xy=[1.5,1.]
        event=self.observe(2)
        self.assertEqual(self.keys(event),['sim_room_arrived'])
        self.assertEqual(event[0]['details']['room_id'],'1308')
        self.assertNotIn('compartment_id',event[0]['details'])
        self.assertEqual(self.observe(2),[])
        self.run.xy=[5.,1.]
        self.assertEqual(self.observe(2)[0]['details']['room_id'],'1307')
    def test_initial_room_does_not_claim_new_arrival(self):
        self.run.xy=[5.,1.]
        self.assertNotIn('sim_room_arrived',self.keys(self.observe(2)))
    def test_room_border_noise_and_overlaps_are_not_arrival_evidence(self):
        self.assertIsNone(room_at_point(self.scene,(4.001,1.)))
        scene=copy.deepcopy(self.scene);scene['rooms'].append({'id':'overlap','bounds':[4.,0.,7.,3.]})
        self.assertIsNone(room_at_point(scene,(5.,1.)))
    def test_cage_arrival_requires_actual_goal_proximity(self):
        self.observe(2)
        self.assertNotIn('sim_cage_arrived',self.keys(self.observe(5)))
        self.run.xy=[5.,1.]
        events=self.observe(5)
        self.assertIn('sim_cage_arrived',self.keys(events))
        cage=next(e for e in events if e['key']=='sim_cage_arrived')
        self.assertEqual(cage['details']['compartment_id'],'1307-L-U-1')
        self.assertNotIn('sim_cage_arrived',self.keys(self.observe(6)))
    def test_gesture_observation_and_no_duplicate_complete_speech(self):
        self.run.xy=[5.,1.];self.observe(5)
        self.assertEqual(self.keys(self.observe(7)),['sim_gesture'])
        self.assertEqual(self.keys(self.observe(8)),['sim_observing'])
        self.assertEqual(self.observe(8),[])
        self.assertEqual(self.observe(8,state='completed'),[])
    def test_historical_completed_run_is_silent(self):
        self.run.xy=[5.,1.]
        self.assertEqual(self.observe(8,state='completed'),[])
    def test_measured_or_uncertain_source_is_rejected(self):
        self.assertEqual(self.observe(0,source='measured'),[])
        self.assertEqual(self.observe(0,hardware_execution_eligible=True),[])
    def test_lab_observation_never_claims_animals(self):
        self.run.plan.update(kind='dengo_lab_mission',scenario='lab')
        self.run.xy=[5.,1.]
        events=self.observe(8)
        self.assertIn('sim_checkpoint_arrived',self.keys(events))
        self.assertIn('sim_lab_observing',self.keys(events))
        self.assertNotIn('sim_observing',self.keys(events))
        self.assertFalse(any('visible' in e['details'] for e in events))
    def test_patrol_navigation_is_once_per_target_leg(self):
        child=self.run
        parent=SimpleNamespace(run_id='patrol-parent',plan={'kind':'dengo_patrol_mission','scenario':'dog'},
                               current_run=child,frame=child.frame)
        status={'source':'simulation','hardware_execution_eligible':False,'state':'running',
                'stage_index':2,'stage':'navigate','target_id':'OBS-1307-L-U-1','current_index':0}
        self.assertEqual(self.keys(self.observer.observe(parent,status,self.scene)),['sim_walking'])
        child.run_id='replanned-child'
        self.assertEqual(self.observer.observe(parent,status,self.scene),[])
        status.update(current_index=1,target_id='OBS-1307-L-U-2')
        self.assertEqual(self.keys(self.observer.observe(parent,status,self.scene)),['sim_walking'])
    def test_new_run_clears_dedup(self):
        self.observe(0);self.run.run_id='sim-new'
        self.assertEqual(self.keys(self.observe(0)),['sim_door_open'])
    def test_no_visible_animal_claim_from_candidate_camera_view(self):
        self.run.plan['observation_view']={'candidate_visible':True}
        self.run.xy=[5.,1.]
        events=self.observe(8)
        self.assertFalse(any('animal' in e['key'] or 'visible' in e['key'] for e in events))


if __name__=='__main__':unittest.main()
