"""Offline production-plan speech matrix: no render, audio, network or hardware.

Runs the real dog/monkey/laboratory planners and deterministic kinematic replay.
The observer samples at 5 Hz while the replay advances at 10 Hz. This is not a
physical dynamics, camera-recognition or robot-execution qualification.
"""
import json
import math
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
from animalroom_mission import InspectionRun, _load_scene, plan_inspection
from animalroom_patrol import PatrolRun, plan_patrol
from facility_execution import load_profile, make_lab_plan
from facility_execution_preview import LabExecutionRun
from facility_lab_scene import build_lab_assets
from engineer_simulation_narration import SimulationNarrator
from engineer_speech_progress import ProgressNarrator
from engineer_speech_events import announcement


class Clock:
    def __init__(self):self.now=100.
    def __call__(self):return self.now


def replay(run,scene,*,pause=True):
    clock=Clock();flow=SimulationNarrator();progress=ProgressNarrator(clock=clock)
    events=[];facts=[];states=[];fine_distance=0.;previous=run.frame()['base_pose']['xyz'][:2]
    paused=False
    def record(key,details=None):
        event=announcement(key,context='simulation',run_id=run.run_id,now=clock(),details=details)
        facts.append({'key':key,'details':details})
        if event:
            events.append({'key':event.key,'text':event.text,'context':event.context,
                           'run_id':event.run_id,'at_s':round(clock()-100.,3)})
    def observe():
        status=run.status()
        signature=(status['state'],status['stage'],status.get('target_id'))
        if not states or states[-1]['signature']!=signature:
            states.append({'signature':signature,'at_s':round(clock()-100.,3)})
        for event in flow.observe(run,status,scene):record(event['key'],event['details'])
        for event in progress.observe_simulation(run,status):record(event['key'],event['details'])
    record('sim_started');observe()
    for index in range(30000):
        status=run.status()
        if pause and not paused and status['elapsed_s']>=12. and status['stage']=='navigate':
            run.pause();record('sim_paused');observe()
            before=progress.snapshot()['distance_m']
            for _ in range(25):
                clock.now+=.2;run.advance(.1);observe()
            assert progress.snapshot()['distance_m']==before
            record('robot_status',progress.snapshot())
            run.resume();record('sim_resumed');observe();paused=True
        frame=run.advance(.1);clock.now+=.1
        point=frame['base_pose']['xyz'][:2]
        fine_distance+=math.dist(point,previous);previous=point
        if index%2==1 or run.status()['state']=='completed':observe()
        if run.status()['state']=='completed':
            record('sim_completed');break
    else:raise AssertionError('Offline replay did not complete within bounded steps')
    snapshot=progress.snapshot()
    return {'scenario':run.plan['scenario'],'plan_kind':run.plan['kind'],
            'plan_hash':run.plan['plan_hash'],'status':run.status(),
            'spoken_events':events,'event_facts':facts,'state_transitions':states,
            'progress_snapshot':snapshot,'sampled_distance_m':snapshot['distance_m'],
            'fine_distance_m':fine_distance,'planned_distance_m':run.plan['distance_m'],
            'pause_tested':paused,'physical_execution_performed':False,
            'audio_played':False,'rendering_performed':False}


class ScenarioMatrixTests(unittest.TestCase):
    results={}
    @classmethod
    def setUpClass(cls):
        # The tested path must remain local kinematic planning, even if future
        # production changes accidentally introduce transport or subprocesses.
        with (patch('socket.socket',side_effect=AssertionError('Network/device socket forbidden')),
              patch('subprocess.Popen',side_effect=AssertionError('Subprocess/control forbidden'))):
            cls.dog=plan_inspection('dog','OBS-1307-L-U-1',speed=.25,dwell_s=3.)
            monkey=plan_inspection('monkey','OBS-W323-R-U-1',speed=.25,dwell_s=3.)
            patrol=plan_patrol('dog',['OBS-1307-L-U-1','OBS-1307-L-U-2'],speed=.25,
                               dwell_s=3.,optimize_order=False)
            lab=make_lab_plan(load_profile('lab'),[1.,2.,.4])
            _,lab_scene=build_lab_assets(lab['profile'],lab['start_pose_xyyaw'])
            cls.lab=lab
            for name,run,scene in (
                ('dog',InspectionRun(cls.dog),_load_scene('dog')[0]),
                ('monkey',InspectionRun(monkey),_load_scene('monkey')[0]),
                ('dog_patrol',PatrolRun(patrol),_load_scene('dog')[0]),
                ('laboratory',LabExecutionRun(lab),lab_scene)):
                cls.results[name]=replay(run,scene)

    def test_all_production_plans_complete_with_continuous_measured_simulation_path(self):
        for name,result in self.results.items():
            with self.subTest(scenario=name):
                self.assertEqual(result['status']['state'],'completed')
                self.assertEqual(result['status']['source'],'simulation')
                self.assertIs(result['status']['hardware_execution_eligible'],False)
                self.assertTrue(result['progress_snapshot']['distance_complete'])
                self.assertAlmostEqual(result['sampled_distance_m'],result['fine_distance_m'],delta=.005)
                self.assertAlmostEqual(result['sampled_distance_m'],result['planned_distance_m'],delta=.005)
                self.assertTrue(result['pause_tested'])
                self.assertEqual(sum(e['key']=='journey_summary' for e in result['spoken_events']),1)

    def test_language_omits_mode_words_but_every_event_retains_simulation_context(self):
        for result in self.results.values():
            for event in result['spoken_events']:
                self.assertEqual(event['context'],'simulation')
                self.assertTrue(event['run_id'])
                self.assertNotIn('仿真',event['text'])
                self.assertNotIn('真机',event['text'])

    def test_cage_visits_name_actual_rooms_and_cages_without_inventing_visible_animals(self):
        for name in ('dog','monkey','dog_patrol'):
            with self.subTest(scenario=name):
                result=self.results[name];keys={e['key'] for e in result['spoken_events']}
                self.assertTrue({'sim_walking','sim_room_arrived','sim_cage_arrived',
                                 'sim_gesture','sim_observing'}<=keys,keys)
                self.assertNotIn('sim_animal_visible',keys)  # No sight-probe in this test.
                self.assertTrue(any(e['key']=='sim_room_arrived' and
                                    e['details'].get('room_id') for e in result['event_facts']))
        keys={e['key'] for e in self.results['dog']['spoken_events']}
        self.assertTrue({'sim_door_open','sim_door_close'}<=keys)

    def test_lab_uses_checkpoints_and_never_claims_animals_or_cages(self):
        events=self.results['laboratory']['spoken_events']
        keys={e['key'] for e in events}
        self.assertTrue({'sim_walking','sim_checkpoint_arrived','sim_lab_observing'}<=keys)
        self.assertNotIn('sim_observing',keys)
        for event in events:
            self.assertFalse(any(word in event['text'] for word in ('动物','笼位','比格犬','猕猴')),event)
        arrivals=[e for e in self.results['laboratory']['event_facts'] if e['key']=='sim_checkpoint_arrived']
        self.assertGreaterEqual(len({e['details']['target_id'] for e in arrivals}),4)

    def test_patrol_keeps_per_target_navigation_and_observation(self):
        events=self.results['dog_patrol']['event_facts']
        for key in ('sim_walking','sim_cage_arrived','sim_observing'):
            self.assertEqual(len({e['details']['target_id'] for e in events if e['key']==key}),2)

    def test_pause_resume_status_and_low_frequency_updates_survive_every_scenario(self):
        for name,result in self.results.items():
            with self.subTest(scenario=name):
                keys={e['key'] for e in result['spoken_events']}
                self.assertTrue({'sim_paused','sim_resumed','robot_status','journey_progress','walking_comment'}<=keys,keys)
                paused_at=next(e['at_s'] for e in result['spoken_events'] if e['key']=='sim_paused')
                resumed_at=next(e['at_s'] for e in result['spoken_events'] if e['key']=='sim_resumed')
                self.assertFalse(any(paused_at<e['at_s']<resumed_at for e in result['spoken_events']
                                     if e['key'] in ('journey_progress','walking_comment')))

    def test_stopping_and_new_task_do_not_reuse_old_distance(self):
        clock=Clock();narrator=ProgressNarrator(clock=clock);run=InspectionRun(self.dog)
        narrator.observe_simulation(run,run.status())
        for _ in range(150):
            run.advance(.1);clock.now+=.1;narrator.observe_simulation(run,run.status())
        run.stop()
        self.assertEqual(narrator.observe_simulation(run,run.status()),[])
        new=InspectionRun(self.dog)
        self.assertEqual(narrator.observe_simulation(new,new.status()),[])
        self.assertTrue(narrator.snapshot()['distance_complete'])
        self.assertEqual(narrator.snapshot()['distance_m'],0.)

    def test_gap_in_real_production_replay_suppresses_complete_trip_claim(self):
        clock=Clock();narrator=ProgressNarrator(clock=clock);run=LabExecutionRun(self.lab)
        narrator.observe_simulation(run,run.status())
        for _ in range(40):run.advance(.1);clock.now+=.1
        narrator.observe_simulation(run,run.status())
        self.assertFalse(narrator.snapshot()['distance_complete'])
        events=[]
        for _ in range(10000):
            run.advance(.1);clock.now+=.1;events+=narrator.observe_simulation(run,run.status())
            if run.state=='completed':break
        self.assertEqual(run.state,'completed')
        self.assertFalse(any(e['key'] in ('journey_progress','journey_summary') for e in events))

    def test_lab_simulated_pedestrian_pauses_progress_and_clearance_resumes_same_trip(self):
        clock=Clock();narrator=ProgressNarrator(clock=clock);run=LabExecutionRun(self.lab)
        narrator.observe_simulation(run,run.status())
        for _ in range(1000):
            run.advance(.1);clock.now+=.1;narrator.observe_simulation(run,run.status())
            if run.status()['stage']=='navigate' and run.elapsed_s>2.:break
        point=run.frame()['base_pose']['xyz']
        run.add_obstacle({'id':'offline-pedestrian','x':point[0],'y':point[1],'radius_m':.1})
        run.advance(.1);clock.now+=.1
        self.assertEqual(run.state,'blocked')
        self.assertEqual(narrator.observe_simulation(run,run.status()),[])
        before=narrator.snapshot()['distance_m']
        for _ in range(250):
            run.advance(.1);clock.now+=.1
            self.assertEqual(narrator.observe_simulation(run,run.status()),[])
        self.assertEqual(narrator.snapshot()['distance_m'],before)
        self.assertTrue(narrator.snapshot()['distance_complete'])
        run.clear_obstacles()
        for _ in range(10):
            run.advance(.1);clock.now+=.1;narrator.observe_simulation(run,run.status())
        self.assertEqual(run.state,'running')
        self.assertTrue(narrator.snapshot()['distance_complete'])
        self.assertGreater(narrator.snapshot()['distance_m'],before)


if __name__=='__main__':
    started=time.monotonic()
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(ScenarioMatrixTests)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    report={'passed':result.wasSuccessful(),'test_count':result.testsRun,
            'errors':[(str(case),error) for case,error in result.errors+result.failures],
            'wall_s':round(time.monotonic()-started,3),'physical_execution_performed':False,
            'audio_played':False,'rendering_performed':False,'scenarios':ScenarioMatrixTests.results}
    output=ROOT/'log/engineer_speech_language_20261206/offline_scenario_matrix.json'
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(output)
    raise SystemExit(0 if result.wasSuccessful() else 1)
