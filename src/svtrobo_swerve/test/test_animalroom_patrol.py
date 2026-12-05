"""Patrol progression, restart checkpoints and simulated obstacle recovery."""
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import animalroom_mission as mission
import animalroom_patrol as patrol


def scene():
    targets=[]
    for name,x,y in [('a',2.5,0.),('b',2.5,2.),('c',-2.5,2.)]:
        targets.append(dict(id=name,room_id='room',cage_id=name,cage_unit_id=name,
            compartment_id='room-U-'+name,position=[x+1.,y,1.7],approach=[x,y,0.]))
    return dict(bounds=[-6.,-6.,6.,6.],boxes=[],robot_spawn=[-3.,0.,0.],
        doors=[dict(id='DOOR',center=[0.,0.],inward_yaw_rad=0.)],inspection_targets=targets)


class PatrolTests(unittest.TestCase):
    def setUp(self):
        self.scene=scene()
        p=patch.object(mission,'_load_scene',side_effect=lambda _:
            (copy.deepcopy(self.scene),hashlib.sha256(json.dumps(self.scene).encode()).hexdigest()))
        p.start();self.addCleanup(p.stop)

    def plan(self,targets=('a','b','c'),**kw):
        return patrol.plan_patrol('dog',list(targets),speed=.25,dwell_s=1.,gesture=False,optimize_order=False,**kw)

    def finish(self,run):
        for _ in range(20000):
            if run.state in ('completed','blocked'):break
            run.advance(.1)
        self.assertEqual(run.state,'completed',run.status())

    def reach_count(self,run,count):
        for _ in range(20000):
            if run.status()['completed_count']>=count:return
            run.advance(.1)
        self.fail('Target count not reached')

    def test_three_cages_complete_once_with_independent_capture_events(self):
        plan=self.plan();run=patrol.PatrolRun(plan)
        self.finish(run)
        self.assertEqual(run.status()['completed_target_ids'],['a','b','c'])
        self.assertEqual([r['outcome'] for r in run.records],['completed']*3)
        self.assertEqual(len({c['id'] for c in run.capture_pending}),3)
        self.assertEqual([c['target_id'] for c in run.capture_pending],['a','b','c'])
        for c in run.capture_pending:self.assertTrue(run.acknowledge_capture(c['id']))
        self.assertEqual(run.capture_pending,[])
        before=run.frame();run.resume();run.advance(100.)
        self.assertEqual(run.frame(),before);self.assertEqual(len(run.records),3)

    def test_plan_roundtrip_preserves_map_fixed_legs_and_order(self):
        plan=self.plan()
        self.assertEqual(plan['target_ids'],['a','b','c'])
        self.assertEqual(plan['legs'][1]['start_pose_xyyaw'][:2],plan['legs'][0]['goal_pose_xyyaw'][:2])
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'patrol.json'
            patrol.save_plan(path,plan);self.assertEqual(patrol.load_plan(path),plan)
        for targets in ([],['a','a'],['missing']):
            with self.assertRaises(ValueError):self.plan(targets)

    def test_pause_restore_does_not_repeat_completed_target_or_lose_capture(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(),result_dir=folder)
            self.reach_count(run,1);run.advance(.1);run.pause()
            before=run.frame();elapsed=run.elapsed_s;distance=run.distance_m
            capture=run.capture_pending[0];result_path=Path(capture['result_path'])
            result=json.loads(result_path.read_text());result['image_capture_available']=True
            result['synthetic_capture']='test-rgb.png';result_path.write_text(json.dumps(result))
            restored=patrol.PatrolRun.restore(run.checkpoint_path)
            self.assertEqual(restored.state,'paused');self.assertEqual(restored.frame(),before)
            self.assertEqual(restored.elapsed_s,elapsed)
            self.assertGreater(distance,0.)
            self.assertEqual(restored.status()['distance_m'],distance)
            self.assertEqual(restored.status()['completed_target_ids'],['a'])
            self.assertEqual(restored.capture_pending[0]['id'],capture['id'])
            restored.acknowledge_capture(capture['id'])
            self.assertEqual(json.loads(result_path.read_text())['synthetic_capture'],'test-rgb.png')
            restored.advance(.1);self.assertEqual(restored.frame(),before)
            restored.resume();self.finish(restored)
            self.assertEqual([r['target_id'] for r in restored.records],['a','b','c'])
            self.assertGreater(restored.distance_m,distance)
            self.assertEqual(json.loads(result_path.read_text())['image_capture_available'],True)

    def test_completed_checkpoint_restores_pending_captures_without_reexecution(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(['a']),result_dir=folder);self.finish(run)
            restored=patrol.PatrolRun.restore(run.checkpoint_path)
            self.assertEqual(restored.state,'paused');self.assertEqual(len(restored.capture_pending),1)
            restored.acknowledge_capture(restored.capture_pending[0]['id'])
            restored.resume();restored.advance(.1)
            self.assertEqual(restored.state,'completed');self.assertEqual(len(restored.records),1)

    def test_skip_replans_remaining_from_current_pose_without_a_jump(self):
        run=patrol.PatrolRun(self.plan())
        for _ in range(100):run.advance(.1)
        before=run.frame();self.assertTrue(run.skip_current())
        self.assertEqual(run.frame()['base_pose'],before['base_pose'])
        self.assertEqual(run.status()['skipped_target_ids'],['a'])
        self.assertEqual(run.status()['current_target_id'],'b')
        self.finish(run)
        self.assertEqual(run.status()['completed_target_ids'],['b','c'])
        self.assertEqual([c['target_id'] for c in run.capture_pending],['b','c'])

    def test_paused_skip_preserves_pose_and_steering_until_explicit_resume(self):
        run=patrol.PatrolRun(self.plan(start_pose=[-3.,0.,1.]))
        for _ in range(10000):
            run.advance(.1)
            if run.status()['stage']=='presteer' and run.current_run.status()['stage_progress']>.1:break
        run.pause();before=run.frame();elapsed=run.elapsed_s
        self.assertTrue(run.skip_current())
        self.assertEqual(run.state,'paused');self.assertEqual(run.current_run.state,'paused')
        self.assertEqual(run.frame(),before)
        run.advance(100.)
        self.assertEqual(run.frame(),before);self.assertEqual(run.elapsed_s,elapsed)
        run.resume();self.finish(run)
        self.assertEqual(run.status()['completed_target_ids'],['b','c'])

    def test_dynamic_obstacle_detours_and_finishes_original_target(self):
        run=patrol.PatrolRun(self.plan(['a']))
        obstacle=dict(id='box',x=0.,y=0.,radius_m=.18)
        before=run.frame();run.add_obstacle(obstacle);run.advance(.1)
        self.assertEqual(run.frame()['base_pose'],before['base_pose'])
        self.assertEqual(run.state,'running',run.status())
        path=run.current_run.plan['waypoints_xy_m']
        self.assertGreater(max(abs(p[1]) for p in path),.65)
        self.assertTrue(all(not mission.obstacle_blocks_segment(a,b,obstacle) for a,b in zip(path,path[1:])))
        self.finish(run)
        self.assertEqual(run.status()['completed_target_ids'],['a'])
        self.assertEqual(len(run.recovery_events),1)
        self.assertGreater(run.distance_m,run.plan['distance_m'])

    def test_blocked_state_does_not_replan_in_a_loop_and_clearing_resumes(self):
        run=patrol.PatrolRun(self.plan(['a']))
        obstacle=dict(id='blocked_goal',x=2.5,y=0.,radius_m=1.)
        run.add_obstacle(obstacle);run.advance(.1)
        self.assertEqual(run.state,'blocked')
        before=run.frame();events=len(run.recovery_events);elapsed=run.elapsed_s
        for _ in range(100):run.advance(.1)
        self.assertEqual(run.frame(),before);self.assertEqual(len(run.recovery_events),events)
        self.assertEqual(run.elapsed_s,elapsed)
        self.assertFalse(run.add_obstacle(obstacle))
        run.clear_obstacles();run.advance(.1)
        self.assertEqual(run.state,'running',run.status())
        self.finish(run)

    def test_stopped_checkpoint_can_resume_only_after_explicit_restore_and_resume(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(['a']),result_dir=folder)
            for _ in range(25):run.advance(.1)
            run.stop();before=run.frame();run.resume();run.advance(.1)
            self.assertEqual(run.state,'stopped');self.assertEqual(run.frame(),before)
            restored=patrol.PatrolRun.restore(run.checkpoint_path)
            self.assertEqual(restored.state,'paused');self.assertEqual(restored.frame(),before)
            restored.resume();self.finish(restored)

    def test_blocked_restore_preserves_retry_budget_and_never_retries_on_advance(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(['a']),result_dir=folder)
            run.add_obstacle(dict(id='blocked',x=2.5,y=0.,radius_m=1.));run.advance(.1)
            self.assertEqual(run.state,'blocked')
            restored=patrol.PatrolRun.restore(run.checkpoint_path)
            self.assertEqual(restored._attempts,run._attempts)
            self.assertEqual(restored._replans,run._replans)
            self.assertEqual(restored.state,'paused')
            restored.resume();restored.advance(.1)
            self.assertEqual(restored.state,'blocked')
            count=len(restored.recovery_events)
            for _ in range(10):restored.advance(.1)
            self.assertEqual(len(restored.recovery_events),count)

    def test_completed_cage_evidence_must_exist_before_restore(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(['a']),result_dir=folder);self.finish(run)
            Path(run.records[0]['result_path']).unlink()
            with self.assertRaisesRegex(ValueError,'missing'):patrol.PatrolRun.restore(run.checkpoint_path)

    def test_invalid_checkpoint_hash_index_and_pose_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(),result_dir=folder);run.pause()
            original=json.loads(run.checkpoint_path.read_text())
            corrupt=Path(folder)/run.run_dir.name/'bad.json'
            changed=copy.deepcopy(original);changed['index']=2
            corrupt.write_text(json.dumps(changed))
            with self.assertRaises(ValueError):patrol.PatrolRun.restore(corrupt)
            changed.pop('checkpoint_hash');changed['checkpoint_hash']=mission._hash(changed)
            corrupt.write_text(json.dumps(changed))
            with self.assertRaisesRegex(ValueError,'order'):patrol.PatrolRun.restore(corrupt)
            changed=copy.deepcopy(original);changed['last_frame']['base_pose']['xyz'][0]+=1
            changed.pop('checkpoint_hash');changed['checkpoint_hash']=mission._hash(changed)
            corrupt.write_text(json.dumps(changed))
            with self.assertRaisesRegex(ValueError,'pose'):patrol.PatrolRun.restore(corrupt)

    def test_invalid_obstacles_and_runtime_output_are_rejected(self):
        run=patrol.PatrolRun(self.plan(['a']))
        for obstacle in ({'id':'x','x':math.nan,'y':0.,'radius_m':.2},
                         {'id':'x','x':0.,'y':0.,'radius_m':-.2},
                         {'id':'x','x':0.,'y':0.,'radius_m':.2,'execute':True}):
            with self.assertRaises(ValueError):run.add_obstacle(obstacle)
        with self.assertRaisesRegex(ValueError,'runtime'):patrol.PatrolRun(self.plan(['a']),result_dir='/run/svtrobo-control')


if __name__=='__main__':unittest.main()
