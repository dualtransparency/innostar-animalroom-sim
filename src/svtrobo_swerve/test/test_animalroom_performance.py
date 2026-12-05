"""Behavioral performance guards: no timing thresholds, renderer or hardware."""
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


def fixture():
    return dict(bounds=[-6.,-6.,6.,6.],boxes=[],robot_spawn=[-3.,0.,1.],
        doors=[dict(id='DOOR',center=[0.,0.],inward_yaw_rad=0.)],
        inspection_targets=[dict(id=name,room_id='room',cage_id=name,cage_unit_id=name,
            compartment_id='room-U-'+name,position=[x+1.,y,1.7],approach=[x,y,0.])
            for name,x,y in [('a',2.5,0.),('b',2.5,2.),('c',-2.5,2.)]])


def legacy_sample(plan,initial,elapsed):
    """Independent saved sequential sampler, used as an optimization oracle."""
    pose=list(plan['start_pose_xyyaw']);joints=dict(initial);doors=dict(plan['initial_door_fractions'])
    modules=plan['visual_4ws_geometry']['modules']
    wheels={m['wheel_joint']:float(initial.get(m['wheel_joint'],0.)) for m in modules.values()}
    joints.update(plan['initial_steering_rad'])
    for stage in plan['stages']:
        duration=stage['duration_s'];fraction=min(1.,max(0.,elapsed/duration))
        blend=.5-.5*math.cos(math.pi*fraction)
        a,b=stage['start_pose_xyyaw'],stage['target_pose_xyyaw']
        pose=[a[i]+(b[i]-a[i])*blend for i in range(3)]
        if stage['kind'] in ('door_open','door_close'):
            doors[stage['door_id']]=stage['from_fraction']+(stage['to_fraction']-stage['from_fraction'])*blend
        if stage['kind']=='presteer':
            for key,target in stage['steering_target_rad'].items():
                begin=stage['steering_start_rad'][key];joints[key]=begin+(target-begin)*blend
        for module in modules.values():
            key=module['wheel_joint']
            wheels[key]+=stage.get('wheel_travel_m',{}).get(key,0.)*blend/module['radius_m']
        if stage['kind']=='gesture' and 0<fraction<1:
            lift=math.sin(math.pi*fraction)**2
            joints['openarm_right_joint4']=joints.get('openarm_right_joint4',0.)-math.radians(stage['elbow_deg'])*lift
            for finger in ('index','middle','ring','pinky'):
                key='rh_'+finger+'_mcp_pitch';joints[key]=joints.get(key,0.)+stage['finger_rad']*lift
        if elapsed<duration:break
        elapsed-=duration
    joints.update(wheels)
    return dict(joints=joints,base_pose=dict(xyz=[pose[0],pose[1],0.],
        quaternion_wxyz=[math.cos(pose[2]/2),0.,0.,math.sin(pose[2]/2)])),doors


class PerformanceBehaviorTests(unittest.TestCase):
    def setUp(self):
        self.scene=fixture()
        p=patch.object(mission,'_load_scene',side_effect=lambda _:
            (copy.deepcopy(self.scene),hashlib.sha256(json.dumps(self.scene).encode()).hexdigest()))
        p.start();self.addCleanup(p.stop)

    def plan(self):
        return patrol.plan_patrol('dog',['a','b','c'],speed=.25,dwell_s=1.,optimize_order=False)

    def test_precompiled_samples_match_old_sampler_at_boundaries_and_seeks(self):
        plan=self.plan()['legs'][0];run=mission.InspectionRun(plan)
        times=[i*plan['duration_s']/501 for i in range(502)]
        elapsed=0.
        for stage in plan['stages']:
            elapsed+=stage['duration_s']
            times.extend(max(0.,min(plan['duration_s'],elapsed+e)) for e in (-1e-10,0.,1e-10))
        for time in reversed(times):
            run.elapsed_s=time;expected,doors=legacy_sample(plan,run.initial_joints,time)
            self.assertTrue(patrol._frames_close(run.frame(),expected),time)
            self.assertEqual(set(doors),set(run.door_fractions))
            for key,value in doors.items():self.assertAlmostEqual(run.door_fractions[key],value,places=10)

    def test_repeated_reads_share_sample_but_return_independent_values(self):
        run=mission.InspectionRun(self.plan()['legs'][0]);run.elapsed_s=1.23
        with patch.object(mission.math,'cos',wraps=math.cos) as cosine:
            expected=run.frame();calls=cosine.call_count
            for _ in range(50):
                changed=run.frame();changed['joints']['openarm_right_joint4']=99.
                changed['base_pose']['xyz'][0]=99.
                run.status()['door_fractions']['DOOR']=99.
                run.door_fractions['DOOR']=99.
            self.assertEqual(cosine.call_count,calls)
            self.assertEqual(run.frame(),expected)
            run.elapsed_s+=.1;run.frame();self.assertGreater(cosine.call_count,calls)

    def test_unchanged_prepared_legs_do_not_replan_on_the_tick(self):
        run=patrol.PatrolRun(self.plan())
        with patch.object(mission,'plan_inspection',side_effect=AssertionError('Repeated A* on prepared leg')):
            for _ in range(10000):
                if run.state!='running':break
                run.advance(.1)
        self.assertEqual(run.state,'completed')
        self.assertEqual(run.status()['completed_target_ids'],['a','b','c'])

    def test_compact_checkpoint_restores_v2_and_inline_v1_with_same_pose(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(),result_dir=folder)
            for _ in range(33):run.advance(.1)
            run.pause();current=json.loads(run.checkpoint_path.read_text())
            self.assertEqual(current['schema_version'],2);self.assertNotIn('plan',current)
            restored=patrol.PatrolRun.restore(run.checkpoint_path)
            self.assertEqual(restored.frame(),run.frame());self.assertEqual(restored.state,'paused')
            old=copy.deepcopy(current);old['schema_version']=1
            old['plan']=run.plan;old.pop('plan_ref');old.pop('plan_hash')
            old['active']['plan']=run.current_run.plan
            old['active'].pop('plan_ref');old['active'].pop('plan_hash')
            old.pop('checkpoint_hash');old['checkpoint_hash']=mission._hash(old)
            self.assertLess(run.checkpoint_path.stat().st_size,len(json.dumps(old))*.5)
            oldpath=run.run_dir/'legacy-checkpoint.json';oldpath.write_text(json.dumps(old))
            legacy=patrol.PatrolRun.restore(oldpath)
            self.assertTrue(patrol._frames_close(legacy.frame(),run.frame()))
            self.assertEqual(legacy.state,'paused');self.assertEqual(legacy.elapsed_s,run.elapsed_s)

    def test_referenced_plan_tampering_and_escape_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            run=patrol.PatrolRun(self.plan(),result_dir=folder);run.pause()
            data=json.loads(run.checkpoint_path.read_text())
            data['plan_ref']='../other.json';data.pop('checkpoint_hash');data['checkpoint_hash']=mission._hash(data)
            bad=run.run_dir/'bad.json';bad.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError,'leaves'):patrol.PatrolRun.restore(bad)
            path=run.run_dir/'mission.json';value=json.loads(path.read_text());value['speed_m_s']=.24
            path.write_text(json.dumps(value))
            with self.assertRaisesRegex(ValueError,'hash'):patrol.PatrolRun.restore(run.checkpoint_path)


class SceneCacheTests(unittest.TestCase):
    def test_source_change_invalidates_compact_scene_cache(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'.git').mkdir();(root/'assets/dogroom').mkdir(parents=True)
            (root/'.git/HEAD').write_text(mission.UPSTREAM_REVISION)
            path=root/'assets/dogroom/scene.json';scene=fixture();scene['parts']=[{'decorative':i} for i in range(100)]
            path.write_text(json.dumps(scene))
            with patch.object(mission,'UPSTREAM',root):
                a,sha=mission._load_scene('dog');b,sha2=mission._load_scene('dog')
                self.assertIs(a,b);self.assertEqual(sha,sha2);self.assertNotIn('parts',a)
                scene['robot_spawn'][0]=-2.;path.write_text(json.dumps(scene))
                changed,newsha=mission._load_scene('dog')
                self.assertNotEqual(newsha,sha);self.assertEqual(changed['robot_spawn'][0],-2.)
                (root/'.git/HEAD').write_text('0'*40)
                with self.assertRaisesRegex(ValueError,'revision'):mission._load_scene('dog')


if __name__=='__main__':unittest.main()
