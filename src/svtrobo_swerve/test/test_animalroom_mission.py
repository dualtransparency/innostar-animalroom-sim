"""Offline mission behavior, simulated door states and artifact provenance."""
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import animalroom_mission as mission


def fixture():
    return dict(bounds=[-5., -4., 5., 4.], boxes=[], robot_spawn=[-3., 0., 0.],
                doors=[dict(id='DOOR', center=[0., 0.], inward_yaw_rad=0.)],
                inspection_targets=[dict(id='upper', room_id='room', cage_id='cage',
                    cage_unit_id='cage', compartment_id='room-L-U-1', position=[4., 0., 1.7],
                    approach=[3., 0., 0.]), dict(id='lower', room_id='room', cage_id='cage',
                    cage_unit_id='cage', compartment_id='room-L-D-1', position=[4., 0., .2],
                    approach=[3., 0., 0.])])


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.scene = fixture()
        self.patch = patch.object(mission, '_load_scene', side_effect=lambda name:
            (copy.deepcopy(self.scene), hashlib.sha256(json.dumps(self.scene).encode()).hexdigest()))
        self.patch.start()
        self.addCleanup(self.patch.stop)

    def plan(self, **kw):
        return mission.plan_inspection('dog', 'upper', **kw)

    def finish(self, run):
        for _ in range(math.ceil(run.plan['duration_s']/.1)+2):
            run.advance(.1)
        self.assertEqual(run.state, 'completed')

    def test_target_view_rejects_unreachable_lower_tier(self):
        rows = {t['id']:t for t in mission.list_targets('dog')}
        self.assertTrue(rows['upper']['candidate_visible'])
        self.assertFalse(rows['lower']['candidate_visible'])
        self.assertFalse(rows['upper']['calibrated'])
        with self.assertRaisesRegex(ValueError, 'fixed-camera'):
            mission.plan_inspection('dog', 'lower')
        with self.assertRaisesRegex(ValueError, 'Unknown'):
            mission.plan_inspection('dog', 'missing')

    def test_door_transaction_waits_before_crossing_and_closes_after_clear(self):
        plan = self.plan(gesture=False)
        kinds = [s['kind'] for s in plan['stages']]
        self.assertEqual(kinds[0], 'door_open')
        self.assertLess(kinds.index('door_open'), kinds.index('navigate'))
        self.assertGreater(kinds.index('door_close'), kinds.index('navigate'))
        run = mission.InspectionRun(plan, initial_joints={})
        for _ in range(20):run.advance(.1)
        self.assertEqual(run.frame()['base_pose']['xyz'], [-3.,0.,0.])
        self.assertGreater(run.door_fractions['DOOR'],0.)
        self.assertLess(run.door_fractions['DOOR'],1.)
        self.finish(run)
        self.assertAlmostEqual(run.door_fractions['DOOR'],0.)
        self.assertEqual(run.frame()['base_pose']['xyz'],[3.,0.,0.])

    def test_stop_is_terminal_and_pause_preserves_time_and_pose(self):
        run=mission.InspectionRun(self.plan(),initial_joints={})
        run.advance(.1);run.pause();before=run.frame();elapsed=run.elapsed_s
        for _ in range(10):run.advance(.1)
        self.assertEqual(run.frame(),before);self.assertEqual(run.elapsed_s,elapsed)
        run.resume();run.advance(.1);self.assertGreater(run.elapsed_s,elapsed)
        run.stop();before=run.frame();run.resume();run.advance(.1)
        self.assertEqual(run.state,'stopped');self.assertEqual(run.frame(),before)
        self.assertFalse(run.result()['simulated_dwell_completed'])

    def test_large_step_is_clamped_and_linear_peak_is_bounded(self):
        plan=self.plan(gesture=False)
        run=mission.InspectionRun(plan,initial_joints={})
        run.advance(100.)
        self.assertAlmostEqual(run.elapsed_s,.1)
        previous=run.frame()['base_pose']['xyz']
        while run.state=='running':
            current=run.advance(.1)['base_pose']['xyz']
            self.assertLessEqual(math.dist(previous,current),plan['speed_m_s']*.1+1e-8)
            previous=current
        with self.assertRaises(ValueError):run.advance(float('nan'))

    def test_turns_do_not_translate_and_goal_faces_target(self):
        plan=self.plan(start_pose=[-3.,0.,math.pi/2],gesture=False)
        for stage in plan['stages']:
            if stage['kind'] in ('turn','aim'):
                self.assertEqual(stage['start_pose_xyyaw'][:2],stage['target_pose_xyyaw'][:2])
        run=mission.InspectionRun(plan,initial_joints={});self.finish(run)
        w,x,y,z=run.frame()['base_pose']['quaternion_wxyz']
        self.assertAlmostEqual(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)),0.)

    def test_four_wheel_rotation_matches_cad_tangent_velocity(self):
        plan=self.plan(start_pose=[-3.,0.,math.pi/2],gesture=False)
        start=0.
        for stage in plan['stages']:
            if stage['kind']=='turn':break
            start+=stage['duration_s']
        begin=mission.sample_preview(plan,start,initial_joints={})
        middle=mission.sample_preview(plan,start+stage['duration_s']/2,initial_joints={})
        self.assertEqual(begin['base_pose']['xyz'],middle['base_pose']['xyz'])
        yaw_delta=stage['yaw_delta_rad']/2
        for module in plan['visual_4ws_geometry']['modules'].values():
            x,y=module['xy_m'];angle=middle['joints'][module['steer_joint']]
            self.assertAlmostEqual(abs(angle),math.pi/4)
            travel=(middle['joints'][module['wheel_joint']]-begin['joints'][module['wheel_joint']])*module['radius_m']
            self.assertAlmostEqual(travel*math.cos(angle),-yaw_delta*y)
            self.assertAlmostEqual(travel*math.sin(angle),yaw_delta*x)
        self.assertFalse(plan['visual_4ws_geometry']['physically_calibrated'])

    def test_presteer_is_continuous_with_stationary_base_and_no_wheel_roll(self):
        plan=self.plan(start_pose=[-3.,0.,math.pi/2],gesture=False)
        elapsed=0.
        for stage in plan['stages']:
            if stage['kind']=='presteer':break
            elapsed+=stage['duration_s']
        initial=mission.sample_preview(plan,elapsed,initial_joints={})
        middle=mission.sample_preview(plan,elapsed+stage['duration_s']/2,initial_joints={})
        final=mission.sample_preview(plan,elapsed+stage['duration_s'],initial_joints={})
        after=mission.sample_preview(plan,elapsed+stage['duration_s']+1e-7,initial_joints={})
        self.assertEqual(initial['base_pose'],middle['base_pose'])
        self.assertEqual(initial['base_pose'],final['base_pose'])
        for module in plan['visual_4ws_geometry']['modules'].values():
            key=module['steer_joint'];wheel=module['wheel_joint']
            self.assertAlmostEqual(middle['joints'][key],(initial['joints'][key]+final['joints'][key])/2)
            self.assertAlmostEqual(final['joints'][key],after['joints'][key])
            self.assertAlmostEqual(initial['joints'][wheel],middle['joints'][wheel])
            self.assertAlmostEqual(initial['joints'][wheel],final['joints'][wheel])

    def test_translation_roll_is_consistent_and_finished_wheels_are_straight(self):
        plan=self.plan(start_pose=[-3.,0.,math.pi/2],gesture=False)
        elapsed=0.
        for stage in plan['stages']:
            if stage['kind']=='navigate':break
            elapsed+=stage['duration_s']
        initial=mission.sample_preview(plan,elapsed,initial_joints={})
        middle=mission.sample_preview(plan,elapsed+stage['duration_s']/2,initial_joints={})
        final=mission.sample_preview(plan,plan['duration_s'],initial_joints={})
        for module in plan['visual_4ws_geometry']['modules'].values():
            steer,wheel=module['steer_joint'],module['wheel_joint']
            self.assertAlmostEqual(middle['joints'][steer],0.)
            self.assertAlmostEqual((middle['joints'][wheel]-initial['joints'][wheel])*module['radius_m'],stage['distance_m']/2)
            self.assertAlmostEqual(final['joints'][steer],0.)

    def test_arm_and_finger_animation_uses_active_cad_joints(self):
        joints=mission.cad_reference_joints()
        self.assertIn('openarm_right_joint4',joints)
        for finger in ('index','middle','ring','pinky'):
            self.assertIn('rh_'+finger+'_mcp_pitch',joints)
            self.assertNotIn('rh_'+finger+'_dip',joints)
        with self.assertRaisesRegex(ValueError,'CAD'):
            mission.InspectionRun(self.plan(),initial_joints={'rh_index_dip':.2})

    def test_visual_arm_and_hand_cue_returns_to_cad_reference(self):
        plan=self.plan();before=0.
        for stage in plan['stages']:
            if stage['kind']=='gesture':break
            before+=stage['duration_s']
        mid=mission.sample_preview(plan,before+stage['duration_s']/2,initial_joints={})
        self.assertAlmostEqual(mid['joints']['openarm_right_joint4'],-math.radians(20))
        self.assertGreater(mid['joints']['rh_index_mcp_pitch'],.2)
        final=mission.sample_preview(plan,plan['duration_s'],initial_joints={})
        self.assertNotIn('openarm_right_joint4',final['joints'])
        self.assertNotIn('lift_joint',mid['joints'])

    def test_hash_and_current_map_are_revalidated(self):
        plan=self.plan();changed=copy.deepcopy(plan);changed['speed_m_s']=.25
        with self.assertRaisesRegex(ValueError,'hash'):mission.validate_plan(changed)
        changed=copy.deepcopy(plan);changed['stages'][0]['duration_s']=.01
        changed.pop('plan_hash');changed['plan_hash']=mission._hash(changed)
        with self.assertRaisesRegex(ValueError,'differs'):mission.validate_plan(changed)
        self.scene['robot_spawn'][0]= -3.5
        with self.assertRaisesRegex(ValueError,'differs'):mission.validate_plan(plan)

    def test_completed_result_is_explicitly_simulated_and_saved_atomically(self):
        with tempfile.TemporaryDirectory() as folder:
            plan=self.plan(gesture=False);path=Path(folder)/'plan.json'
            mission.save_plan(path,plan);self.assertEqual(mission.load_plan(path),plan)
            run=mission.InspectionRun(plan,initial_joints={},result_dir=folder)
            self.finish(run)
            result=json.loads(Path(run.status()['result_path']).read_text())
            self.assertTrue(result['simulated_dwell_completed'])
            self.assertFalse(result['measured_sensor_data'])
            self.assertFalse(result['physical_inspection_verified'])
            self.assertFalse(result['hardware_execution_eligible'])
            self.assertFalse(result['image_capture_available'])
            self.assertFalse(result['validation']['dynamics_checked'])
            self.assertFalse(list(Path(folder).rglob('*.tmp')))
        with self.assertRaisesRegex(ValueError,'runtime'):
            mission.InspectionRun(plan,result_dir='/run/svtrobo-control')

    def test_scene_fixed_pose_is_not_reanchored_and_existing_doors_are_preserved(self):
        plan=self.plan(start_pose=[-4.,0.,0.],initial_door_fractions={'DOOR':1.})
        self.assertEqual(plan['start_pose_xyyaw'],[-4.,0.,0.])
        self.assertEqual(plan['goal_pose_xyyaw'][:2],[3.,0.])
        self.assertNotIn('door_open',[s['kind'] for s in plan['stages']])
        self.assertEqual(mission.InspectionRun(plan).door_fractions,{'DOOR':1.})

    def test_invalid_numbers_and_obstacle_path_are_not_accepted(self):
        for kw in ({'speed':float('inf')},{'speed':.26},{'dwell_s':float('nan')},
                   {'start_pose':[False,0.,0.]},{'initial_door_fractions':{'unknown':1.}}):
            with self.assertRaises(ValueError):self.plan(**kw)
        self.scene['boxes']=[{'center':[0.,0.,1.],'size':[.2,8.,2.]}]
        with self.assertRaisesRegex(ValueError,'No collision-free'):
            self.plan()


if __name__=='__main__':unittest.main()
