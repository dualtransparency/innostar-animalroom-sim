"""Scene ownership and asset composition without loading large robot meshes."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import animalroom_scene as scene

try:
    import mujoco
except ImportError:
    mujoco = None


FIXTURE = '''<mujoco>
  <compiler angle="radian"/>
  <worldbody>
    <body name="door"><joint name="door_hinge" type="hinge" range="0 2"/>
      <geom type="box" size=".2 .02 .5" mass="1"/></body>
    <body name="animal" mocap="true" pos="2 3 1"><geom type="sphere" size=".1"/></body>
    <body name="robot/base_link" pos="1 2 0"><freejoint name="robot/floating_base_joint"/>
      <geom type="sphere" size=".1" mass="1" contype="0" conaffinity="0"/>
      <body><joint name="robot/finger" range="-1 1"/>
        <geom type="sphere" size=".05" mass=".1"/>
        <camera name="robot/dengo_left_estimated" fovy="70"/>
        <body pos="0 0 .1"><joint name="robot/mimic" range="-2 2"/>
          <geom type="sphere" size=".03" mass=".1"/></body>
      </body>
    </body>
  </worldbody>
  <actuator><position name="door_motor" joint="door_hinge"/></actuator>
</mujoco>'''


@unittest.skipIf(mujoco is None, 'Run with the existing whole-robot MuJoCo environment')
class OwnershipTests(unittest.TestCase):
    def adapter(self, xml=FIXTURE, extra_doors=()):
        model = mujoco.MjModel.from_xml_string(xml)
        semantic = {'robot_spawn': [1, 2, 0], 'doors': [dict(id='door', joint='door_hinge',
                    actuator='door_motor', open_angle_rad=math.pi / 2)] + list(extra_doors)}
        return scene.AnimalRoomPose(model, scenario_id='fixture', scene=semantic,
                model_path=Path('/tmp/fixture.xml'), model_sha256='fixture',
                mimics=[dict(joint='mimic', source='finger', multiplier=1.8, offset=.02)])

    def test_robot_update_preserves_environment_state_and_controls(self):
        pose = self.adapter()
        pose.set_door_fraction('door', .6)
        door = pose.model.joint('door_hinge')
        pose.data.qvel[door.dofadr[0]] = .125
        pose.data.mocap_pos[0] = [2.2, 3.1, 1.3]
        pose.data.ctrl[0] = .7
        pose.apply({'joints': {'finger': .4}, 'base_pose':
                    {'xyz': [4, 5, 0], 'quaternion_wxyz': [2, 0, 0, 0]}})
        self.assertAlmostEqual(pose.data.qpos[door.qposadr[0]], .6 * math.pi / 2)
        self.assertAlmostEqual(pose.data.qvel[door.dofadr[0]], .125)
        self.assertEqual(pose.data.mocap_pos[0].tolist(), [2.2, 3.1, 1.3])
        self.assertEqual(pose.data.ctrl.tolist(), [.7])
        self.assertEqual(pose.frame()['base_pose']['xyz'], [4., 5., 0.])
        self.assertEqual(pose.frame()['base_pose']['quaternion_wxyz'], [1., 0., 0., 0.])
        self.assertAlmostEqual(pose.data.qpos[pose.joints['mimic']], .74)
        self.assertEqual(pose.frame()['joints'], {'finger': .4})

    def test_unobserved_robot_resets_to_spawn_not_environment_origin(self):
        pose = self.adapter()
        pose.apply({'joints': {}})
        self.assertEqual(pose.frame()['base_pose']['xyz'], [1., 2., 0.])

    def test_rejected_frames_do_not_partially_write(self):
        pose = self.adapter()
        for frame in ({'joints': {'door_hinge': .8}}, {'joints': {'finger': .2, 'mimic': .4}},
                      {'joints': {'finger': math.nan}},
                      {'joints': {'finger': .3}, 'base_pose': {'xyz': [1, 2, 3], 'quaternion_wxyz': [0]*4}}):
            before = pose.data.qpos.copy()
            with self.assertRaises(ValueError):
                pose.apply(frame)
            self.assertEqual(pose.data.qpos.tolist(), before.tolist())

    def test_door_fraction_cannot_address_robot_or_write_actuators(self):
        pose = self.adapter()
        before = pose.frame()
        pose.set_door_fraction('door', 1.)
        self.assertEqual(pose.frame(), before)
        self.assertEqual(pose.data.ctrl.tolist(), [0.])
        for door, fraction in [('robot/finger', .5), ('door', 1.1), ('door', math.nan), ('door', True)]:
            with self.assertRaises(ValueError):
                pose.set_door_fraction(door, fraction)

    def test_robot_actuator_rejected_even_when_door_is_allowed(self):
        xml = FIXTURE.replace('</actuator>', '<motor name="robot/motor" joint="robot/finger"/></actuator>')
        with self.assertRaisesRegex(ValueError, 'Only declared simulated door'):
            self.adapter(xml)

    def test_environment_time_changes_no_robot_pose_and_resets_seed_on_rewind(self):
        calls = []
        class Motion:
            def __init__(self, model, semantic, seed):
                calls.append(('new', seed))
            def update(self, data, t):
                calls.append(('time', t));data.mocap_pos[0, 0] = t
        pose = self.adapter()
        pose._animal_factory = Motion
        pose._animals = Motion(pose.model, pose.scene, pose._animal_seed)
        before = pose.frame()
        pose.set_environment_time(3.)
        pose.set_environment_time(1.)
        self.assertEqual(pose.frame(), before)
        self.assertEqual(sum(row[0] == 'new' for row in calls), 2)
        self.assertEqual(pose.data.time, 1.)
        for t in (-1, math.inf, True):
            with self.assertRaises(ValueError):pose.set_environment_time(t)

    def test_estimated_camera_is_never_declared_calibrated(self):
        pose = self.adapter()
        info = pose.camera_info()
        self.assertTrue(info['available'])
        self.assertFalse(info['calibrated'])
        self.assertEqual(info['source'], 'CAD_proxy')
        self.assertEqual(info['vertical_fov_deg'], 70.)

    def test_batch_matches_sequential_with_one_forward_and_no_controls(self):
        sequential, batched = self.adapter(), self.adapter()
        class Motion:
            def update(self, data, t):
                data.mocap_pos[0] = [t, t / 2, 1.]
        for pose in (sequential, batched):
            pose._animals = Motion()
            pose.data.ctrl[0] = .7
        frame = {'joints': {'finger': .3}, 'base_pose':
                 {'xyz': [4, 5, 0], 'quaternion_wxyz': [2, 0, 0, 0]}}
        sequential.apply(frame)
        sequential.set_door_fraction('door', .6)
        sequential.set_environment_time(3.)
        with patch.object(batched, '_forward', wraps=batched._forward) as forward:
            batched.apply_scene_frame(frame, 3., {'door': .6})
            self.assertEqual(forward.call_count, 1)
        for name in ('qpos', 'qvel', 'mocap_pos', 'mocap_quat', 'ctrl', 'xpos'):
            self.assertEqual(getattr(batched.data, name).tolist(),
                             getattr(sequential.data, name).tolist(), name)
        self.assertEqual(batched.data.time, sequential.data.time)
        self.assertEqual(batched.data.ctrl.tolist(), [.7])

    def test_batch_does_not_change_unmentioned_door_position_or_velocity(self):
        extra_body = '''<body name="other_door"><joint name="other_hinge" type="hinge"/>
                        <geom type="box" size=".2 .02 .5" mass="1"/></body>'''
        pose = self.adapter(FIXTURE.replace('<worldbody>', '<worldbody>' + extra_body),
                            [dict(id='other', joint='other_hinge', open_angle_rad=1.4)])
        pose.set_door_fraction('other', .4)
        other = pose.model.joint('other_hinge')
        pose.data.qvel[other.dofadr[0]] = .123
        pose.apply_scene_frame({'joints': {}}, 2., {'door': .8})
        self.assertAlmostEqual(pose.door_fractions['other'], .4)
        self.assertAlmostEqual(pose.data.qvel[other.dofadr[0]], .123)
        self.assertAlmostEqual(pose.door_fractions['door'], .8)

    def test_invalid_batch_is_atomic_across_pose_doors_clock_and_animals(self):
        pose = self.adapter()
        pose.apply_scene_frame({'joints': {'finger': .2}}, 2., {'door': .5})
        before = {name: getattr(pose.data, name).copy() for name in
                  ('qpos', 'qvel', 'mocap_pos', 'mocap_quat', 'ctrl')}
        bad = [({'joints': {'finger': .8}}, math.inf, {'door': .9}),
               ({'joints': {'finger': .8}}, 1., {'door': .9, 'missing': .2}),
               ({'joints': {'finger': .8}}, 1., {'door': 1.2}),
               ({'joints': {'finger': .8}}, 1., []),
               ({'joints': {'mimic': .5}}, 1., {'door': .9}),
               ({'joints': {'finger': 1e308}}, 1., {'door': .9}),
               ({'joints': {}, 'base_pose': {'xyz': [0, 0, 0],
                 'quaternion_wxyz': [1e308]*4}}, 1., {'door': .9})]
        for frame, seconds, doors in bad:
            with patch.object(pose, '_forward', wraps=pose._forward) as forward:
                with self.assertRaises(ValueError):pose.apply_scene_frame(frame, seconds, doors)
                forward.assert_not_called()
            for name, value in before.items():
                self.assertEqual(getattr(pose.data, name).tolist(), value.tolist(), name)
            self.assertEqual(pose.data.time, 2.)
            self.assertEqual(pose._environment_time, 2.)

    def test_display_fk_matches_forward_transforms_and_ray_without_dynamics(self):
        import numpy as np
        pose=self.adapter()
        frame={'joints':{'finger':.45},'base_pose':{'xyz':[1.2,2.4,.1],
                'quaternion_wxyz':[math.cos(.3),0,0,math.sin(.3)]}}
        pose.kinematic_only=False;pose.apply_scene_frame(frame,2.,{'door':.7})
        fields=('xpos','xmat','geom_xpos','geom_xmat','cam_xpos','cam_xmat','light_xpos','light_xdir','xanchor')
        before={name:getattr(pose.data,name).copy() for name in fields}
        hit=np.array([-1],dtype=np.int32)
        ray=pose.mj.mj_ray(pose.model,pose.data,np.array([4.,3.,1.]),np.array([-1.,0.,0.]),None,True,-1,hit)
        pose.kinematic_only=True
        with patch.object(pose.mj,'mj_forward',side_effect=AssertionError('No dynamics forward')):
            pose.apply_scene_frame(frame,2.,{'door':.7})
        for name,expected in before.items():np.testing.assert_allclose(getattr(pose.data,name),expected,atol=1e-12)
        self.assertEqual(pose.mj.mj_ray(pose.model,pose.data,np.array([4.,3.,1.]),np.array([-1.,0.,0.]),None,True,-1,hit),ray)

    def test_binary_cache_preserves_model_and_rejects_checksum_corruption(self):
        pose=self.adapter();key='a'*64
        with tempfile.TemporaryDirectory() as folder:
            scene._save_cached_model(folder,key,pose.model,{'fixture':True})
            model=scene._load_cached_model(folder,key)
            self.assertEqual(model.ngeom,pose.model.ngeom)
            self.assertEqual(model.nmesh,pose.model.nmesh)
            self.assertEqual(model.joint('robot/finger').name,'robot/finger')
            binary=Path(folder)/(key+'.mjb')
            binary.write_bytes(b'corrupted-cache')
            self.assertIsNone(scene._load_cached_model(folder,key))

    def test_compile_workspace_release_keeps_owned_model_and_data_valid(self):
        model=scene._compile_composed_model('<mujoco><worldbody><geom name="floor" type="plane" size="2 2 .1"/></worldbody></mujoco>',
            '<mujoco><worldbody><body name="base_link"><freejoint name="floating_base_joint"/><geom name="base" type="box" size=".1 .1 .1" mass="1"/></body></worldbody></mujoco>',
            [1,2,.3],True)
        report=scene.release_display_memory()
        data=mujoco.MjData(model);mujoco.mj_forward(model,data)
        self.assertEqual(model.ngeom,2)
        self.assertEqual(model.body('robot/base_link').name,'robot/base_link')
        self.assertAlmostEqual(float(data.qpos[0]),1.)
        self.assertAlmostEqual(float(data.qpos[1]),2.)
        self.assertIsInstance(report['gc_collected'],int)

    def test_compiler_asset_cache_clear_preserves_live_mesh_model(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as folder:
            mesh=Path(folder)/'tetra.obj'
            mesh.write_text('v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n')
            model=mujoco.MjModel.from_xml_string(f'<mujoco><asset><mesh name="tetra" file="{mesh}"/></asset><worldbody><geom type="mesh" mesh="tetra"/></worldbody></mujoco>')
            vertices=model.mesh_vert.copy();faces=model.mesh_face.copy()
            report=scene.release_display_memory(clear_compiler_cache=True)
            self.assertTrue(report['compiler_cache_cleared'])
            self.assertEqual(report['compiler_cache_after_bytes'],0)
            np.testing.assert_array_equal(model.mesh_vert,vertices)
            np.testing.assert_array_equal(model.mesh_face,faces)
            data=mujoco.MjData(model);mujoco.mj_forward(model,data)
            self.assertTrue(np.isfinite(data.geom_xpos).all())

    def test_cold_scene_reloads_verified_binary_before_creating_pose(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);environment=root/'environment.xml';robot=root/'robot.xml'
            semantic=root/'scene.json';mimics=root/'mimics.json'
            environment.write_text('<mujoco><worldbody><geom type="plane" size="2 2 .1"/></worldbody></mujoco>')
            robot.write_text('<mujoco><worldbody><body name="base_link"><freejoint name="floating_base_joint"/><geom type="box" size=".1 .1 .1" mass="1"/></body></worldbody></mujoco>')
            semantic.write_text(json.dumps(dict(robot_spawn=[1,2,0],doors=[])))
            mimics.write_text('[]')
            resources=dict(environment=environment,scene=semantic,animal_motion=root/'unused.py',revision='fixture')
            with patch.object(scene,'scenario_resources',return_value=resources),patch.object(scene,'DEFAULT_MIMICS',mimics),patch.object(scene,'_animal_motion_class',return_value=None):
                with patch.object(scene,'_load_cached_model',wraps=scene._load_cached_model) as lookup:
                    pose=scene.load_scenario('dog',robot_model=robot,cache_dir=root/'cache')
                    self.assertEqual(lookup.call_count,2)
                self.assertTrue(pose.metadata['compiled_model_reloaded'])
                self.assertFalse(pose.metadata['cache_hit'])
                self.assertEqual(pose.frame()['base_pose']['xyz'],[1.,2.,0.])
                with patch.object(scene,'_compile_composed_model',side_effect=AssertionError('Warm cache must not compile')):
                    warm=scene.load_scenario('dog',robot_model=robot,cache_dir=root/'cache')
                self.assertTrue(warm.metadata['cache_hit'])
                self.assertFalse(warm.metadata['compiled_model_reloaded'])
                self.assertEqual(warm.frame(),pose.frame())

    def test_follow_camera_avoids_wall_without_hiding_scene_geometry(self):
        xml=FIXTURE.replace('<worldbody>','<worldbody><geom name="north_wall" type="box" pos="1 3.3 1" size="3 .1 1"/>')
        pose=self.adapter(xml);camera=pose.mj.MjvCamera()
        camera.lookat[:]=[1,2,.9];camera.distance=3.2;camera.elevation=-22;camera.azimuth=-90
        before=pose.data.qpos.copy();count=pose.model.ngeom
        result=scene.choose_follow_camera(pose,camera)
        self.assertTrue(result['applied']);self.assertFalse(result['occluded'])
        self.assertNotEqual(camera.azimuth,-90)
        self.assertIn('north_wall',result['candidates'][0]['occluders'])
        self.assertEqual(pose.model.ngeom,count);self.assertEqual(pose.data.qpos.tolist(),before.tolist())
        self.assertFalse(scene.choose_follow_camera(object(),camera)['applied'])


class XmlTests(unittest.TestCase):
    def test_render_profile_is_guarded_and_changes_only_optional_flags(self):
        from types import SimpleNamespace
        mj=SimpleNamespace(mjtRndFlag=SimpleNamespace(mjRND_SHADOW=0,mjRND_REFLECTION=1))
        renderer=SimpleNamespace(scene=SimpleNamespace(flags=[1,1,1]))
        result=scene.apply_render_profile(renderer,mj)
        self.assertTrue(result['applied']);self.assertFalse(result['geometry_changed'])
        self.assertEqual(renderer.scene.flags,[0,0,1])
        self.assertFalse(scene.apply_render_profile(object(),mj)['applied'])
    def test_cache_key_changes_when_mesh_or_texture_contents_change(self):
        with tempfile.TemporaryDirectory() as folder:
            asset=Path(folder)/'part.stl';asset.write_bytes(b'first-version')
            xml=f'<mujoco><asset><mesh file="{asset}"/></asset></mujoco>'
            first,_=scene._model_cache_key(xml,'<mujoco/>','{}')
            asset.write_bytes(b'second-version')
            second,_=scene._model_cache_key(xml,'<mujoco/>','{}')
            self.assertNotEqual(first,second)
            with self.assertRaises(ValueError):scene._cache_paths('/run/svtrobo-control',first)
    def test_robot_extraction_removes_studio_and_resolves_meshes(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'model.xml'
            path.write_text('''<mujoco><compiler meshdir="meshes"/>
              <asset><mesh name="part" file="part.stl"/><texture name="sky" type="skybox"/></asset>
              <worldbody><geom name="display_floor"/><light name="studio"/>
                <body name="base_link"><body name="zed2i_left_optical_frame"/></body></worldbody>
              <option gravity="0 0 0"/><visual/><equality/></mujoco>''')
            root = ET.fromstring(scene.robot_only_xml(path))
            self.assertEqual([n.tag for n in root.find('worldbody')], ['body'])
            self.assertIsNone(root.find('option'))
            self.assertIsNone(root.find('visual'))
            self.assertEqual(root.find('asset/mesh').get('file'), str(Path(folder)/'meshes/part.stl'))
            self.assertEqual(root.find('.//camera').get('quat'), '0 1 0 0')
            self.assertIn('display_floor', path.read_text())

    def test_reduced_detail_retains_contacts_animals_labels_and_frames(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'environment.xml'
            root = ET.Element('mujoco');world = ET.SubElement(root, 'worldbody')
            for i in range(8):
                ET.SubElement(world, 'geom', name=f'cage__rod_{i}', type='cylinder', size='.002', contype='0', conaffinity='0')
            ET.SubElement(world, 'geom', name='cage__collision', type='cylinder', size='.002', contype='1', conaffinity='1')
            ET.SubElement(world, 'geom', name='cage__label', type='box', size='.1 .01 .1', contype='0', conaffinity='0')
            body = ET.SubElement(world, 'body', name='animal')
            ET.SubElement(body, 'geom', name='animal__small', type='cylinder', size='.001', contype='0', conaffinity='0')
            ET.ElementTree(root).write(path)
            full, count = scene.environment_xml(path)
            self.assertEqual(count, 0)
            reduced, count = scene.environment_xml(path, detail='reduced')
            self.assertEqual(count, 6)
            names = {n.get('name') for n in ET.fromstring(reduced).iter('geom')}
            self.assertTrue({'cage__collision', 'cage__label', 'animal__small'} <= names)
            self.assertEqual(len(list(ET.fromstring(full).iter('geom'))), 11)

    def test_revision_pin_rejects_an_unreviewed_checkout(self):
        with tempfile.TemporaryDirectory() as folder:
            repo = Path(folder);(repo/'.git').mkdir()
            (repo/'.git/HEAD').write_text('0'*40)
            with self.assertRaisesRegex(ValueError, 'revision changed'):
                scene.scenario_resources('dog', repository=repo)
            with self.assertRaises(ValueError):scene.scenario_resources('../other', repository=repo)


if __name__ == '__main__':
    unittest.main()
