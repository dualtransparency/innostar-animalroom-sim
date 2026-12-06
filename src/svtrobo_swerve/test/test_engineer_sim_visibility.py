"""Tiny real-MuJoCo visibility checks, without rendering, devices, or audio."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from engineer_sim_visibility import SimAnimalVisibility


def pose_fixture(*, wall='', animal_pos='0 0 -2', scenario='dog', count=1):
    geoms=''.join(f'<geom name="animal_part_{i}" type="sphere" pos="{i*.05} 0 0" size=".15"/>'
                  for i in range(count))
    model=mujoco.MjModel.from_xml_string(f'''<mujoco><worldbody>
      <camera name="robot/dengo_left_estimated" fovy="70"/>
      <body name="robot/zed2i_mount_link"><geom type="sphere" size=".05"/></body>
      <body name="SIM-A" mocap="true" pos="{animal_pos}">{geoms}</body>
      {wall}</worldbody></mujoco>''')
    data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    pose=SimpleNamespace(model=model,data=data,mj=mujoco,prefix='robot/',scenario_id=scenario,
         scene={'animal_instances':[dict(id='SIM-A',compartment_id='A',species='beagle')]})
    def info():
        camera=model.camera('robot/dengo_left_estimated').id
        return dict(available=True,name='robot/dengo_left_estimated',position_m=data.cam_xpos[camera].tolist(),
                    rotation_world_from_camera=data.cam_xmat[camera].reshape(3,3).tolist(),
                    vertical_fov_deg=float(model.cam_fovy[camera]))
    pose.camera_info=info
    return pose


class VisibilityTests(unittest.TestCase):
    def test_first_hit_on_real_animal_geom_is_evidence(self):
        pose=pose_fixture()
        result=SimAnimalVisibility(pose).evaluate({'compartment_id':'A'})
        self.assertTrue(result['visible'],result)
        self.assertEqual(result['source'],'simulation_geometry')
        self.assertEqual(result['animal_label'],'beagle')
        self.assertFalse(result['physical_visibility_verified'])
        self.assertFalse(result['camera_calibrated'])
        self.assertEqual(result['tested_rays'],1)

    def test_wall_blocks_and_budget_stays_bounded(self):
        wall='<geom name="wall" type="box" pos="0 0 -1" size="2 2 .05"/>'
        result=SimAnimalVisibility(pose_fixture(wall=wall,count=8)).evaluate({'compartment_id':'A'})
        self.assertFalse(result['visible'],result)
        self.assertEqual(result['tested_rays'],5)
        self.assertEqual(result['occluders'],['wall'])

    def test_behind_camera_and_outside_fov_do_not_cast(self):
        for position in ('0 0 2','10 0 -2'):
            result=SimAnimalVisibility(pose_fixture(animal_pos=position)).evaluate({'compartment_id':'A'})
            self.assertFalse(result['visible'])
            self.assertEqual(result['tested_rays'],0)

    def test_hidden_proxy_group_is_excluded_like_the_viewer(self):
        wall='<geom name="proxy" group="3" type="box" pos="0 0 -1" size="2 2 .05"/>'
        result=SimAnimalVisibility(pose_fixture(wall=wall)).evaluate({'compartment_id':'A'})
        self.assertTrue(result['visible'],result)

    def test_other_robot_body_is_not_excluded(self):
        arm='<body name="robot/arm"><geom name="arm" type="box" pos="0 0 -1" size="2 2 .05"/></body>'
        result=SimAnimalVisibility(pose_fixture(wall=arm)).evaluate({'compartment_id':'A'})
        self.assertFalse(result['visible'])
        self.assertEqual(result['occluders'],['arm'])

    def test_missing_or_ambiguous_animals_never_claim_visibility(self):
        pose=pose_fixture()
        checker=SimAnimalVisibility(pose)
        self.assertFalse(checker.evaluate({'compartment_id':'missing'})['visible'])
        pose.scene['animal_instances'].append(pose.scene['animal_instances'][0].copy())
        self.assertFalse(SimAnimalVisibility(pose).evaluate({'compartment_id':'A'})['visible'])
        pose.scene['animal_instances']=[]
        self.assertEqual(SimAnimalVisibility(pose).evaluate({'compartment_id':'A'})['evidence'],'scene_has_no_animals')

    def test_evaluation_leaves_all_scene_arrays_unchanged(self):
        pose=pose_fixture()
        fields=('qpos','qvel','ctrl','mocap_pos','mocap_quat','geom_xpos','geom_xmat','cam_xpos','cam_xmat')
        before={field:getattr(pose.data,field).copy() for field in fields}
        checker=SimAnimalVisibility(pose)
        for _ in range(2):checker.evaluate({'compartment_id':'A'})
        for field in fields:np.testing.assert_array_equal(getattr(pose.data,field),before[field])

    def test_missing_camera_and_invalid_budget(self):
        pose=pose_fixture();pose.camera_info=lambda:{'available':False}
        self.assertEqual(SimAnimalVisibility(pose).evaluate({'compartment_id':'A'})['evidence'],'robot_camera_missing')
        for count in (0,6,True):
            with self.assertRaises(ValueError):SimAnimalVisibility(pose,max_rays=count)


if __name__=='__main__':
    unittest.main()
