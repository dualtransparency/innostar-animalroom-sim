"""Pure lab-scene artifact checks; no MuJoCo model or physical device loaded."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from facility_execution import load_profile
from facility_lab_scene import build_lab_assets,lab_resources,set_active_profile,active_profile


class LabSceneTests(unittest.TestCase):
    def test_scene_is_equipment_only_and_has_no_actuators(self):
        xml,scene=build_lab_assets();root=ET.fromstring(xml)
        self.assertIsNone(root.find('actuator'));self.assertEqual(scene['animal_instances'],[])
        self.assertEqual(scene['doors'],[]);self.assertEqual(scene['robot_spawn'],[0.,0.,0.])
        self.assertEqual(len(scene['inspection_targets']),4)
        self.assertTrue(all(row['animal_expected'] is False for row in scene['inspection_targets']))
        self.assertTrue(any('equipment' in row['id'] for row in scene['boxes']))
        self.assertTrue(all(row['collision'] is False for row in scene['boxes'] if 'boundary' in row['id']))

    def test_rotated_anchor_preserves_metres_and_heading(self):
        xml,scene=build_lab_assets(start_pose=[10.,20.,math.pi/2])
        self.assertEqual(scene['robot_spawn'],[10.,20.,math.pi/2])
        self.assertAlmostEqual(scene['bounds'][2]-scene['bounds'][0],3.)
        self.assertAlmostEqual(scene['bounds'][3]-scene['bounds'][1],8.)
        first=scene['inspection_targets'][0]
        self.assertAlmostEqual(first['approach'][0],10.)
        self.assertAlmostEqual(first['approach'][1],22.25)
        self.assertAlmostEqual(abs(first['approach'][2]),math.pi)

    def test_right_shelf_uses_right_station_identifiers(self):
        xml,scene=build_lab_assets(load_profile('lab',{'shelf_side':'right'}))
        self.assertTrue(all('-R-' in row['id'] for row in scene['inspection_targets']))
        self.assertTrue(all(row['position'][1]<0 for row in scene['inspection_targets']))

    def test_active_profile_never_persists_alignment_and_cache_binds_origin(self):
        with tempfile.TemporaryDirectory() as directory:
            p=load_profile('lab',{'length_m':7.});path=set_active_profile(p,[2.,3.,.3],cache_dir=directory)
            record=json.loads(path.read_text());self.assertNotIn('alignment',record)
            loaded,pose=active_profile(cache_dir=directory);self.assertEqual(loaded['length_m'],7.);self.assertEqual(pose,[2.,3.,.3])
            resources=lab_resources(cache_dir=directory)
            self.assertEqual(resources['animal_motion'],None);self.assertTrue(resources['environment'].is_file())
            self.assertEqual(json.loads(resources['scene'].read_text())['robot_spawn'],pose)
            other=lab_resources(p,[2.,3.,.5],cache_dir=directory)
            self.assertNotEqual(resources['scene'],other['scene'])


if __name__=='__main__':unittest.main()
