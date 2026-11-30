"""Contract checks across CAD parameters, physical cage dimensions and semantic IDs."""
import json, unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]

class AssetContracts(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.s=json.loads((ROOT/'assets/scene.json').read_text())
        cls.g=json.loads((ROOT/'assets/scene_graph.json').read_text())

    def test_unique_and_resolvable_graph(self):
        nodes=self.g['nodes'];ids={n['id'] for n in nodes}
        self.assertEqual(len(ids),len(nodes))
        for edge in self.g['edges']:
            self.assertIn(edge['source'],ids);self.assertIn(edge['target'],ids)
        for shape in self.s['boxes']+self.s['parts']:self.assertIn(shape['semantic_id'],ids)

    def test_capacity_and_consistent_targets(self):
        nodes=self.g['nodes']
        self.assertEqual(sum(n['type']=='cage_unit' for n in nodes),82)
        self.assertEqual(sum(n['type']=='compartment' for n in nodes),164)
        self.assertEqual(len({t['compartment_id'] for t in self.s['inspection_targets']}),164)
        for room in self.s['rooms']:
            targets=[t for t in self.s['inspection_targets'] if t['room_id']==room['id']]
            count=11 if room['id']=='W321' else 15
            self.assertEqual(len(targets),count*4)
            for side in ['L','R']:
                self.assertEqual({t['cage_unit_id'].rsplit('-',1)[1] for t in targets if '-'+side+'-' in t['cage_unit_id']},set(map(str,range(1,count+1))))
            for t in targets:
                self.assertGreater(np.linalg.norm(np.array(t['approach'][:2])-t['position'][:2]),1.0)

    def test_cage_envelope_and_tray_gap(self):
        cage=next(n for n in self.g['nodes'] if n['type']=='cage_unit')
        cx,cy,_=cage['position'];cid=cage['id']
        parts=[p for p in self.s['parts'] if p['id'].startswith(cid+'__') and p.get('category')!='animal']
        all_bounds=[]
        for p in parts:
            if p['type']=='box':
                c=np.array(p['center']);extent=np.array(p['size'])/2;lo,hi=c-extent,c+extent
            else:
                a,b=np.array(p['a']),np.array(p['b']);u=(b-a)/np.linalg.norm(b-a)
                extent=p['radius']*np.sqrt(np.maximum(0,1-u*u));lo=np.minimum(a,b)-extent;hi=np.maximum(a,b)+extent
            all_bounds.extend([lo,hi])
        extent=np.ptp(all_bounds,axis=0)
        np.testing.assert_allclose(extent,[.8,.9,2.16],atol=1e-8)
        for tier in ['D','U']:
            tray=next(p for p in parts if p['id'].endswith(tier+'_flush_tray'))
            deck=next(p for p in parts if p['id'].endswith(tier+'_floor_0'))
            gap=deck['a'][2]-deck['radius']-(tray['center'][2]+tray['size'][2]/2)
            self.assertAlmostEqual(gap,.120,places=8)

    def test_simulated_animal_occupancy_and_envelopes(self):
        nodes={n['id']:n for n in self.g['nodes']}
        animals=[n for n in nodes.values() if n['type']=='simulated_animal']
        self.assertEqual(len(animals),164)
        occupied={e['target'] for e in self.g['edges'] if e['relation']=='occupies' and e.get('status')=='simulated'}
        self.assertEqual(len(occupied),164)
        for animal in animals:
            self.assertEqual(animal['occupancy'],'simulated')
            self.assertIsNone(animal['real_subject_id'])
            self.assertEqual(animal['behavior_model'],'seeded_smooth_SE3_no_limb_joints')
            comp=nodes[animal['compartment_id']];center=np.array(comp['position'])
            for p in (p for p in self.s['parts'] if p['semantic_id']==animal['id']):
                self.assertFalse(p['collision'])
                if p['type']=='ellipsoid':
                    lo=np.array(p['center'])-p['radii'];hi=np.array(p['center'])+p['radii']
                else:
                    lo=np.minimum(p['a'],p['b'])-p['radius'];hi=np.maximum(p['a'],p['b'])+p['radius']
                self.assertTrue(np.all(lo>=center-np.array(comp['dimensions'])/2),p['id'])
                self.assertTrue(np.all(hi<=center+np.array(comp['dimensions'])/2),p['id'])

    def test_full_id_label_textures(self):
        nodes={n['id'] for n in self.g['nodes']}
        labels=[d for d in self.s['labels'] if d.get('physical_plate')]
        self.assertEqual(len(labels),246)
        self.assertEqual(len({d['id'] for d in labels}),246)
        for label in labels:
            self.assertIn(label['semantic_id'],nodes)
            self.assertEqual(label['text'],label['semantic_id'])
            self.assertTrue((ROOT/'assets/labels'/(label['semantic_id']+'.png')).is_file())

    def test_cad_scale_and_door_clearances(self):
        scale=self.s['config']['cad_to_world']['metres_per_raw_unit']
        self.assertAlmostEqual(scale*44.005868,4.4,places=5)
        for n in self.g['nodes']:
            if n['type']=='door':self.assertGreater(n['clear_width'],.98)

    def test_camera_and_gimbal_semantics_match_robot(self):
        import mujoco
        model=mujoco.MjModel.from_xml_path(str(ROOT/'robot/mobile_aloha.xml'))
        nodes={n['id']:n for n in self.g['nodes']}
        for name in ['torso_lift','head_pan','head_tilt']:
            joint=nodes['robot-joint-'+name]
            np.testing.assert_allclose(joint['limits'],model.joint(name).range,atol=1e-8)
        self.assertEqual(nodes['robot-zed2i']['nominal_zero_pitch_optical_height_m'],[.5,1.75])
        for eye in ['zed_left','zed_right']:
            self.assertEqual(nodes['robot-'+eye]['mujoco_camera'],model.camera(eye).name)

if __name__=='__main__':unittest.main()
