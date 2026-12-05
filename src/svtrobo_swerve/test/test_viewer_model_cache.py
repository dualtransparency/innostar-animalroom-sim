"""Tiny local MuJoCo cache fixtures; no robot model, GL or hardware access."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import mujoco
from viewer_model_cache import load_model, model_key


class StudioCacheTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.xml = self.root/'scene.xml'
        self.xml.write_text('<mujoco><worldbody><geom type="sphere" size=".2"/></worldbody></mujoco>')
        self.cache = self.root/'cache'

    def test_warm_binary_matches_model(self):
        first, cold = load_model(self.xml, mujoco, self.cache)
        second, warm = load_model(self.xml, mujoco, self.cache)
        self.assertFalse(cold['cache_hit'])
        self.assertTrue(warm['cache_hit'])
        self.assertEqual(first.ngeom, second.ngeom)
        self.assertEqual(first.geom_size.tolist(), second.geom_size.tolist())

    def test_binary_tamper_recompiles(self):
        _, info = load_model(self.xml, mujoco, self.cache)
        binary = self.cache/(info['key']+'.mjb')
        raw = bytearray(binary.read_bytes());raw[-1] ^= 1;binary.write_bytes(raw)
        _, info = load_model(self.xml, mujoco, self.cache)
        self.assertFalse(info['cache_hit'])

    def test_xml_change_invalidates(self):
        _, first = load_model(self.xml, mujoco, self.cache)
        self.xml.write_text(self.xml.read_text().replace('size=".2"', 'size=".3"'))
        model, changed = load_model(self.xml, mujoco, self.cache)
        self.assertFalse(changed['cache_hit'])
        self.assertNotEqual(first['key'], changed['key'])
        self.assertAlmostEqual(model.geom_size[0][0], .3)

    def test_asset_contents_not_timestamp_bind_key(self):
        asset = self.root/'mesh.stl';asset.write_bytes(b'aa')
        self.xml.write_text('<mujoco><asset><mesh file="mesh.stl"/></asset></mujoco>')
        first, _ = model_key(self.xml, mujoco.__version__)
        asset.write_bytes(b'bb')
        second, _ = model_key(self.xml, mujoco.__version__)
        self.assertNotEqual(first, second)

    def test_includes_fall_back_to_original_loader(self):
        fragment = self.root/'body.xml'
        fragment.write_text('<mujoco><worldbody><geom type="sphere" size=".2"/></worldbody></mujoco>')
        self.xml.write_text('<mujoco><include file="body.xml"/></mujoco>')
        model, info = load_model(self.xml, mujoco, self.cache)
        self.assertEqual(model.ngeom, 1)
        self.assertIsNone(info['key'])
        self.assertFalse(self.cache.exists())


if __name__ == '__main__':
    unittest.main()
