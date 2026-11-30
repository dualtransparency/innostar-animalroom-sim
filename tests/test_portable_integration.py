"""Distribution contracts and external MJCF composition regression checks."""
import tempfile
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from sim.scenarios import ROOT, get_scenario
from sim.integration import compose_robot, FacilityRuntime
from sim.agents import Pose

class PortableIntegrationTests(unittest.TestCase):
    def test_relative_mjcf_resources(self):
        for path in list((ROOT/'assets').rglob('*.xml')) + [ROOT/'robot/mobile_aloha.xml']:
            for item in ET.parse(path).getroot().iter():
                for attr in ['file', 'meshdir', 'texturedir']:
                    if item.get(attr):
                        self.assertFalse(Path(item.get(attr)).is_absolute(), f'{path}: {attr}')

    def test_environments_keep_animals_doors_but_no_robot(self):
        for name, count in [('monkey',164), ('dog',80)]:
            scenario = get_scenario(name)
            model = mujoco.MjModel.from_xml_path(str(scenario.environment))
            data = mujoco.MjData(model)
            self.assertEqual(model.nmocap, count)
            self.assertEqual(model.nu, len(scenario.scene['doors']))
            self.assertEqual(mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'robot_base'),-1)
            with FacilityRuntime(name, model, data) as facility:
                spawn = scenario.scene['robot_spawn']
                facility.update(Pose(*spawn), model.opt.timestep)
                mujoco.mj_step(model,data)
                self.assertTrue(np.isfinite(data.qpos).all())
                self.assertTrue(all(facility.doors.status(d)['state']=='CLOSED' for d in facility.doors.specs))

    def test_packaged_robot_attachment(self):
        for name in ['monkey','dog']:
            _, model, data = compose_robot(name,ROOT/'robot/mobile_aloha.xml')
            self.assertGreaterEqual(model.body('robot/robot_base').id,0)
            self.assertGreaterEqual(model.actuator('robot/wheel_left').id,0)
            self.assertGreaterEqual(model.camera('robot/zed_left').id,0)
            spawn = get_scenario(name).scene['robot_spawn']
            np.testing.assert_allclose(data.body('robot/robot_base').xpos[:2], spawn[:2])

    def test_external_robot_namespacing(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'robot.xml'
            path.write_text('<mujoco><worldbody><body name="custom" pos="0 0 1"><freejoint name="base"/><geom type="sphere" size=".1" mass="1"/></body></worldbody></mujoco>')
            _, model, _ = compose_robot('dog',path,prefix='external/')
            self.assertGreaterEqual(model.body('external/custom').id,0)
            self.assertEqual(model.nq,12)  # 5 facility doors + 7 free-joint qpos
        with self.assertRaises(ValueError):
            compose_robot('dog',ROOT/'robot/mobile_aloha.xml',prefix='')

if __name__ == '__main__':
    unittest.main()
