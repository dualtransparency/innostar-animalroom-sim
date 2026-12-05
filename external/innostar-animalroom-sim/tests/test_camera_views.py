"""Actual MuJoCo RGB/depth rendering and deterministic manual-control checks."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')

import time
import unittest

import mujoco
import numpy as np

from sim.camera_views import CameraViews, colorize_depth


PLANE_SCENE = '''<mujoco>
  <visual><global offwidth="160" offheight="100"/><map znear=".01" zfar="20"/></visual>
  <statistic extent="5"/>
  <worldbody>
    <light pos="0 0 4"/>
    <geom type="plane" size="5 5 .1" rgba=".2 .6 .1 1"/>
    <camera name="zed_left" pos="0 0 2" fovy="55"/>
  </worldbody>
</mujoco>'''


class CameraViewTests(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string(PLANE_SCENE)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.views = CameraViews(self.model, gui=False, width=160, height=100)

    def tearDown(self):
        self.views.close()

    def test_rgb_and_optical_axis_depth_buffers(self):
        rgb, depth = self.views.capture(self.model, self.data)
        self.assertEqual(rgb.shape, (100, 160, 3))
        self.assertEqual(rgb.dtype, np.uint8)
        self.assertEqual(depth.shape, (100, 160))
        self.assertEqual(depth.dtype, np.float32)
        self.assertGreater(float(rgb[:, :, 1].mean()), float(rgb[:, :, 0].mean()))
        # All image rays hit one horizontal plane. Optical-axis depth is 2 m
        # everywhere, while Euclidean ray range would grow toward the corners.
        np.testing.assert_allclose(depth, 2., atol=2e-4)
        self.model.cam_pos[0, 2] = 3.
        mujoco.mj_forward(self.model, self.data)
        second_rgb, second_depth = self.views.capture(self.model, self.data)
        np.testing.assert_allclose(second_depth, 3., atol=3e-4)
        self.assertEqual(second_rgb.dtype, np.uint8)
        np.testing.assert_allclose(depth, 2., atol=2e-4)  # returned buffers own memory

    def test_fixed_depth_colour_scale_and_invalid(self):
        depth = np.array([[.1, .2, 4.1, 8., 9., np.nan, 0., np.inf]])
        rgb = colorize_depth(depth)
        np.testing.assert_array_equal(rgb[0, 0], [255, 255, 255])
        np.testing.assert_array_equal(rgb[0, 1], [240, 54, 40])
        np.testing.assert_array_equal(rgb[0, 3], [45, 55, 160])
        np.testing.assert_array_equal(rgb[0, 4:], 0)
        self.assertTrue(np.isnan(depth[0, 5]))

    def test_manual_sync_and_deadman_without_gui(self):
        values = {'torso_lift': .3, 'head_pan': .5, 'head_tilt': -.2}
        self.views.set_joint_state(values)
        self.views.key_callback(ord('M'))
        self.views.key_callback(ord('W'))
        control = self.views.poll_controls()
        self.assertEqual(control['mode'], 'manual')
        self.assertEqual(control['joint_targets'], values)
        self.assertEqual(control['twist'], (.2, 0.))
        # Expire queued movement deterministically without sleeping.
        self.views._keys['w'] = time.monotonic()-1
        self.assertEqual(self.views.poll_controls()['twist'], (0., 0.))
        self.views.key_callback(ord('W'))
        self.views.key_callback(32)
        control = self.views.poll_controls()
        self.assertTrue(control['paused'])
        self.assertEqual(control['twist'], (0., 0.))
        self.views.key_callback(ord('M'))
        self.assertEqual(self.views.poll_controls()['joint_targets'], {})

    def test_closed_camera_rejects_capture(self):
        self.views.close()
        self.assertFalse(self.views.alive)
        with self.assertRaises(RuntimeError):
            self.views.capture(self.model, self.data)


if __name__ == '__main__':
    unittest.main()
