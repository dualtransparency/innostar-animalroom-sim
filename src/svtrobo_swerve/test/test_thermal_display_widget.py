"""Offline Qt check: simultaneous camera views remain independently fresh."""
import os
from pathlib import Path
import sys
import unittest

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
try:
    from PySide6.QtGui import QImage
    from PySide6.QtWidgets import QApplication
    from twin_display_mode import RobotDisplay
except ImportError:
    QApplication = None


@unittest.skipIf(QApplication is None, 'Use .venv-whole-robot for the Qt display check')
class ThermalDisplayWidgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_stacked_views_and_independent_feedback_loss(self):
        widget = RobotDisplay()
        self.addCleanup(widget.close)
        widget.resize(1920, 1080)
        calls = []
        widget.stop_requested.connect(lambda: calls.append('stop'))
        image = QImage(256, 192, QImage.Format.Format_RGB888)
        image.fill(0xAA5522)
        state = dict(camera=dict(valid=True, eyes=dict(left=True, right=True), fps=15.),
                     thermal=dict(valid=True, image_valid=True, available=True, min_c=20.,
                         max_c=35., center_c=23., fps=25., note='Sensor temperature · accuracy unverified'))
        widget.set_data(state, dict(left=image, right=image, thermal=image))
        widget.show()
        self.app.processEvents()
        self.assertTrue(widget.thermal_view.isVisible())
        self.assertTrue(widget.rgb_views.isVisible())
        self.assertLess(widget.rgb_views.geometry().bottom(), widget.thermal_view.geometry().top())
        self.assertIsNotNone(widget.thermal_image.image)
        self.assertTrue(all(eye.image is not None for eye in widget.camera_images.values()))
        self.assertIn('35.0', widget.thermal_metrics.text())
        self.assertIn('accuracy unverified', widget.thermal_note.text())
        self.assertEqual(widget.rgb_status.text(), '15.0 fps')
        self.assertEqual(widget.thermal_status.text(), '25.0 fps')
        state['thermal']['center_c'] = None
        widget.set_data(state, dict(left=image, right=image, thermal=image))
        self.assertIn('20.0', widget.thermal_metrics.text())
        self.assertIn('35.0', widget.thermal_metrics.text())
        self.assertIn('CENTER —', widget.thermal_metrics.text())
        state['thermal'] = dict(valid=False, image_valid=False, available=False,
                                note='Waiting for fresh thermal data')
        widget.set_data(state, dict(left=image, right=image, thermal=image))
        self.assertIsNone(widget.thermal_image.image)
        self.assertNotIn('35.0', widget.thermal_metrics.text())
        self.assertEqual(widget.thermal_status.text(), 'No thermal')
        self.assertIsNotNone(widget.camera_images['left'].image)
        self.assertEqual(widget.rgb_status.text(), '15.0 fps')
        state['thermal'] = dict(valid=True, image_valid=True, available=True, min_c=20.,
                                max_c=35., center_c=23., fps=25.)
        state['camera'] = dict(valid=False, eyes=dict(left=False, right=False))
        widget.set_data(state, dict(left=image, right=image, thermal=image))
        self.assertTrue(all(eye.image is None for eye in widget.camera_images.values()))
        self.assertIsNotNone(widget.thermal_image.image)
        self.assertEqual(widget.rgb_status.text(), 'No image')
        self.assertEqual(widget.thermal_status.text(), '25.0 fps')
        self.assertTrue(widget.thermal_view.isVisible())
        self.assertTrue(widget.rgb_views.isVisible())
        self.assertEqual(calls, [])

    def test_depth_uses_matched_left_or_falls_back_without_stale_depth(self):
        widget = RobotDisplay();self.addCleanup(widget.close)
        raw = QImage(32, 24, QImage.Format.Format_RGB888);raw.fill(0xFF0000)
        rectified = QImage(32, 24, QImage.Format.Format_RGB888);rectified.fill(0x0000FF)
        depth = QImage(32, 24, QImage.Format.Format_RGB888);depth.fill(0x00FF00)
        state = dict(camera=dict(valid=True, eyes=dict(left=True, right=True), fps=15.),
            depth=dict(valid=True, image_valid=True, left_image_valid=True, fps=5.,
                       visualization_range_m=[.3, 8.], note='Stereo depth · accuracy unverified'))
        widget.set_data(state, dict(left=raw, depth_left=rectified, depth=depth))
        self.assertEqual(list(widget.camera_images), ['left'])
        self.assertIs(widget.camera_images['left'].image, rectified)
        self.assertIs(widget.depth_image.image, depth)
        self.assertEqual(widget.rgb_status.text(), '5.0 fps')
        self.assertEqual(widget.depth_status.text(), '5.0 fps')
        self.assertIn('rectified', widget.rgb_note.text())
        widget.set_data(state, dict(left=raw, depth_left=rectified))
        self.assertIs(widget.camera_images['left'].image, raw)
        self.assertIsNone(widget.depth_image.image)
        self.assertEqual(widget.rgb_status.text(), '15.0 fps')
        self.assertIn('unrectified', widget.rgb_note.text())
        state['depth']['valid'] = False
        widget.set_data(state, dict(left=raw, depth_left=rectified, depth=depth))
        self.assertIs(widget.camera_images['left'].image, raw)
        self.assertIsNone(widget.depth_image.image)


if __name__ == '__main__':
    unittest.main()
