"""Offline presentation regression: thermal mounting and sensor independence."""
import copy
import os
from pathlib import Path
import sys
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
try:
    from PySide6.QtGui import QColor, QImage
    from PySide6.QtWidgets import QApplication
    from twin_image_presentation import (ROTATION_METADATA_KEY, SCOPE_METADATA_KEY,
                                         SENSOR_SIZE_METADATA_KEY, rotate_image)
    from twin_display_mode import RobotDisplay
except ImportError:
    QApplication = None


@unittest.skipIf(QApplication is None, 'Use .venv-whole-robot for Qt presentation tests')
class ImagePresentationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def sensor_image(self):
        image = QImage(4, 3, QImage.Format.Format_RGB32)
        for y in range(image.height()):
            for x in range(image.width()):
                image.setPixelColor(x, y, QColor(20 + x * 60, 10 + y * 100, x + y))
        return image

    def test_clockwise_rotation_maps_all_pixels_including_four_corners(self):
        image = self.sensor_image()
        displayed = rotate_image('thermal', image)
        self.assertEqual((displayed.width(), displayed.height()), (3, 4))
        # In screen coordinates, top-left becomes top-right; bottom-left
        # becomes top-left. A rectangular fixture also catches transposition.
        for x, y in ((0, 0), (3, 0), (0, 2), (3, 2)):
            self.assertEqual(displayed.pixelColor(2 - y, x), image.pixelColor(x, y))
        for y in range(3):
            for x in range(4):
                self.assertEqual(displayed.pixelColor(2 - y, x), image.pixelColor(x, y))

    def test_source_unchanged_and_transform_is_explicitly_display_only(self):
        image = self.sensor_image()
        before, cache_key = image.copy(), image.cacheKey()
        displayed = rotate_image('thermal', image)
        self.assertEqual(image, before)
        self.assertEqual(image.cacheKey(), cache_key)
        self.assertEqual(image.text(ROTATION_METADATA_KEY), '')
        self.assertEqual(displayed.text(ROTATION_METADATA_KEY), '90')
        self.assertEqual(displayed.text(SCOPE_METADATA_KEY), 'presentation_only')
        self.assertEqual(displayed.text(SENSOR_SIZE_METADATA_KEY), '4x3')

    def test_cached_display_image_does_not_rotate_twice(self):
        displayed = rotate_image('thermal', self.sensor_image())
        cache_key = displayed.cacheKey()
        self.assertIs(rotate_image('thermal', displayed), displayed)
        copied = QImage(displayed)
        self.assertIs(rotate_image('thermal', copied), copied)
        self.assertEqual(copied.cacheKey(), cache_key)

    def test_other_modalities_and_missing_image_retain_identity(self):
        image = self.sensor_image()
        for key in ('left', 'right', 'depth', 'depth_left', 'rgb'):
            self.assertIs(rotate_image(key, image), image)
        empty = QImage()
        self.assertIs(rotate_image('thermal', empty), empty)

    def test_fullscreen_uses_oriented_cache_and_preserves_sensor_temperatures(self):
        image = self.sensor_image()
        displayed = rotate_image('thermal', image)
        state = {'thermal': {'valid': True, 'image_valid': True, 'available': True,
                             'min_c': 19.1, 'max_c': 38.4, 'center_c': 24.7,
                             'fps': 25., 'note': 'Measured sensor temperature'}}
        before = copy.deepcopy(state)
        widget = RobotDisplay()
        self.addCleanup(widget.close)
        widget.set_data(state, {'thermal': displayed})
        self.assertEqual(state, before)
        self.assertIs(widget.thermal_image.image, displayed)
        self.assertEqual((widget.thermal_image.image.width(), widget.thermal_image.image.height()), (3, 4))
        for temperature in ('19.1', '38.4', '24.7'):
            self.assertIn(temperature, widget.thermal_metrics.text())


if __name__ == '__main__':
    unittest.main()
