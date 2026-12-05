"""Measured bottom-card integration with synthetic samples and QImages only."""
import copy
import os
from pathlib import Path
import sys
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))

from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication, QHBoxLayout, QWidget

from twin_modality_strip import ModalityCards


NOW = 10_000_000_000
STAMP = NOW-100_000_000


def snapshot():
    def record(data):
        return dict(valid=True, fresh=True, source_stamp_ns=STAMP, data=data)
    return dict(captured_monotonic_ns=NOW, modalities=dict(
        zed=record(dict(observed_fps=15.)),
        zed_depth=record(dict(available=True, kind='zed_depth', method='opencv_sgbm_cpu',
                             unit='m', observed_fps=5., visualization_range_m=[.3, 8.])),
        thermal=record(dict(observed_fps=25., temperature=dict(available=True,
            unit='degC', min_c=20., max_c=35., center_c=23., calibration_verified=False))),
        distance=dict(record(dict(direction_mapping_verified=True)), channels={
            name: dict(valid=True, source_stamp_ns=STAMP, distance_m=value, direction_verified=True)
            for name, value in [('front', .2), ('right', .5), ('rear', 1.), ('left', 2.)]})),
        image_refs={key: dict(valid=True, source_stamp_ns=STAMP)
                    for key in ('left', 'depth', 'depth_left', 'thermal')})


def decoded_images():
    images = {}
    for key, color in [('left', '#FF0000'), ('depth_left', '#0000FF'),
                       ('depth', '#00FF00'), ('thermal', '#FFA500')]:
        image = QImage(48, 32, QImage.Format.Format_RGB888)
        image.fill(QColor(color))
        images[key] = image
    return images


class ModalityStripIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.host = QWidget()
        self.addCleanup(self.host.close)
        self.cards = ModalityCards(self.host)
        row = QHBoxLayout(self.host)
        for widget in self.cards.widgets.values():
            row.addWidget(widget)

    def test_four_fresh_cards_use_measured_sources_without_rgb_switching(self):
        data, images = snapshot(), decoded_images()
        original = copy.deepcopy(data)
        self.cards.set_measured(data, images, NOW)
        for name in ('rgb', 'thermal', 'depth', 'ranges'):
            self.assertEqual(self.cards.state[name]['source'], 'measured')
        self.assertEqual(self.cards.rgb.image.pixelColor(0, 0), QColor('#FF0000'))
        self.assertEqual(self.cards.depth.image.pixelColor(0, 0), QColor('#00FF00'))
        self.assertTrue(self.cards.state['thermal']['image_valid'])
        self.assertTrue(self.cards.state['thermal']['available'])
        self.assertEqual(self.cards.state['thermal']['max_c'], 35.)
        self.assertFalse(self.cards.state['thermal']['calibration_verified'])
        self.assertTrue(all(channel['valid'] for channel in self.cards.state['ranges']['channels'].values()))
        self.assertEqual(data, original)

    def test_cached_snapshot_expires_with_current_clock(self):
        data, images = snapshot(), decoded_images()
        self.cards.set_measured(data, images, NOW)
        self.cards.set_measured(data, images, NOW+1_000_000_000)
        for name in ('rgb', 'thermal', 'depth'):
            self.assertIsNone(self.cards.widgets[name].image)
        self.assertFalse(self.cards.state['thermal']['available'])
        self.assertTrue(all(not channel['valid'] for channel in self.cards.state['ranges']['channels'].values()))
        self.assertEqual(data['captured_monotonic_ns'], NOW)
        self.assertTrue(data['modalities']['thermal']['fresh'])

    def test_temperature_failure_keeps_thermal_image_and_each_range_ages_independently(self):
        data, images = snapshot(), decoded_images()
        data['modalities']['thermal']['data']['temperature']['available'] = False
        data['modalities']['distance']['channels']['right']['source_stamp_ns'] = NOW-2_000_000_000
        self.cards.set_measured(data, images, NOW)
        self.assertIsNotNone(self.cards.thermal.image)
        self.assertFalse(self.cards.state['thermal']['available'])
        self.assertIsNone(self.cards.state['thermal']['max_c'])
        self.assertFalse(self.cards.state['ranges']['channels']['right']['valid'])
        self.assertTrue(self.cards.state['ranges']['channels']['front']['valid'])
        self.assertEqual(self.cards.state['ranges']['channels']['front']['distance_m'], .2)

    def test_future_missing_or_stale_image_metadata_is_not_displayed(self):
        for mutate in (lambda data: data['image_refs']['left'].update(source_stamp_ns=NOW+1),
                       lambda data: data['image_refs']['left'].pop('source_stamp_ns'),
                       lambda data: data['image_refs']['left'].update(valid=False),
                       lambda data: data['modalities']['zed'].update(fresh=False)):
            data = snapshot()
            mutate(data)
            self.cards.set_measured(data, decoded_images(), NOW)
            self.assertIsNone(self.cards.rgb.image)
            self.assertIsNotNone(self.cards.thermal.image)
        data = snapshot()
        data['image_refs']['depth_left']['source_stamp_ns'] = NOW-2_000_000_000
        self.cards.set_measured(data, decoded_images(), NOW)
        self.assertIsNone(self.cards.depth.image)
        self.assertIsNotNone(self.cards.rgb.image)

    def test_image_ownership_and_unchanged_refresh_does_not_rescale(self):
        data, images = snapshot(), decoded_images()
        self.host.resize(1040, 260)
        self.host.show()
        self.cards.set_measured(data, images, NOW)
        self.app.processEvents()
        counts = {name: self.cards.widgets[name]._scale_count for name in ('rgb', 'thermal', 'depth')}
        original_color = self.cards.rgb.image.pixelColor(0, 0)
        for _ in range(10):
            self.cards.set_measured(data, images, NOW)
            self.app.processEvents()
        self.assertEqual(counts, {name: self.cards.widgets[name]._scale_count for name in counts})
        images['left'].fill(QColor('#123456'))
        self.assertEqual(self.cards.rgb.image.pixelColor(0, 0), original_color)
        self.cards.set_measured(data, images, NOW)
        self.app.processEvents()
        self.assertEqual(self.cards.rgb.image.pixelColor(0, 0), QColor('#123456'))
        self.assertGreater(self.cards.rgb._scale_count, counts['rgb'])


if __name__ == '__main__':
    unittest.main()
