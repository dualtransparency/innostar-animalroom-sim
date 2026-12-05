"""Source/freshness checks using supplied arrays only; no camera or IPC IO."""
import copy
import os
from pathlib import Path
import sys
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))

from PySide6.QtGui import QImage, QColor
from PySide6.QtWidgets import QApplication

from animalroom_modalities import FacilityModalities


NOW = 10_000_000_000
STAMP = NOW-100_000_000


def sample():
    def record(data):
        return {'valid': True, 'fresh': True, 'source_stamp_ns': STAMP, 'data': data}
    modalities = {
        'zed': record({}), 'zed_depth': record({}),
        'thermal': record({'temperature': {'available': True, 'unit': 'degC',
                            'min_c': 20., 'max_c': 30., 'calibration_verified': False}}),
        'zed_imu': dict(record({'yaw_rad': .2, 'vertical_wz_rad_s': .05, 'bias_ready': True}), yaw_valid=True),
        'wheel_odometry': record({'x_m': 5., 'y_m': 6., 'yaw_rad': .3, 'path_m': 7.}),
        'distance': dict(record({}), channels={name: {'valid': True, 'source_stamp_ns': STAMP,
                         'distance_m': 1., 'direction_verified': True}
                         for name in ('front', 'right', 'rear', 'left')}),
    }
    return {'captured_monotonic_ns': NOW, 'modalities': modalities,
            'image_refs': {key: {'valid': True, 'source_stamp_ns': STAMP}
                           for key in ('left', 'depth', 'thermal')}}


def images(keys):
    image = QImage(32, 20, QImage.Format.Format_RGB888)
    image.fill(QColor('#CA0000'))
    return {key: image.copy() for key in keys}


class ModalitiesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.widget = FacilityModalities()

    def tearDown(self):
        self.widget.close()
        self.widget.deleteLater()
        self.app.processEvents()

    def test_simulated_images_never_populate_measured_or_thermal(self):
        self.widget.set_simulation({'state': 'running', 'stage': 'navigate', 'elapsed_s': 2., 'progress': .25},
                                   [1., 2., .3], 4., images(['rgb', 'depth', 'thermal']))
        state = self.widget.state
        self.assertEqual(state['simulation']['source'], 'simulation')
        self.assertEqual(state['simulation']['images'], {'rgb': True, 'depth': True})
        self.assertFalse(state['simulation']['thermal_available'])
        self.assertEqual(state['simulation']['pose_xyyaw'], [1., 2., .3])
        self.assertEqual(self.widget.sim_progress.value(), 250)
        self.assertTrue(all(tile.image is None for tile in self.widget.measured_tiles.values()))
        self.assertFalse(state['measured']['temperature_valid'])
        self.assertIn('Estimated map', self.widget.sim_pose.text())

    def test_fresh_measured_streams_stay_separate_from_simulated_map(self):
        self.widget.set_simulation({}, [1., 2., .3])
        self.widget.set_measured(sample(), images(['left', 'depth', 'thermal']), NOW)
        state = self.widget.state['measured']
        self.assertEqual(state['source'], 'measured')
        self.assertTrue(all(state['images'].values()))
        self.assertTrue(state['temperature_valid'])
        self.assertTrue(state['odometry_valid'])
        self.assertTrue(state['imu_yaw_valid'])
        self.assertEqual(state['ranges_m'], dict.fromkeys(('front', 'right', 'rear', 'left'), 1.))
        self.assertFalse(state['facility_localization_verified'])
        self.assertEqual(self.widget.state['simulation']['pose_xyyaw'], [1., 2., .3])
        self.assertIn('accuracy unverified', self.widget.thermal_note.text())
        self.assertIn('Fresh', self.widget.measured_tiles['left'].note.text())

    def test_cached_snapshot_becomes_stale_even_with_unchanged_valid_flags(self):
        snapshot = sample()
        decoded = images(['left', 'depth', 'thermal'])
        self.widget.set_measured(snapshot, decoded, NOW)
        self.widget.set_measured(snapshot, decoded, NOW+1_000_000_000)
        state = self.widget.state['measured']
        self.assertFalse(any(state['images'].values()))
        self.assertFalse(state['temperature_valid'])
        self.assertFalse(state['odometry_valid'])
        self.assertFalse(state['imu_yaw_valid'])
        self.assertEqual(state['ranges_m'], dict.fromkeys(('front', 'right', 'rear', 'left')))
        self.assertTrue(all(tile.image is None for tile in self.widget.measured_tiles.values()))
        self.assertIn('Stale', self.widget.measured_tiles['left'].note.text())

    def test_capture_provenance_uses_capture_target_and_time_not_live_task(self):
        rgb = images(['rgb'])['rgb']
        self.widget.set_simulation({'state': 'running', 'current_target_id': 'NEXT-CAGE', 'elapsed_s': 80.},
                                   [1., 2., .3], images={'rgb': {'image': rgb,
                                       'target_id': 'OBS-1308-L-U-1', 'captured_sim_s': 12.5}})
        note = self.widget.sim_tiles['rgb'].note.text()
        self.assertIn('LAST INSPECTION CAPTURE', note)
        self.assertIn('OBS-1308-L-U-1', note)
        self.assertIn('12.5 s', note)
        self.assertNotIn('NEXT-CAGE', note)
        self.assertNotIn('80.0 s', note)
        capture = self.widget.state['simulation']['captures']['rgb']
        self.assertEqual(capture['captured_sim_s'], 12.5)
        self.assertFalse(capture['live_feed'])
        self.widget.set_simulation({}, [1., 2., .3], images={})
        self.assertIsNone(self.widget.sim_tiles['rgb'].image)
        self.assertIsNone(self.widget.state['simulation']['captures']['rgb']['target_id'])

    def test_legacy_or_invalid_capture_metadata_is_explicitly_unknown(self):
        rgb = images(['rgb'])['rgb']
        for supplied in (rgb, {'image': rgb, 'captured_sim_s': float('nan')},
                         {'image': rgb, 'captured_sim_s': -1.}):
            self.widget.set_simulation({'elapsed_s': 50.}, [0., 0., 0.], images={'rgb': supplied})
            self.assertIn('LAST INSPECTION CAPTURE', self.widget.sim_tiles['rgb'].note.text())
            self.assertIn('capture time unknown', self.widget.sim_tiles['rgb'].note.text())
            self.assertIsNone(self.widget.state['simulation']['captures']['rgb']['captured_sim_s'])

    def test_invalid_future_or_missing_metadata_does_not_display_images(self):
        for mutate in (lambda s: s['modalities']['zed'].update(fresh=False),
                       lambda s: s['image_refs']['left'].pop('source_stamp_ns'),
                       lambda s: s['image_refs']['left'].update(source_stamp_ns=NOW+1),
                       lambda s: s['image_refs']['left'].update(valid=False)):
            snapshot = sample()
            mutate(snapshot)
            self.widget.set_measured(snapshot, images(['left']), NOW)
            self.assertFalse(self.widget.state['measured']['images']['left'])
            self.assertIsNone(self.widget.measured_tiles['left'].image)

    def test_range_channel_freshness_and_temperature_unavailability(self):
        snapshot = sample()
        snapshot['modalities']['distance']['channels']['right']['source_stamp_ns'] = NOW-2_000_000_000
        snapshot['modalities']['thermal']['data']['temperature'] = {'available': False}
        self.widget.set_measured(snapshot, images(['thermal']), NOW)
        self.assertTrue(self.widget.state['measured']['images']['thermal'])
        self.assertFalse(self.widget.state['measured']['temperature_valid'])
        self.assertIsNone(self.widget.state['measured']['ranges_m']['right'])
        self.assertEqual(self.widget.state['measured']['ranges_m']['front'], 1.)
        self.assertIn('never estimated', self.widget.thermal_note.text())

    def test_narrow_layout_and_wrapper_are_read_only(self):
        snapshot = sample()
        original = copy.deepcopy(snapshot)
        self.widget.set_data({'status': {'state': 'paused'}, 'pose': [0., 0., 0.],
                              'images': images(['rgb'])},
                             {'snapshot': snapshot, 'images': images(['left']), 'now_ns': NOW})
        self.assertEqual(snapshot, original)
        self.widget.resize(360, 600)
        self.widget.show()
        self.app.processEvents()
        self.assertLessEqual(self.widget.minimumSizeHint().width(), 360)
        self.assertFalse(self.widget.grab().isNull())

    def test_hidden_image_updates_defer_scaling_and_keep_latest_owned_frame(self):
        supplied = images(['rgb'])['rgb']
        tile = self.widget.sim_tiles['rgb']
        self.widget.set_simulation({}, [0., 0., 0.], images={'rgb': supplied})
        self.assertEqual(tile._scale_count, 0)
        original_colour = tile.image.pixelColor(0, 0)
        # QImage mutation detaches the caller's bitmap; the stored frame remains
        # stable until a fresh explicit set_simulation call provides that image.
        supplied.fill(QColor('#446C50'))
        self.assertEqual(tile.image.pixelColor(0, 0), original_colour)
        self.widget.set_simulation({}, [0., 0., 0.], images={'rgb': supplied})
        self.assertEqual(tile.image.pixelColor(0, 0), QColor('#446C50'))
        self.assertEqual(tile._scale_count, 0)
        self.widget.resize(420, 1400)
        self.widget.show()
        self.app.processEvents()
        self.assertGreater(tile._scale_count, 0)
        self.assertFalse(tile.preview.pixmap().isNull())

    def test_unchanged_images_do_not_rescale_but_size_changes_do(self):
        supplied = images(['rgb'])
        self.widget.resize(420, 1400)
        self.widget.show()
        self.app.processEvents()
        self.widget.set_simulation({}, [0., 0., 0.], images=supplied)
        self.app.processEvents()
        tile = self.widget.sim_tiles['rgb']
        count = tile._scale_count
        for i in range(20):
            self.widget.set_simulation({'elapsed_s': i}, [0., 0., 0.], images=supplied)
        self.app.processEvents()
        self.assertEqual(tile._scale_count, count)
        self.widget.resize(520, 1400)
        self.app.processEvents()
        self.assertGreater(tile._scale_count, count)

    def test_hidden_stale_measurements_clear_cached_pixmap_before_show(self):
        supplied = images(['left'])
        self.widget.resize(420, 1400)
        self.widget.show()
        self.app.processEvents()
        self.widget.set_measured(sample(), supplied, NOW)
        tile = self.widget.measured_tiles['left']
        self.assertIsNotNone(tile.image)
        self.widget.hide()
        count = tile._scale_count
        self.widget.set_measured(sample(), supplied, NOW+1_000_000_000)
        self.assertIsNone(tile.image)
        self.assertTrue(tile.preview.pixmap().isNull())
        self.widget.show()
        self.app.processEvents()
        self.assertEqual(tile._scale_count, count)
        self.assertFalse(self.widget.state['measured']['images']['left'])


if __name__ == '__main__':
    unittest.main()
