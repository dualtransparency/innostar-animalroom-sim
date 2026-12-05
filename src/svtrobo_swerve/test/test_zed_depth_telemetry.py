"""Offline metric disparity, stereo integrity, calibration and freshness checks."""
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import zed_depth_telemetry as depth
from telemetry_common import BOOT_ID, envelope, fresh


CALIBRATION = '''[LEFT_CAM_VGA]
fx=266.505
fy=266.46
cx=333.92
cy=186.00775
k1=-0.0718212
k2=0.0530249
p1=-0.000548521
p2=-0.000782653
k3=-0.0212935
[RIGHT_CAM_VGA]
fx=266.7975
fy=266.7125
cx=330.475
cy=183.06575
k1=-0.0779425
k2=0.0628225
p1=-0.000558029
p2=-0.000524824
k3=-0.0261711
[STEREO]
Baseline=119.92
TY=-0.103002
TZ=0.331802
RX_VGA=-5.05413e-05
CV_VGA=0.00189227
RZ_VGA=0.000487356
'''


def engine_in(root):
    path = root / 'SN37220230.conf'
    path.write_text(CALIBRATION)
    return depth.CpuStereoDepth(depth.load_calibration(path))


def pair_metadata(root, size=(depth.HEIGHT, depth.WIDTH, 3)):
    record = envelope('zed', 12)
    record.update(paired_hid_serial=depth.SERIAL, size_each_eye=[672, 376],
                  size_stereo=[1344, 376], rectified=False, images={})
    for side, value in [('left', 30), ('right', 90)]:
        image = np.full(size, value, np.uint8)
        _, jpg = cv2.imencode('.jpg', image)
        path = root / f'{side}.jpg'
        path.write_bytes(jpg.tobytes())
        record['images'][side] = {'path': str(path), 'sha256': depth.hashlib.sha256(jpg).hexdigest()}
    (root / 'zed.json').write_text(json.dumps(record))
    return record


class PairConsumerTests(unittest.TestCase):
    def test_hash_matched_stereo_pair_uses_one_source_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            record = pair_metadata(root)
            pair = depth.read_stereo_pair(root / 'zed.json')
            self.assertEqual(pair.source['sequence'], record['sequence'])
            self.assertEqual(pair.left.shape, (376, 672, 3))
            self.assertEqual(int(pair.left[100, 100, 0]), 30)
            self.assertEqual(int(pair.right[100, 100, 0]), 90)
            with self.assertRaises(depth.NoNewFrame):
                depth.read_stereo_pair(root / 'zed.json', last_monotonic_ns=record['monotonic_ns'])

    def test_source_process_restart_with_sequence_zero_recovers_on_new_stamp(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            record = pair_metadata(root)
            previous_stamp = record['monotonic_ns']
            record.update(sequence=0, monotonic_ns=time.monotonic_ns())
            (root / 'zed.json').write_text(json.dumps(record))
            pair = depth.read_stereo_pair(root / 'zed.json', last_monotonic_ns=previous_stamp)
            self.assertEqual(pair.source['sequence'], 0)
            for stamp in (previous_stamp, previous_stamp - 1):
                record.update(sequence=999999, monotonic_ns=stamp)
                (root / 'zed.json').write_text(json.dumps(record))
                with self.assertRaises(depth.NoNewFrame):
                    depth.read_stereo_pair(root / 'zed.json', last_monotonic_ns=previous_stamp)

    def test_rotated_slot_is_rejected_instead_of_mixing_frames(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            pair_metadata(root)
            (root / 'right.jpg').write_bytes((root / 'left.jpg').read_bytes())
            with self.assertRaisesRegex(depth.InputUnavailable, 'slot changed'):
                depth.read_stereo_pair(root / 'zed.json')

    def test_wrong_boot_serial_future_stale_and_already_rectified_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            record = pair_metadata(root)
            for field, value in [('boot_id', 'previous-boot'), ('paired_hid_serial', 'another-camera'),
                                 ('monotonic_ns', time.monotonic_ns() + 10**9),
                                 ('monotonic_ns', time.monotonic_ns() - 10**9),
                                 ('rectified', True), ('size_each_eye', [336, 188])]:
                with self.subTest(field=field, value=value):
                    (root / 'zed.json').write_text(json.dumps({**record, field: value}))
                    with self.assertRaises(depth.InputUnavailable):
                        depth.read_stereo_pair(root / 'zed.json')

    def test_wrong_decoded_shape_and_path_escape_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            record = pair_metadata(root, size=(188, 336, 3))
            with self.assertRaisesRegex(depth.InputUnavailable, 'shape'):
                depth.read_stereo_pair(root / 'zed.json')
            child = root / 'inner'
            child.mkdir()
            with self.assertRaisesRegex(depth.InputUnavailable, 'outside'):
                depth.read_hashed_jpeg(record['images']['left'], child)


class CalibrationTests(unittest.TestCase):
    def test_factory_translation_units_and_rectified_focal_baseline(self):
        with tempfile.TemporaryDirectory() as directory:
            engine = engine_in(Path(directory))
            np.testing.assert_allclose(engine.calibration['translation_m'], [-.11992, -.000103002, .000331802])
            np.testing.assert_allclose(engine.calibration['rotation_vector_rad'], [-5.05413e-5, .00189227, .000487356])
            self.assertAlmostEqual(engine.focal_px, 269.3648664590614, places=5)
            self.assertAlmostEqual(engine.focal_baseline_m_px, 32.3023703461621, places=5)
            self.assertAlmostEqual(engine.provenance()['raw_baseline_m'], .11992)

    def test_missing_ty_tz_cannot_silently_become_zero(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'SN37220230.conf'
            path.write_text(CALIBRATION.replace('TY=-0.103002\n', ''))
            with self.assertRaises(depth.configparser.Error):
                depth.load_calibration(path)


class MetricDepthTests(unittest.TestCase):
    def test_half_resolution_focal_scaling_preserves_metric_depth(self):
        cv2.setNumThreads(1)
        with tempfile.TemporaryDirectory() as directory:
            full = engine_in(Path(directory))
            half = depth.CpuStereoDepth(full.calibration, scale=.5)
            self.assertEqual(half.size, (336, 188))
            self.assertEqual(half.num_disparities, 64)
            self.assertEqual(half.left_maps[0].shape, (188, 336))
            self.assertAlmostEqual(half.baseline_m, full.baseline_m, places=9)
            # alpha=0 recrops the smaller output slightly; use its actual P1,
            # not an assumed exact 0.5 multiplier on the original focal length.
            self.assertAlmostEqual(half.focal_px, 135.76283678695737, places=5)
            gray = np.random.default_rng(34).integers(0, 256, (188, 336), dtype=np.uint8)
            gray = cv2.GaussianBlur(gray, (3, 3), 0)
            left = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            right = np.zeros_like(left)
            right[:, :-8] = left[:, 8:]
            result = half.estimate_rectified(left, right)
            region = result[15:-15, 85:-85]
            self.assertGreater(float(np.isfinite(region).mean()), .9)
            self.assertAlmostEqual(float(np.nanmedian(region)), half.focal_baseline_m_px / 8, delta=.03)
            self.assertAlmostEqual(float(np.nanmedian(region)), full.focal_baseline_m_px / 16, delta=.03)

    def test_metric_units_consistency_roi_and_invalid_values(self):
        left = np.full((8, 64), 8, np.float32)
        right = np.full_like(left, -8)
        roi = (2, 1, 60, 6)
        result = depth.depth_from_disparities(left, right, 3.2, roi, roi)
        self.assertAlmostEqual(float(result[3, 32]), .4)
        self.assertTrue(np.isnan(result[0, 32]))
        self.assertTrue(np.isnan(result[3, 5]))
        for value in (0, np.nan, .1, 20):
            with self.subTest(value=value):
                candidate = left.copy()
                candidate[3, 32] = value
                result = depth.depth_from_disparities(candidate, right, 3.2, roi, roi)
                self.assertTrue(np.isnan(result[3, 32]))
        right[3, 24] = -3  # left x=32 projects to right x=24
        result = depth.depth_from_disparities(left, right, 3.2, roi, roi)
        self.assertTrue(np.isnan(result[3, 32]))

    def test_turbo_near_blue_far_red_and_invalid_black(self):
        colored = depth.colorize_depth(np.array([[.3, 8, np.nan, .2, 9]], np.float32))
        self.assertGreater(int(colored[0, 0, 0]), int(colored[0, 0, 2]))
        self.assertGreater(int(colored[0, 1, 2]), int(colored[0, 1, 0]))
        self.assertTrue(np.all(colored[0, 2:] == 0))

    def test_sgbm_synthetic_known_shift_recovers_metric_depth(self):
        cv2.setNumThreads(1)
        with tempfile.TemporaryDirectory() as directory:
            engine = engine_in(Path(directory))
            gray = np.random.default_rng(12).integers(0, 256, (376, 672), dtype=np.uint8)
            gray = cv2.GaussianBlur(gray, (3, 3), 0)
            left = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            right = np.zeros_like(left)
            right[:, :-16] = left[:, 16:]
            result = engine.estimate_rectified(left, right)
            # Both matching directions require their full 128-pixel search
            # support; assess the common interior, not the right invalid band.
            region = result[30:-30, 170:-170]
            self.assertGreater(float(np.isfinite(region).mean()), .9)
            self.assertAlmostEqual(float(np.nanmedian(region)), engine.focal_baseline_m_px / 16, delta=.03)


class OutputTests(unittest.TestCase):
    def test_output_preserves_source_time_and_metric_nan_matrix(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            engine = engine_in(root)
            source = pair_metadata(root)
            pair = depth.read_stereo_pair(root / 'zed.json')
            matrix = np.full((376, 672), 2.0, np.float32)
            matrix[:30] = np.nan
            output = root / 'zed_depth.json'
            record = depth.write_result(output, 0, pair, engine, matrix, pair.left, time.monotonic_ns())
            self.assertEqual(record['monotonic_ns'], source['monotonic_ns'])
            self.assertEqual(record['source_sequence'], source['sequence'])
            self.assertFalse(record['depth_accuracy_verified'])
            saved = np.load(record['depth_frame']['path'], allow_pickle=False)
            self.assertEqual(saved.dtype, np.dtype('<f4'))
            self.assertTrue(np.all(np.isnan(saved[:30])))
            self.assertEqual(float(saved[100, 100]), 2.0)
            self.assertEqual(depth.hashlib.sha256(Path(record['image']['path']).read_bytes()).hexdigest(), record['image']['sha256'])

    def test_expired_input_cannot_be_published_as_fresh_depth(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            engine = engine_in(root)
            pair_metadata(root)
            pair = depth.read_stereo_pair(root / 'zed.json')
            pair.source['monotonic_ns'] = time.monotonic_ns() - 10**9
            with self.assertRaisesRegex(depth.InputUnavailable, 'stale'):
                depth.write_result(root / 'depth.json', 0, pair, engine,
                                   np.full((376, 672), 2, np.float32), pair.left, time.monotonic_ns())
            self.assertFalse((root / 'depth.json').exists())
            self.assertFalse(fresh(depth.offline_record(0, 'stale')))


if __name__ == '__main__':
    unittest.main()
