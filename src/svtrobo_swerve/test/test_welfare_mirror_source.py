"""Thermal mirror input regressions; synthetic files only, no devices or ROS."""
import hashlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import welfare_mirror_source as mirror


class ThermalMirrorSourceTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name)
        self.now = 100_000_000_000
        self.raw = np.full(mirror.SENSOR_SHAPE, 19000, dtype='<u2')
        self.raw[0, 0], self.raw[0, -1] = 18000, 20000
        self.raw[-1, 0], self.raw[-1, -1] = 18500, 19500
        self.source = mirror.ThermalMirrorSource(
            self.path, now_ns=lambda: self.now, boot_id='current-boot')
        self.record = {
            'schema_version': 1, 'kind': 'thermal', 'read_only': True,
            'online': True, 'boot_id': 'current-boot', 'sequence': 15,
            'monotonic_ns': self.now - 20_000_000, 'source_mode': 'live',
            'temperature': {'available': True},
            'image': {'path': '/must/not/read/pseudocolor.jpg'},
        }
        self.publish()

    def publish(self, raw=None):
        if raw is not None:
            self.raw = raw
        stream = io.BytesIO()
        np.save(stream, self.raw, allow_pickle=False)
        payload = stream.getvalue()
        (self.path / 'thermal_temperature_1.npy').write_bytes(payload)
        self.record['temperature_frame'] = {
            'path': str(self.path / 'thermal_temperature_1.npy'),
            'sha256': hashlib.sha256(payload).hexdigest(),
            'shape': list(mirror.SENSOR_SHAPE), 'dtype': '<u2', 'unit': 'kelvin_x64',
        }
        self.metadata()

    def metadata(self):
        temporary = self.path / 'record.tmp'
        temporary.write_text(json.dumps(self.record), encoding='utf-8')
        temporary.replace(self.path / 'thermal.json')

    def test_grayscale_comes_from_raw_temperature_and_is_rotated_then_mirrored(self):
        result = self.source.read_frame()
        self.assertTrue(result['live'])
        self.assertEqual(result['gray8'].shape, (256, 192))
        # Clockwise then horizontal mirror maps old TL,TR,BL,BR to TL,BL,TR,BR.
        np.testing.assert_array_equal(result['gray8'][[0, 0, -1, -1], [0, -1, 0, -1]],
                                      [0, 63, 255, 191])
        self.assertEqual(result['gray_source'], 'temperature_matrix')
        self.assertTrue(result['gray8'].flags.c_contiguous)
        self.assertFalse(result['gray8'].flags.writeable)
        unmirrored = mirror.ThermalMirrorSource(
            self.path, mirror=False, now_ns=lambda: self.now, boot_id='current-boot')
        np.testing.assert_array_equal(unmirrored.read_frame()['gray8'],
                                      np.fliplr(result['gray8']))

    def test_repeated_version_reuses_single_array_without_json_or_matrix_reads(self):
        first = self.source.read_frame()
        second = self.source.read_frame()
        self.assertTrue(first['new_frame'])
        self.assertFalse(second['new_frame'])
        self.assertIs(first['gray8'], second['gray8'])
        self.assertEqual((self.source.metadata_reads, self.source.matrix_reads), (1, 1))
        self.metadata()  # Same frame, new JSON inode; still no second NPY read.
        self.assertIs(first['gray8'], self.source.read_frame()['gray8'])
        self.assertEqual((self.source.metadata_reads, self.source.matrix_reads), (2, 1))

    def test_age_recomputed_without_new_file_and_stale_pixels_never_exposed(self):
        self.assertTrue(self.source.read_frame()['live'])
        self.now += 610_000_000
        stale = self.source.read_frame()
        self.assertFalse(stale['live'])
        self.assertIsNone(stale['gray8'])
        self.assertEqual(stale['reason'], 'stale')
        self.assertEqual(self.source.matrix_reads, 1)

    def test_frame_that_expires_during_read_is_rejected(self):
        self.source._now_ns = iter([self.now, self.now + 700_000_000]).__next__
        result = self.source.read_frame()
        self.assertFalse(result['live'])
        self.assertIsNone(result['gray8'])
        self.assertEqual(result['reason'], 'stale')

    def test_new_capture_timestamp_changes_version_even_for_identical_pixels(self):
        first = self.source.read_frame()
        self.record.update(sequence=16, monotonic_ns=self.now)
        self.metadata()
        second = self.source.read_frame()
        self.assertTrue(second['new_frame'])
        self.assertNotEqual(first['frame_id'], second['frame_id'])
        self.assertEqual(self.source.matrix_reads, 2)

    def test_offline_replay_boot_future_invalid_and_warmup_records_reject_pixels(self):
        original = dict(self.record)
        for change, reason in [
                ({'online': False, 'error': 'Camera disconnected'}, 'collector_offline'),
                ({'source_mode': 'replay'}, 'not_live'),
                ({'boot_id': 'previous-boot'}, 'wrong_boot'),
                ({'monotonic_ns': self.now + 1}, 'future_stamp'),
                ({'monotonic_ns': 0}, 'timestamp_invalid'),
                ({'sequence': True}, 'timestamp_invalid'),
                ({'temperature': {'available': False}}, 'temperature_unavailable'),
                ({'read_only': False}, 'metadata_invalid'),
                ({'temperature_frame': None}, 'matrix_invalid')]:
            with self.subTest(change=change):
                self.record = dict(original, **change)
                self.metadata()
                result = self.source.read_frame()
                self.assertFalse(result['live'])
                self.assertIsNone(result['gray8'])
                self.assertEqual(result['reason'], reason)
        self.assertEqual(self.source.matrix_reads, 0)

    def test_offline_after_valid_frame_never_retains_visible_pixels(self):
        self.assertTrue(self.source.read_frame()['live'])
        self.record['online'] = False
        self.metadata()
        self.assertIsNone(self.source.read_frame()['gray8'])

    def test_rolling_file_hash_race_rejects_frame_without_repeated_io(self):
        (self.path / 'thermal_temperature_1.npy').write_bytes(b'new-slot-not-yet-published')
        first = self.source.read_frame()
        self.assertEqual(first['reason'], 'matrix_invalid')
        self.assertIn('换帧', first['detail'])
        self.assertFalse(self.source.read_frame()['live'])
        self.assertEqual(self.source.matrix_reads, 1)
        self.record.update(sequence=16, monotonic_ns=self.now)
        self.publish()
        self.assertTrue(self.source.read_frame()['live'])

    def test_path_outside_telemetry_directory_and_symlink_rejected(self):
        external = self.path / 'outside'
        external.mkdir()
        (external / 'pixels.npy').write_bytes((self.path / 'thermal_temperature_1.npy').read_bytes())
        for path in (external / 'pixels.npy', self.path / 'linked.npy'):
            if path.name == 'linked.npy':
                path.symlink_to(external / 'pixels.npy')
            self.record['temperature_frame']['path'] = str(path)
            self.metadata()
            result = self.source.read_frame()
            self.assertFalse(result['live'])
            self.assertEqual(result['reason'], 'matrix_invalid')

    def test_bad_npy_header_dtype_shape_truncation_and_oversize_rejected(self):
        for array in (np.zeros((256, 192), dtype='<u2'),
                      np.zeros(mirror.SENSOR_SHAPE, dtype=np.float32),
                      np.zeros(mirror.SENSOR_SHAPE, dtype=object)):
            with self.subTest(dtype=array.dtype, shape=array.shape):
                stream = io.BytesIO()
                np.save(stream, array, allow_pickle=True)
                self.assertRaises(ValueError, mirror._decode_temperature, stream.getvalue())
        payload = (self.path / 'thermal_temperature_1.npy').read_bytes()
        self.assertRaises(ValueError, mirror._decode_temperature, payload[:-2])
        (self.path / 'thermal_temperature_1.npy').write_bytes(b'0' * (mirror.MAX_MATRIX_BYTES + 1))
        result = self.source.read_frame()
        self.assertFalse(result['live'])
        self.assertIn('大小', result['detail'])

    def test_corrupt_temperature_plane_rejected_but_uniform_scene_valid(self):
        self.publish(np.zeros(mirror.SENSOR_SHAPE, dtype='<u2'))
        self.assertFalse(self.source.read_frame()['live'])
        self.record['sequence'] += 1
        self.publish(np.full(mirror.SENSOR_SHAPE, 19000, dtype='<u2'))
        frame = self.source.read_frame()
        self.assertTrue(frame['live'])
        self.assertTrue(np.all(frame['gray8'] == 127))

    def test_missing_and_malformed_metadata_never_use_previous_frame(self):
        self.assertTrue(self.source.read_frame()['live'])
        (self.path / 'thermal.json').unlink()
        self.assertEqual(self.source.read_frame()['reason'], 'metadata_missing')
        for invalid in ('not json', '[]', '{"schema_version": 99}'):
            (self.path / 'thermal.json').write_text(invalid)
            frame = self.source.read_frame()
            self.assertFalse(frame['live'])
            self.assertIsNone(frame['gray8'])
            self.assertEqual(frame['reason'], 'metadata_invalid')

    def test_source_never_uses_image_decoder_or_camera_device(self):
        # All input accesses must remain within the temporary telemetry folder.
        real_open = mirror.os.open
        paths = []
        def checked_open(path, *args, **kwargs):
            paths.append(Path(path))
            self.assertEqual(Path(path).parent, self.path)
            self.assertNotEqual(Path(path).suffix, '.jpg')
            return real_open(path, *args, **kwargs)
        with patch.object(mirror.os, 'open', side_effect=checked_open):
            self.assertTrue(self.source.read_frame()['live'])
        self.assertEqual({path.suffix for path in paths}, {'.json', '.npy'})


if __name__ == '__main__':
    unittest.main()
