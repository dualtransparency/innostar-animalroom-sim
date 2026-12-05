"""Offline format, framing, recording and device-isolation tests for Tiny-1C."""
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import tiny1c_telemetry as thermal
from telemetry_common import fresh


def source_frame(temp=None):
    yuyv = np.zeros((thermal.HEIGHT, thermal.WIDTH, 2), np.uint8)
    yuyv[:, :, 0] = np.arange(thermal.WIDTH, dtype=np.uint8)
    yuyv[:, :, 1] = 128
    if temp is None:
        temp = np.full((thermal.HEIGHT, thermal.WIDTH), 19072, dtype='<u2')  # 24.85 C
    return yuyv.tobytes() + temp.astype('<u2').tobytes()


class FormatTests(unittest.TestCase):
    def test_planes_endianness_units_and_center_are_preserved(self):
        values = np.full((192, 256), 19072, dtype='<u2')
        values[0, 0] = 18000
        values[-1, -1] = 20000
        values[96, 128] = 19500
        image, raw, temp, stats = thermal.decode_frame(source_frame(values))
        self.assertEqual(image.shape, (192, 256, 2))
        self.assertEqual(image[100, 77].tolist(), [77, 128])
        self.assertEqual(raw[0, 0], 18000)
        self.assertAlmostEqual(float(temp[96, 128]), 19500 / 64 - 273.15, places=4)
        self.assertAlmostEqual(stats['min_c'], 18000 / 64 - 273.15, places=4)
        self.assertAlmostEqual(stats['max_c'], 20000 / 64 - 273.15, places=4)
        self.assertEqual(stats['center_c'], float(temp[96, 128]))
        self.assertTrue(stats['available'])
        self.assertFalse(stats['calibration_verified'])

    def test_zero_sentinel_and_non_temperature_planes_never_become_valid_temperatures(self):
        for value in (0, 65535, 100, 60000):
            with self.subTest(value=value):
                _, raw, _, stats = thermal.decode_frame(source_frame(np.full((192, 256), value)))
                self.assertFalse(stats['available'])
                self.assertIsNone(stats['min_c'])
                self.assertIsNone(stats['max_c'])
                self.assertIsNone(stats['center_c'])
                self.assertEqual(int(raw[0, 0]), value)

    def test_warmup_does_not_publish_temperature_and_uniform_valid_scene_is_allowed(self):
        _, _, _, stats = thermal.decode_frame(source_frame(), warmed_up=False)
        self.assertFalse(stats['available'])
        self.assertEqual(stats['reason'], 'startup_warmup')
        _, _, _, stats = thermal.decode_frame(source_frame())
        self.assertTrue(stats['available'])
        self.assertEqual(stats['min_c'], stats['max_c'])

    def test_observed_dual_plane_startup_blank_is_never_238_degrees(self):
        observed_blank = b'\x00\x80' * (thermal.FRAME_BYTES // 2)
        for warmed_up in (False, True):
            with self.subTest(warmed_up=warmed_up):
                image, raw, temp, stats = thermal.decode_frame(observed_blank, warmed_up=warmed_up)
                self.assertFalse(stats['available'])
                self.assertEqual(stats['reason'], 'startup_blank_frame')
                self.assertIsNone(stats['max_c'])
                self.assertTrue(np.all(np.isnan(temp)))
                self.assertTrue(np.all(raw == 0x8000))
                self.assertEqual(image[0, 0].tolist(), [0, 128])
        # The temperature number alone is not a sentinel: retain a real
        # uniform field when the image half differs from the observed blank.
        _, _, _, stats = thermal.decode_frame(source_frame(np.full((192, 256), 0x8000)))
        self.assertTrue(stats['available'])
        self.assertAlmostEqual(stats['max_c'], 238.85, places=4)

    def test_invalid_center_is_null_while_isolated_invalid_pixels_do_not_bias_extrema(self):
        values = np.full((192, 256), 19072, dtype='<u2')
        values[96, 128] = 65535
        _, raw, temp, stats = thermal.decode_frame(source_frame(values))
        self.assertTrue(stats['available'])
        self.assertIsNone(stats['center_c'])
        self.assertEqual(stats['invalid_pixels'], 1)
        self.assertTrue(np.isnan(temp[96, 128]))
        self.assertEqual(raw[96, 128], 65535)
        self.assertAlmostEqual(stats['max_c'], 24.85, places=4)

    def test_bad_frame_lengths_are_rejected_before_decode(self):
        raw = source_frame()
        for bad in (b'', raw[:98304], raw[:-1], raw + b'\0'):
            with self.assertRaises(ValueError):
                thermal.decode_frame(bad)


class IdentityTests(unittest.TestCase):
    def create_usb(self, root, name, vendor, product):
        directory = root / name
        directory.mkdir()
        for field, value in [('idVendor', vendor), ('idProduct', product),
                             ('speed', '480'), ('serial', 'test-only')]:
            (directory / field).write_text(value)

    def test_ignores_zed_and_refuses_ambiguous_tiny_cameras(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.create_usb(root, 'zed', '2b03', 'f880')
            with self.assertRaises(RuntimeError):
                thermal.validate_camera(root)
            self.create_usb(root, 'tiny', '0bda', '5840')
            self.assertEqual(thermal.validate_camera(root)['usb_path'], 'tiny')
            self.create_usb(root, 'tiny-second', '0bda', '5840')
            with self.assertRaises(RuntimeError):
                thermal.validate_camera(root)


class DeploymentTests(unittest.TestCase):
    def test_default_temperature_warmup_covers_cold_start(self):
        self.assertGreaterEqual(thermal.parser().parse_args([]).warmup_seconds, 9)

    def test_installed_helper_is_preferred_over_manual_build(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.assertEqual(thermal.default_helper(root), root / 'build/tiny1c_capture')
            installed = root / 'install/svtrobo_swerve/lib/svtrobo_swerve/tiny1c_capture'
            installed.parent.mkdir(parents=True)
            installed.touch()
            self.assertEqual(thermal.default_helper(root), installed)

    def test_service_and_manual_environment_share_canonical_lock(self):
        with tempfile.TemporaryDirectory() as directory:
            canonical = Path(directory)
            with patch.dict(os.environ, {'XDG_RUNTIME_DIR': '/run/user/1000'}):
                manual = thermal.capture_lock_path(canonical)
            with patch.dict(os.environ, {'XDG_RUNTIME_DIR': '/run/svtrobo-telemetry'}):
                service = thermal.capture_lock_path(canonical)
            self.assertEqual(manual, service)
            self.assertEqual(manual, canonical / 'svtrobo-tiny1c-capture.lock')


class FramingTests(unittest.TestCase):
    def packet(self, sequence=1, monotonic_ns=None, wall_ns=None, **overrides):
        values = {'magic': thermal.FRAME_MAGIC, 'size': thermal.FRAME_BYTES, 'flags': 0,
                  'source_sequence': sequence,
                  'monotonic_ns': time.monotonic_ns() - 1_000_000 if monotonic_ns is None else monotonic_ns,
                  'wall_ns': time.time_ns() - 1_000_000 if wall_ns is None else wall_ns}
        values.update(overrides)
        return thermal.FRAME_HEADER.pack(*values.values()) + source_frame()

    def test_fragmented_sdk_headers_and_frames_preserve_source_sequence_and_gaps(self):
        read_fd, write_fd = os.pipe()
        mono, wall = time.monotonic_ns() - 1_000_000_000, time.time_ns() - 1_000_000_000
        payload = self.packet(1, mono, wall) + self.packet(4, mono + 40000000, wall + 40000000)

        def writer():
            try:
                os.write(write_fd, payload[:7])
                for start in range(7, len(payload), 777):
                    os.write(write_fd, payload[start:start + 777])
            finally:
                os.close(write_fd)

        thread = threading.Thread(target=writer)
        thread.start()
        with os.fdopen(read_fd, 'rb', buffering=0) as stream:
            reader = thermal.RawFrameReader(stream, framed=True)
            self.assertEqual(reader.read_frame(2), source_frame())
            self.assertEqual(reader.source_metadata['source_sequence'], 1)
            self.assertEqual(reader.source_metadata['monotonic_ns'], mono)
            self.assertEqual(reader.read_frame(2), source_frame())
            self.assertEqual(reader.source_metadata['source_sequence'], 4)
            self.assertEqual(reader.source_metadata['source_gap'], 2)
            self.assertEqual(reader.source_metadata['source_frames_dropped'], 2)
            self.assertIsNone(reader.read_frame(2))
        thread.join(timeout=2)
        self.assertFalse(thread.is_alive())

    def test_corrupt_or_future_sdk_headers_are_rejected(self):
        for change in ({'magic': b'badmagic'}, {'size': 1}, {'flags': 1},
                       {'source_sequence': 0}, {'monotonic_ns': 0}, {'wall_ns': 0},
                       {'monotonic_ns': time.monotonic_ns() + 60_000_000_000},
                       {'wall_ns': time.time_ns() + 60_000_000_000}):
            with self.subTest(change=change), tempfile.TemporaryFile() as stream:
                stream.write(self.packet(**change))
                stream.seek(0)
                with self.assertRaises(ValueError):
                    thermal.RawFrameReader(stream, framed=True).read_frame(1)

    def test_sdk_repeated_or_reordered_sequence_and_monotonic_time_are_rejected(self):
        mono, wall = time.monotonic_ns() - 1_000_000_000, time.time_ns() - 1_000_000_000
        for seq, stamp in ((1, mono + 1), (3, mono - 1), (2, mono)):
            with self.subTest(seq=seq, stamp=stamp), tempfile.TemporaryFile() as stream:
                stream.write(self.packet(2, mono, wall) + self.packet(seq, stamp, wall + 1))
                stream.seek(0)
                reader = thermal.RawFrameReader(stream, framed=True)
                reader.read_frame(1)
                with self.assertRaises(ValueError):
                    reader.read_frame(1)

    def test_truncated_sdk_header_or_payload_cannot_become_successful_eof(self):
        packet = self.packet()
        for content in (packet[:7], packet[:40], packet[:-1]):
            with self.subTest(length=len(content)), tempfile.TemporaryFile() as stream:
                stream.write(content)
                stream.seek(0)
                with self.assertRaisesRegex(OSError, 'Truncated'):
                    thermal.RawFrameReader(stream, framed=True).read_frame(1)

    def test_delayed_pipe_frame_keeps_callback_time_and_does_not_become_fresh(self):
        callback_mono, callback_wall = time.monotonic_ns() - 2_000_000_000, time.time_ns() - 2_000_000_000
        with tempfile.TemporaryFile() as stream:
            stream.write(self.packet(1, callback_mono, callback_wall))
            stream.seek(0)
            reader = thermal.RawFrameReader(stream, framed=True)
            reader.read_frame(1)
            record = thermal.frame_envelope(0, reader.source_metadata)
        self.assertEqual(record['monotonic_ns'], callback_mono)
        self.assertEqual(record['host_timestamp_ns'], callback_wall)
        self.assertEqual(record['timestamp_source'], 'host_sdk_callback')
        self.assertGreater(record['host_receive_monotonic_ns'], callback_mono)
        self.assertGreaterEqual(record['frame_age_s'], 2)
        self.assertFalse(fresh(record))

    def test_fragmented_pipe_preserves_two_full_frames(self):
        expected = source_frame()
        read_fd, write_fd = os.pipe()

        def writer():
            try:
                payload = expected * 2
                for start in range(0, len(payload), 777):
                    os.write(write_fd, payload[start:start + 777])
            finally:
                os.close(write_fd)

        thread = threading.Thread(target=writer)
        thread.start()
        with os.fdopen(read_fd, 'rb', buffering=0) as stream:
            reader = thermal.RawFrameReader(stream)
            self.assertEqual(reader.read_frame(2), expected)
            self.assertEqual(reader.read_frame(2), expected)
            self.assertIsNone(reader.read_frame(2))
        thread.join(timeout=2)
        self.assertFalse(thread.is_alive())

    def test_truncated_frame_is_error_not_eof_success(self):
        with tempfile.TemporaryFile() as stream:
            stream.write(b'\0' * 100)
            stream.seek(0)
            with self.assertRaisesRegex(OSError, 'Truncated'):
                thermal.RawFrameReader(stream).read_frame(1)

    def test_empty_live_pipe_times_out_and_stop_interrupts(self):
        read_fd, write_fd = os.pipe()
        try:
            with os.fdopen(read_fd, 'rb', buffering=0) as stream:
                reader = thermal.RawFrameReader(stream)
                with self.assertRaises(TimeoutError):
                    reader.read_frame(.01)
                self.assertIsNone(reader.read_frame(1, running=lambda: False))
        finally:
            os.close(write_fd)


class StorageTests(unittest.TestCase):
    def test_preview_hashes_and_npy_preserve_source_temperature(self):
        raw = source_frame()
        image, values, temps, stats = thermal.decode_frame(raw)
        bgr = thermal.preview_bgr(image, temps, stats)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'thermal.json'
            ref, matrix = thermal.write_frame_files(output, 3, bgr, values)
            self.assertTrue(Path(ref['path']).name.endswith('_1.jpg'))
            self.assertEqual(thermal.hashlib.sha256(Path(ref['path']).read_bytes()).hexdigest(), ref['sha256'])
            self.assertTrue(np.array_equal(np.load(matrix['path'], allow_pickle=False), values))

    def test_recording_limit_closes_at_frame_boundary_and_preserves_timestamps(self):
        raw = source_frame()
        image, values, temps, stats = thermal.decode_frame(raw)
        bgr = thermal.preview_bgr(image, temps, stats)
        metadata = {'sequence': 123, 'host_timestamp_ns': 456, 'monotonic_ns': 789, 'temperature': stats,
                    'timestamp_source': 'host_sdk_callback', 'source_sequence': 150,
                    'source_gap': 2, 'source_frames_dropped': 26, 'host_receive_ns': 900}
        with tempfile.TemporaryDirectory() as directory:
            recorder = thermal.SequenceRecorder(Path(directory) / 'seq', thermal.FRAME_BYTES)
            recorder.append(raw, metadata, bgr, values)
            recorder.append(raw, metadata, bgr, values)
            self.assertFalse(recorder.active)
            self.assertEqual(recorder.frames, 1)
            self.assertEqual(recorder.reason, 'recording_size_limit')
            self.assertEqual((recorder.directory / 'frames.bin').read_bytes(), raw)
            timestamp = json.loads((recorder.directory / 'timestamps.jsonl').read_text())
            self.assertEqual(timestamp['host_timestamp_ns'], 456)
            self.assertEqual(timestamp['byte_offset'], 0)
            self.assertEqual(timestamp['source_sequence'], 150)
            self.assertEqual(timestamp['source_frames_dropped'], 26)
            self.assertEqual(timestamp['source_gap'], 2)
            self.assertEqual(timestamp['timestamp_source'], 'host_sdk_callback')
            self.assertEqual(timestamp['host_receive_ns'], 900)
            manifest = json.loads((recorder.directory / 'manifest.json').read_text())
            self.assertTrue(manifest['complete'])
            with self.assertRaises(FileExistsError):
                thermal.SequenceRecorder(recorder.directory, thermal.FRAME_BYTES)

    def test_replay_never_launches_helper_or_validates_usb_and_finishes_offline(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'source.bin'
            source.write_bytes(source_frame() * 2)
            with patch.object(thermal.subprocess, 'Popen', side_effect=AssertionError('USB helper forbidden')):
                with patch.object(thermal, 'validate_camera', side_effect=AssertionError('USB identity forbidden')):
                    code = thermal.main(['--input-raw', str(source), '--output', str(root / 'thermal.json'),
                                         '--warmup-seconds', '0', '--record-dir', str(root / 'record')])
            self.assertEqual(code, 0)
            final = json.loads((root / 'thermal.json').read_text())
            self.assertFalse(final['online'])
            self.assertEqual(final['sequence'], 2)
            self.assertFalse(final['temperature']['available'])
            self.assertEqual(final['recording']['frames'], 2)
            manifest = json.loads((root / 'record/manifest.json').read_text())
            self.assertTrue(manifest['complete'])
            self.assertEqual((root / 'record/frames.bin').read_bytes(), source.read_bytes())

    def test_replay_cannot_overwrite_live_telemetry_and_duration_must_be_finite(self):
        with self.assertRaises(SystemExit):
            thermal.main(['--input-raw', '/unused'])
        with self.assertRaises(SystemExit):
            thermal.main(['--duration', 'nan'])


if __name__ == '__main__':
    unittest.main()
