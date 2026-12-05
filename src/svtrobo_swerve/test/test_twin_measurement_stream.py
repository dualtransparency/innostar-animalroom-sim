"""Offline Qt image-stream tests; no GUI event loop, devices or robot clients."""
import copy
import hashlib
import os
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
try:
    from PySide6.QtCore import QBuffer, QIODevice
    from PySide6.QtGui import QColor, QImage
except ImportError:
    QImage = None


@unittest.skipIf(QImage is None, 'Use .venv-whole-robot for Qt stream tests')
class MeasurementStreamTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from twin_measurement_stream import LatestMeasurements, read_measurements
        cls.latest_class = LatestMeasurements
        cls.read = staticmethod(read_measurements)

    def setUp(self):
        self.payloads = {}
        self.image_reads = []
        self.directory = Path('/unused-offline-telemetry')

    def image_ref(self, color='red', stamp=123456789):
        image = QImage(4, 3, QImage.Format.Format_RGB32)
        image.fill(QColor(color))
        image.setPixelColor(0, 0, QColor('yellow'))
        buffer = QBuffer()
        buffer.open(QIODevice.OpenModeFlag.WriteOnly)
        self.assertTrue(image.save(buffer, 'PNG'))
        raw = bytes(buffer.data())
        digest = hashlib.sha256(raw).hexdigest()
        self.payloads[digest] = raw
        return {'valid': True, 'sha256': digest, 'source_stamp_ns': stamp,
                'path': f'/unused-offline-telemetry/{digest}.jpg'}

    def snapshot(self, **refs):
        return {'captured_monotonic_ns': 234567890, 'image_refs': refs,
                'modalities': {'zed_depth': {'valid': True, 'age_s': 0., 'data': {}}}}

    def reader(self, info, directory):
        self.assertEqual(directory, self.directory)
        self.image_reads.append(info['sha256'])
        return self.payloads[info['sha256']]

    def test_retries_fresh_snapshot_once_after_hash_race_without_mixing_frames(self):
        old = self.snapshot(left=self.image_ref('red'), thermal=self.image_ref('green'))
        fresh = self.snapshot(left=self.image_ref('blue', 987654321), thermal=self.image_ref('blue', 987654321))
        fresh['captured_monotonic_ns'] = 999999999
        snapshots = [old, fresh]
        reads = []

        def snapshot_reader():
            reads.append(len(reads))
            self.assertLessEqual(len(reads), 2)
            return snapshots[len(reads) - 1]

        def image_reader(info, directory):
            if len(reads) == 1 and info['sha256'] == old['image_refs']['thermal']['sha256']:
                raise ValueError('Image buffer rotated after metadata was read')
            return self.reader(info, directory)

        snapshot, images, versions, elapsed = self.read(snapshot_reader, image_reader, self.directory)
        self.assertEqual(len(reads), 2)
        self.assertEqual(snapshot, fresh)
        self.assertEqual(images['left'].pixelColor(3, 2), QColor('blue'))
        self.assertEqual(versions['left'], fresh['image_refs']['left']['sha256'])
        self.assertEqual(snapshot['image_refs']['left']['source_stamp_ns'], 987654321)
        self.assertGreaterEqual(elapsed, 0.)

    def test_corrupt_image_decode_is_retried_and_recovers(self):
        good_ref = self.image_ref()
        corrupt_ref = dict(good_ref, sha256='corrupt-payload')
        self.payloads['corrupt-payload'] = b'not an image'
        snapshots = [self.snapshot(thermal=corrupt_ref), self.snapshot(thermal=good_ref)]
        calls = []

        def snapshot_reader():
            calls.append(True)
            self.assertLessEqual(len(calls), 2)
            return snapshots[len(calls) - 1]

        snapshot, images, versions, _ = self.read(snapshot_reader, self.reader, self.directory)
        self.assertEqual(len(calls), 2)
        self.assertIn('thermal', images)
        self.assertEqual(snapshot, snapshots[1])
        self.assertEqual(versions['thermal'], good_ref['sha256'])

    def test_persistent_thermal_failure_preserves_rgb_and_has_bounded_retry(self):
        snapshot = self.snapshot(left=self.image_ref('blue'), thermal=self.image_ref('red'))
        captures = []

        def snapshot_reader():
            captures.append(True)
            return snapshot

        def image_reader(info, directory):
            if info['sha256'] == snapshot['image_refs']['thermal']['sha256']:
                raise OSError('Synthetic thermal frame unavailable')
            return self.reader(info, directory)

        _, images, versions, _ = self.read(snapshot_reader, image_reader, self.directory)
        self.assertEqual(len(captures), 2)
        self.assertIn('left', images)
        self.assertNotIn('thermal', images)
        self.assertNotIn('thermal', versions)

    def test_depth_pair_is_omitted_if_either_member_is_unavailable(self):
        for unavailable in ('depth', 'depth_left'):
            with self.subTest(unavailable=unavailable):
                snapshot = self.snapshot(left=self.image_ref(), depth=self.image_ref('blue'),
                                         depth_left=self.image_ref('blue'))
                snapshot['image_refs'][unavailable]['valid'] = False
                _, images, versions, _ = self.read(lambda: snapshot, self.reader, self.directory)
                self.assertIn('left', images)
                for key in ('depth', 'depth_left'):
                    self.assertNotIn(key, images)
                    self.assertNotIn(key, versions)

    def test_temperature_rotation_and_cache_reuse_preserve_original_timestamps(self):
        snapshot = self.snapshot(left=self.image_ref('blue'), thermal=self.image_ref('red'))
        before = copy.deepcopy(snapshot)
        result = self.read(lambda: snapshot, self.reader, self.directory)
        returned, images, versions, _ = result
        self.assertEqual(returned, before)
        self.assertEqual(snapshot, before)
        self.assertEqual((images['thermal'].width(), images['thermal'].height()), (3, 4))
        self.assertEqual(images['thermal'].pixelColor(2, 0), QColor('yellow'))
        self.assertEqual((images['left'].width(), images['left'].height()), (4, 3))
        initial_read_count = len(self.image_reads)
        _, cached, cached_versions, _ = self.read(lambda: snapshot, self.reader, self.directory,
                                                  previous_images=images, previous_versions=versions)
        self.assertEqual(len(self.image_reads), initial_read_count)
        self.assertEqual(cached_versions, versions)
        for key in ('left', 'thermal'):
            self.assertEqual(cached[key].cacheKey(), images[key].cacheKey())
        self.assertEqual(returned['image_refs']['thermal']['source_stamp_ns'], 123456789)
        self.assertEqual(returned['captured_monotonic_ns'], 234567890)

    def test_latest_mailbox_drops_intermediate_frames_without_gui_processing(self):
        # Stop the fixture at a known boundary while the consumer is stalled.
        # Background capture must continue independently of latest() or Qt events.
        frame_ref = self.image_ref()
        reached_eight = threading.Event()
        release_source = threading.Event()
        source_lock = threading.Lock()
        source_threads = set()
        captures = [0]

        def snapshot_reader():
            with source_lock:
                captures[0] += 1
                serial = captures[0]
                source_threads.add(threading.get_ident())
            if serial >= 9:
                release_source.wait(2.)
            snapshot = self.snapshot(left=dict(frame_ref, source_stamp_ns=serial))
            snapshot['capture_serial'] = serial
            if serial == 8:
                reached_eight.set()
            return snapshot

        stream = self.latest_class(snapshot_reader, self.reader, self.directory, hz=100)
        self.addCleanup(stream.close)
        self.addCleanup(release_source.set)
        stream.start()
        self.assertTrue(reached_eight.wait(2.), 'Capture should not require a GUI event loop or consumer polling')
        sequence, result = stream.latest()
        self.assertIsNotNone(result)
        # Frame eight may still be decoding; frame seven is already published.
        self.assertGreaterEqual(sequence, 7)
        self.assertGreaterEqual(result[0]['capture_serial'], 7)
        self.assertEqual(result[0]['image_refs']['left']['source_stamp_ns'], result[0]['capture_serial'])
        with source_lock:
            self.assertNotIn(threading.get_ident(), source_threads)
            self.assertEqual(len(source_threads), 1)
        self.assertIsInstance(stream.report(), dict)
        release_source.set()
        stream.close()
        stopped_sequence, stopped_result = stream.latest()
        time.sleep(.04)
        self.assertEqual(stream.latest()[0], stopped_sequence)
        self.assertIs(stream.latest()[1], stopped_result)

    def test_stalled_worker_expires_metadata_and_recovers_without_retimestamping(self):
        frame_ref = self.image_ref(stamp=123456789)
        second_read_entered = threading.Event()
        release_source = threading.Event()
        captures = [0]

        def snapshot_reader():
            captures[0] += 1
            if captures[0] == 2:
                second_read_entered.set()
                release_source.wait(2.)
            snapshot = self.snapshot(left=frame_ref)
            snapshot['capture_serial'] = captures[0]
            return snapshot

        stream = self.latest_class(snapshot_reader, self.reader, self.directory)
        self.addCleanup(stream.close)
        self.addCleanup(release_source.set)
        stream.start()
        self.assertTrue(second_read_entered.wait(2.))
        sequence, original = stream.latest()
        self.assertGreater(sequence, 0)
        self.assertEqual(original[0]['image_refs']['left']['source_stamp_ns'], 123456789)
        completed_at = stream._completed_at
        # The read is blocked; advance only the consumer's clock. The worker
        # must not keep a valid-looking frozen pose/image packet indefinitely.
        with patch('twin_measurement_stream.time.monotonic', return_value=completed_at + .251):
            expired_sequence, expired = stream.latest()
            self.assertNotEqual(expired_sequence, sequence)
            self.assertEqual(expired[0]['error'], 'measurement_worker_stalled')
            self.assertEqual(expired[1:3], ({}, {}))
            self.assertEqual(stream.latest()[0], expired_sequence)
        self.assertEqual(original[0]['image_refs']['left']['source_stamp_ns'], 123456789)
        self.assertEqual(original[0]['captured_monotonic_ns'], 234567890)
        release_source.set()
        deadline = time.monotonic() + 2.
        while stream.latest()[0] == sequence and time.monotonic() < deadline:
            time.sleep(.001)
        recovered_sequence, recovered = stream.latest()
        self.assertGreater(recovered_sequence, sequence)
        self.assertNotIn('error', recovered[0])
        self.assertEqual(recovered[0]['image_refs']['left']['source_stamp_ns'], 123456789)


if __name__ == '__main__':
    unittest.main()
