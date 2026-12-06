#!/usr/bin/env python3
"""Offline protocol, fallback and bundled-model checks. No camera or robot I/O."""

import base64
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from welfare_mirror_detector import DEFAULT_MODEL, MAX_LINE, MODEL_SHA256, MirrorDetector


def request(gray, mode='warm_region', frame_id=1):
    height, width = gray.shape
    return {'frame_id': frame_id, 'width': width, 'height': height,
            'gray_b64': base64.b64encode(gray.tobytes()).decode('ascii'), 'mode': mode}


class MirrorDetectorTests(unittest.TestCase):
    def setUp(self):
        self.detector = MirrorDetector()

    def assert_boxes(self, response):
        self.assertNotIn('error', response)
        self.assertLessEqual(len(response['detections']), 3)
        for item in response['detections']:
            x, y, width, height = item['bbox']
            self.assertTrue(0 <= x < 1 and 0 <= y < 1)
            self.assertTrue(width > 0 and height > 0)
            self.assertLessEqual(x + width, 1.0000001)
            self.assertLessEqual(y + height, 1.0000001)
            self.assertTrue(0 <= item['score'] <= 1)

    def test_flat_frame_has_no_invented_subject(self):
        response = self.detector.process(request(np.full((256, 192), 128, np.uint8)))
        self.assert_boxes(response)
        self.assertEqual(response['detections'], [])

    def test_warm_blob_coordinates_follow_supplied_portrait_image(self):
        gray = np.full((256, 192), 25, np.uint8)
        gray[64:160, 96:160] = 220
        response = self.detector.process(request(gray, frame_id='source:17:hash'))
        self.assert_boxes(response)
        self.assertEqual(response['frame_id'], 'source:17:hash')
        self.assertEqual(len(response['detections']), 1)
        box = response['detections'][0]['bbox']
        self.assertEqual(response['detections'][0]['label'], 'warm_region')
        self.assertAlmostEqual(box[0], 0.5, delta=0.03)
        self.assertAlmostEqual(box[1], 0.25, delta=0.03)
        self.assertAlmostEqual(box[2], 64 / 192, delta=0.04)
        self.assertAlmostEqual(box[3], 96 / 256, delta=0.04)

    def test_low_contrast_and_near_whole_frame_are_rejected(self):
        gray = np.full((256, 192), 100, np.uint8)
        gray[60:160, 30:90] = 110
        self.assertEqual(self.detector.process(request(gray))['detections'], [])
        gray.fill(220)
        gray[:30, :30] = 10
        self.assertEqual(self.detector.process(request(gray))['detections'], [])

    def test_multiple_regions_are_capped(self):
        gray = np.full((240, 320), 20, np.uint8)
        for x, y in ((20, 20), (150, 20), (20, 140), (150, 140)):
            gray[y:y + 50, x:x + 70] = 230
        response = self.detector.process(request(gray))
        self.assert_boxes(response)
        self.assertEqual(len(response['detections']), 3)

    def test_missing_model_falls_back_without_download(self):
        detector = MirrorDetector('/nonexistent/welfare-mirror-model.onnx')
        gray = np.full((64, 64), 10, np.uint8)
        gray[20:45, 20:45] = 220
        response = detector.process(request(gray, 'human_face'))
        self.assert_boxes(response)
        self.assertEqual(response['detector'], 'warm_region_fallback')
        self.assertIn('model missing', response['message'])
        self.assertTrue(response['detections'])
        self.assertEqual(response['detections'][0]['label'], 'warm_region')

    def test_unexpected_model_is_not_loaded(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'wrong.onnx'
            path.write_bytes(b'not an ONNX model')
            detector = MirrorDetector(path)
            response = detector.process(request(np.zeros((64, 64), np.uint8), 'human_face'))
        self.assert_boxes(response)
        self.assertEqual(response['detector'], 'warm_region_fallback')
        self.assertIsNone(detector.face)

    def test_bundled_model_really_runs_on_target_opencv(self):
        self.assertEqual(hashlib.sha256(DEFAULT_MODEL.read_bytes()).hexdigest(), MODEL_SHA256)
        for shape in ((256, 192), (203, 171), (480, 640)):
            response = self.detector.process(request(np.full(shape, 80, np.uint8), 'human_face'))
            self.assert_boxes(response)
            self.assertIsNotNone(self.detector.face, response['message'])
            self.assertIn('No human-face candidate', response['message'])
            self.assertEqual(response['detections'], [])
        self.assertEqual(self.detector.cv.getNumThreads(), 1)
        self.assertFalse(self.detector.cv.ocl.useOpenCL())

    def test_face_results_clamp_and_filter_in_supplied_coordinates(self):
        class FakeFace:
            def setInputSize(self, size):
                self.size = size

            def detect(self, image):
                # Fake output represents an edge-crossing box, no private faces.
                return 1, np.array([
                    [-10, -10, 50, 50] + [0] * 10 + [0.9],
                    [500, 500, 20, 20] + [0] * 10 + [0.99],
                    [20, 20, 30, 30] + [0] * 10 + [0.2],
                ], dtype=np.float32)
        self.detector._load_modules()
        self.detector.face = FakeFace()
        self.detector.face_attempted = True
        response = self.detector.process(request(np.zeros((256, 192), np.uint8), 'human_face'))
        self.assert_boxes(response)
        self.assertEqual(response['detector'], 'yunet_cpu')
        self.assertEqual(len(response['detections']), 1)
        self.assertEqual(response['detections'][0]['label'], 'face_candidate')
        self.assertAlmostEqual(response['detections'][0]['bbox'][2], 40 / 192)

    def test_invalid_payloads_return_bounded_errors_without_initializing_cv(self):
        valid = request(np.zeros((8, 8), np.uint8))
        invalid = [[], None, {}, {**valid, 'width': True}, {**valid, 'height': -1},
                   {**valid, 'width': 641}, {**valid, 'width': 640, 'height': 640},
                   {**valid, 'mode': 'monkey'}, {**valid, 'gray_b64': 'A' * 88},
                   {**valid, 'gray_b64': '!' * 88}, {**valid, 'frame_id': 'a' * 129},
                   {**valid, 'frame_id': 2 ** 70}]
        for payload in invalid:
            with self.subTest(payload=type(payload).__name__):
                response = self.detector.process(payload)
                self.assertEqual(response['error'], 'invalid_request')
                self.assertEqual(response['detections'], [])
                self.assertLess(len(json.dumps(response)), 600)
        self.assertIsNone(self.detector.cv)

    def test_stream_recovers_after_malformed_and_oversized_lines(self):
        good = json.dumps(request(np.zeros((64, 64), np.uint8), frame_id=7)).encode()
        payload = b'{bad}\n' + b'x' * (MAX_LINE + 10) + b'\n' + good + b'\n'
        script = Path(__file__).with_name('welfare_mirror_detector.py')
        process = subprocess.run([sys.executable, str(script)], input=payload,
                                 capture_output=True, timeout=20, check=True)
        responses = [json.loads(line) for line in process.stdout.splitlines()]
        self.assertEqual(len(responses), 3)
        self.assertEqual(responses[0]['error'], 'invalid_request')
        self.assertIn('byte limit', responses[1]['message'])
        self.assertEqual(responses[2]['frame_id'], 7)
        self.assert_boxes(responses[2])
        self.assertEqual(process.stderr, b'')


if __name__ == '__main__':
    unittest.main(verbosity=2)
