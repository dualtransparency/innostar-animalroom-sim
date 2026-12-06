#!/usr/bin/env python3
"""Small, offline JSON-lines detector for the welfare mirror.

Receives grayscale bytes; never opens cameras, CAN, serial, or network devices.
YuNet detects human-face candidates only. Its performance on thermal images is
unvalidated. The fallback reports a bright region, never an animal or identity.
Run with the isolated interpreter installed by setup_welfare_mirror.sh.
"""

import argparse
import base64
import binascii
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time


MAX_PIXELS = 640 * 480
MAX_LINE = 4 * ((MAX_PIXELS + 2) // 3) + 4096
MAX_BOXES = 3
MODEL_SHA256 = '8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4'
DEFAULT_MODEL = (Path(__file__).resolve().parents[1] / 'external' /
                 'welfare_mirror' / 'face_detection_yunet_2023mar.onnx')


def frame_token(request):
    """Return a bounded correlation token even for malformed requests."""
    value = request.get('frame_id') if isinstance(request, dict) else None
    if type(value) is int and -(2 ** 63) <= value < 2 ** 63:
        return value
    if isinstance(value, str) and len(value) <= 128:
        return value
    return None


def validate_request(request):
    if not isinstance(request, dict):
        raise ValueError('request must be an object')
    if frame_token(request) is None:
        raise ValueError('frame_id must be a bounded integer or string')
    width, height = request.get('width'), request.get('height')
    if type(width) is not int or type(height) is not int:
        raise ValueError('width and height must be integers')
    if not (1 <= width <= 640 and 1 <= height <= 640 and width * height <= MAX_PIXELS):
        raise ValueError('frame dimensions exceed 640x480 pixels')
    mode = request.get('mode')
    if mode not in ('human_face', 'warm_region'):
        raise ValueError('mode must be human_face or warm_region')
    payload = request.get('gray_b64')
    if not isinstance(payload, str) or len(payload) != 4 * ((width * height + 2) // 3):
        raise ValueError('gray_b64 length does not match frame dimensions')
    try:
        pixels = base64.b64decode(payload, validate=True)
    except (ValueError, binascii.Error) as exc:
        raise ValueError('gray_b64 is not valid base64') from exc
    if len(pixels) != width * height:
        raise ValueError('decoded pixel count does not match frame dimensions')
    return width, height, mode, pixels


def normalized_box(x, y, width, height, image_width, image_height):
    values = (x, y, width, height, image_width, image_height)
    if not all(math.isfinite(float(v)) for v in values) or width <= 0 or height <= 0:
        return None
    left = max(0.0, min(1.0, x / image_width))
    top = max(0.0, min(1.0, y / image_height))
    right = max(0.0, min(1.0, (x + width) / image_width))
    bottom = max(0.0, min(1.0, (y + height) / image_height))
    if right <= left or bottom <= top:
        return None
    return [left, top, right - left, bottom - top]


class MirrorDetector:
    def __init__(self, model_path=DEFAULT_MODEL):
        # Set before importing NumPy/OpenCV; isolated worker process only.
        for variable in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
            os.environ[variable] = '1'
        self.cv = self.np = self.face = None
        self.model_path = Path(model_path)
        self.face_attempted = False
        self.face_message = ''

    def _load_modules(self):
        if self.cv is not None:
            return
        import cv2
        import numpy
        cv2.setNumThreads(1)
        cv2.ocl.setUseOpenCL(False)
        self.cv, self.np = cv2, numpy

    def _load_face(self):
        if self.face_attempted:
            return
        self.face_attempted = True
        if not self.model_path.is_file():
            self.face_message = 'YuNet model missing; using bright-region fallback.'
            return
        try:
            if self.model_path.stat().st_size > 2_000_000:
                raise ValueError('unexpected model size')
            if hashlib.sha256(self.model_path.read_bytes()).hexdigest() != MODEL_SHA256:
                raise ValueError('model checksum mismatch')
            self.face = self.cv.FaceDetectorYN.create(
                str(self.model_path), '', (320, 320), 0.7, 0.3, 100,
                self.cv.dnn.DNN_BACKEND_OPENCV, self.cv.dnn.DNN_TARGET_CPU)
        except Exception as exc:
            self.face_message = 'YuNet unavailable; using bright-region fallback.'
            diagnostic('YuNet initialization: ' + type(exc).__name__)

    def _faces(self, gray):
        cv, np = self.cv, self.np
        original_height, original_width = gray.shape
        scale = min(1.0, 320.0 / max(original_width, original_height))
        width = max(1, round(original_width * scale))
        height = max(1, round(original_height * scale))
        small = cv.resize(gray, (width, height), interpolation=cv.INTER_AREA)
        # OpenCV 4.x YuNet permits image-dependent dimensions; pad to strides.
        padded_width = ((width + 31) // 32) * 32
        padded_height = ((height + 31) // 32) * 32
        padded = cv.copyMakeBorder(small, 0, padded_height - height, 0,
                                  padded_width - width, cv.BORDER_CONSTANT, value=0)
        bgr = cv.cvtColor(padded, cv.COLOR_GRAY2BGR)
        self.face.setInputSize((padded_width, padded_height))
        _, faces = self.face.detect(bgr)
        detections = []
        if faces is not None:
            for row in sorted(faces, key=lambda item: float(item[-1]), reverse=True):
                score = float(row[-1])
                if not math.isfinite(score) or score < 0.7:
                    continue
                box = normalized_box(*map(float, row[:4]), width, height)
                if box is not None:
                    detections.append({'bbox': box, 'label': 'face_candidate',
                                       'score': min(1.0, score)})
                if len(detections) >= MAX_BOXES:
                    break
        return detections

    def _warm_regions(self, gray):
        cv, np = self.cv, self.np
        height, width = gray.shape
        scale = min(1.0, 160.0 / max(width, height))
        small = cv.resize(gray, (max(1, round(width * scale)),
                                 max(1, round(height * scale))), interpolation=cv.INTER_AREA)
        if min(small.shape) < 5:
            return []
        blurred = cv.GaussianBlur(small, (5, 5), 0)
        low, mid, high = np.percentile(blurred, (10, 80, 99))
        contrast = float(high - low)
        if contrast < 18.0:
            return []
        threshold = max(float(mid), float(low) + contrast * 0.55)
        mask = (blurred > threshold).astype(np.uint8)
        mask = cv.morphologyEx(mask, cv.MORPH_OPEN, np.ones((3, 3), np.uint8))
        count, labels, stats, _ = cv.connectedComponentsWithStats(mask, connectivity=8)
        image_height, image_width = small.shape
        total = image_width * image_height
        candidates = []
        for index in range(1, count):
            x, y, box_width, box_height, area = map(int, stats[index])
            fraction = area / total
            if not (0.006 <= fraction <= 0.60):
                continue
            if box_width * box_height / total > 0.85 or area / (box_width * box_height) < 0.20:
                continue
            box = normalized_box(x, y, box_width, box_height, image_width, image_height)
            if box is not None:
                # A display salience score, not probability of a person/animal.
                score = min(0.95, 0.5 + 0.4 * contrast / 255.0)
                candidates.append((area, {'bbox': box, 'label': 'warm_region', 'score': score}))
        candidates.sort(key=lambda item: item[0], reverse=True)
        return [detection for _, detection in candidates[:MAX_BOXES]]

    def process(self, request):
        started = time.perf_counter()
        response = {'frame_id': frame_token(request), 'detections': [],
                    'detector': 'none', 'inference_ms': 0.0, 'message': ''}
        try:
            width, height, mode, pixels = validate_request(request)
            self._load_modules()
            gray = self.np.frombuffer(pixels, dtype=self.np.uint8).reshape(height, width)
            if mode == 'human_face':
                self._load_face()
                if self.face is not None:
                    try:
                        response['detections'] = self._faces(gray)
                    except Exception as exc:
                        diagnostic('YuNet inference: ' + type(exc).__name__)
                        self.face = None
                        self.face_message = 'YuNet failed; using bright-region fallback.'
                if response['detections']:
                    response['detector'] = 'yunet_cpu'
                    response['message'] = 'Human-face candidates only; thermal accuracy unvalidated.'
                else:
                    response['detections'] = self._warm_regions(gray)
                    response['detector'] = 'warm_region_fallback'
                    response['message'] = (self.face_message or
                                           'No human-face candidate; using bright-region fallback.')
                    response['message'] += ' Region is not identity or animal recognition.'
            else:
                response['detections'] = self._warm_regions(gray)
                response['detector'] = 'warm_region'
                response['message'] = 'Bright regions only; not identity or animal recognition.'
        except (ValueError, TypeError, ImportError) as exc:
            response['error'] = ('dependencies_missing' if isinstance(exc, ImportError)
                                 else 'invalid_request')
            response['message'] = str(exc)[:180]
        except Exception as exc:
            response['error'] = 'detector_failed'
            response['message'] = 'Detector could not process this frame.'
            diagnostic('Mirror detection: ' + type(exc).__name__)
        response['inference_ms'] = round((time.perf_counter() - started) * 1000.0, 3)
        return response


_diagnostics_written = 0


def diagnostic(message):
    global _diagnostics_written
    if _diagnostics_written < 10:
        print(message[:200], file=sys.stderr, flush=True)
        _diagnostics_written += 1


def emit(response):
    print(json.dumps(response, ensure_ascii=True, allow_nan=False, separators=(',', ':')), flush=True)


def protocol_error(message):
    return {'frame_id': None, 'detections': [], 'detector': 'none',
            'inference_ms': 0.0, 'message': message, 'error': 'invalid_request'}


def run_stream(detector, stream):
    while True:
        line = stream.readline(MAX_LINE + 1)
        if not line:
            return
        if len(line) > MAX_LINE:
            while line and not line.endswith(b'\n'):
                line = stream.readline(MAX_LINE + 1)
            emit(protocol_error('request line exceeds byte limit'))
            continue
        try:
            request = json.loads(line)
        except (ValueError, UnicodeDecodeError, RecursionError):
            emit(protocol_error('invalid JSON request'))
            continue
        emit(detector.process(request))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=DEFAULT_MODEL)
    args = parser.parse_args()
    try:
        run_stream(MirrorDetector(args.model), sys.stdin.buffer)
    except (BrokenPipeError, KeyboardInterrupt):
        return


if __name__ == '__main__':
    main()
