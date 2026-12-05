#!/usr/bin/env python3
"""CPU stereo depth from the existing ZED JPEG telemetry; no device/control I/O.

Factory calibration: https://calib.stereolabs.com/?SN=37220230
Pose convention follows stereolabs/zed-opencv-native: Rodrigues(RX,CV,RZ),
T=(-Baseline,TY,TZ), all translation fields in millimetres. SDK depth is not
used; resulting metric depth remains unverified against a physical reference.
"""
import argparse
import configparser
from dataclasses import dataclass
import fcntl
import hashlib
import io
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import cv2
import numpy as np

from telemetry_common import BOOT_ID, STATE_DIR, envelope, fresh, write_json

WIDTH, HEIGHT = 672, 376
SERIAL = '37220230'
MIN_DEPTH, MAX_DEPTH = .3, 8.0
WORKSPACE = Path(__file__).resolve().parents[1]
DEFAULT_CALIBRATION = WORKSPACE / 'external/zed_depth_research/SN37220230.conf'


class InputUnavailable(ValueError):
    pass


class NoNewFrame(InputUnavailable):
    pass


@dataclass
class StereoPair:
    source: dict
    left: np.ndarray
    right: np.ndarray


def read_hashed_jpeg(reference, allowed_root):
    """Only accept bounded JPEGs named by one metadata snapshot and its hashes."""
    if not isinstance(reference, dict):
        raise InputUnavailable('Missing image reference')
    path_text, digest = reference.get('path'), reference.get('sha256')
    if (not isinstance(path_text, str) or not isinstance(digest, str)
            or len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest)):
        raise InputUnavailable('Malformed image reference/hash')
    path = Path(path_text).resolve(strict=True)
    if not path.is_relative_to(Path(allowed_root).resolve()) or path.suffix.lower() != '.jpg':
        raise InputUnavailable('Image path outside telemetry directory or not JPEG')
    with path.open('rb') as stream:
        data = stream.read(2 * 1024**2 + 1)
    if not data or len(data) > 2 * 1024**2:
        raise InputUnavailable('JPEG is empty or too large')
    if hashlib.sha256(data).hexdigest() != digest:
        raise InputUnavailable('JPEG slot changed; waiting for a matching stereo pair')
    decoded = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if decoded is None or decoded.shape != (HEIGHT, WIDTH, 3):
        raise InputUnavailable('Expected decoded stereo eye shape 376x672x3')
    return decoded


def read_stereo_pair(path=STATE_DIR / 'zed.json', last_monotonic_ns=None, now_ns=None):
    path = Path(path)
    with path.open('rb') as stream:
        raw = stream.read(128 * 1024 + 1)
    if len(raw) > 128 * 1024:
        raise InputUnavailable('ZED metadata too large')
    source = json.loads(raw)
    if not isinstance(source, dict) or source.get('kind') != 'zed':
        raise InputUnavailable('Expected ZED telemetry metadata')
    if source.get('paired_hid_serial') != SERIAL:
        raise InputUnavailable('ZED serial does not match SN37220230 calibration')
    if (source.get('size_each_eye') != [WIDTH, HEIGHT]
            or source.get('size_stereo') != [WIDTH * 2, HEIGHT]
            or source.get('rectified') is not False):
        raise InputUnavailable('Expected raw unrectified 672x376 stereo eyes')
    sequence, stamp = source.get('sequence'), source.get('monotonic_ns')
    if type(sequence) is not int or sequence < 0 or type(stamp) is not int or stamp <= 0:
        raise InputUnavailable('Invalid ZED sequence/timestamp')
    if not fresh(source, now_ns=now_ns, max_age_s=.5):
        raise InputUnavailable('ZED source is offline, stale, future-dated or from another boot')
    # The producer's sequence restarts at zero after its process restarts within
    # the same boot. Source monotonic time identifies new frames across that
    # restart without accepting a repeated/older pair.
    if last_monotonic_ns is not None and stamp <= last_monotonic_ns:
        raise NoNewFrame('No new ZED source frame')
    references = source.get('images')
    if not isinstance(references, dict):
        raise InputUnavailable('No stereo image references')
    left = read_hashed_jpeg(references.get('left'), path.parent)
    right = read_hashed_jpeg(references.get('right'), path.parent)
    # A pair is coherent because both digests belong to this SAME JSON record.
    # A concurrent producer rotating slots only causes a retry, never mixing.
    if not fresh(source, now_ns=now_ns, max_age_s=.5):
        raise InputUnavailable('ZED pair became stale while reading JPEGs')
    return StereoPair(source, left, right)


def load_calibration(path=DEFAULT_CALIBRATION):
    path = Path(path).resolve(strict=True)
    if path.name != f'SN{SERIAL}.conf':
        raise ValueError('Calibration filename must identify SN37220230')
    raw = path.read_bytes()
    parser = configparser.ConfigParser()
    parser.read_string(raw.decode('utf-8-sig'))

    def number(section, name):
        value = parser.getfloat(section, name)
        if not math.isfinite(value):
            raise ValueError(f'Nonfinite calibration field {section}/{name}')
        return value

    cameras = []
    for eye in ('LEFT', 'RIGHT'):
        section = f'{eye}_CAM_VGA'
        fx, fy, cx, cy = [number(section, key) for key in ('fx', 'fy', 'cx', 'cy')]
        if not (fx > 0 and fy > 0 and 0 < cx < WIDTH and 0 < cy < HEIGHT):
            raise ValueError('Invalid factory intrinsic calibration')
        matrix = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64)
        distortion = np.array([number(section, key) for key in ('k1', 'k2', 'p1', 'p2', 'k3')])
        cameras.append((matrix, distortion))
    rotation_vector = np.array([number('STEREO', key) for key in ('RX_VGA', 'CV_VGA', 'RZ_VGA')])
    baseline_mm = number('STEREO', 'Baseline')
    if not .05 < baseline_mm / 1000 < .5:
        raise ValueError('Unexpected ZED baseline')
    translation = np.array([-baseline_mm, number('STEREO', 'TY'), number('STEREO', 'TZ')]) / 1000
    return {'path': str(path), 'sha256': hashlib.sha256(raw).hexdigest(), 'serial': SERIAL,
            'cameras': cameras, 'rotation_vector_rad': rotation_vector,
            'rotation': cv2.Rodrigues(rotation_vector)[0], 'translation_m': translation,
            'raw_baseline_m': baseline_mm / 1000}


def rectangle_mask(shape, roi):
    height, width = shape
    x, y, w, h = [int(v) for v in roi]
    mask = np.zeros(shape, bool)
    if w > 0 and h > 0:
        mask[max(y, 0):min(y + h, height), max(x, 0):min(x + w, width)] = True
    return mask


def depth_from_disparities(left, right, focal_baseline_m_px, left_roi, right_roi,
                           num_disparities=128, consistency_px=1.0):
    """Metric Z with explicit left-right reprojection check; invalid stays NaN."""
    if left.shape != right.shape or left.ndim != 2:
        raise ValueError('Disparity shapes do not match')
    if not math.isfinite(focal_baseline_m_px) or focal_baseline_m_px <= 0:
        raise ValueError('Invalid focal length times baseline')
    height, width = left.shape
    yy, xx = np.indices(left.shape)
    finite = np.isfinite(left)
    projected = np.rint(xx - np.where(finite, left, 0)).astype(np.int32)
    in_right = (projected >= 0) & (projected < width)
    sampled_x = np.clip(projected, 0, width - 1)
    sampled_right = right[yy, sampled_x]
    right_mask = rectangle_mask(right.shape, right_roi)[yy, sampled_x]
    valid = (finite & (left > 0) & (left < num_disparities)
             & rectangle_mask(left.shape, left_roi) & in_right & right_mask
             & np.isfinite(sampled_right) & (sampled_right > -num_disparities)
             & (sampled_right < 0) & (np.abs(left + sampled_right) <= consistency_px))
    depth = np.full(left.shape, np.nan, np.float32)
    np.divide(focal_baseline_m_px, left, out=depth, where=valid)
    depth[(depth < MIN_DEPTH) | (depth > MAX_DEPTH)] = np.nan
    return depth


def colorize_depth(depth):
    valid = np.isfinite(depth) & (depth >= MIN_DEPTH) & (depth <= MAX_DEPTH)
    normalized = np.zeros(depth.shape, np.uint8)
    normalized[valid] = np.clip((depth[valid] - MIN_DEPTH) / (MAX_DEPTH - MIN_DEPTH) * 255, 0, 255).astype(np.uint8)
    colored = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
    colored[~valid] = 0
    return colored


class CpuStereoDepth:
    def __init__(self, calibration, num_disparities=None, scale=1.0):
        if scale not in (.5, 1.0):
            raise ValueError('Processing scale must be 0.5 or 1.0')
        self.scale = scale
        self.size = (round(WIDTH * scale), round(HEIGHT * scale))
        if num_disparities is None:
            num_disparities = 64 if scale == .5 else 128
        if type(num_disparities) is not int or num_disparities <= 0 or num_disparities % 16:
            raise ValueError('num_disparities must be a positive multiple of 16')
        self.calibration = calibration
        self.num_disparities = num_disparities
        (left_k, left_d), (right_k, right_d) = calibration['cameras']
        r1, r2, p1, p2, self.q, roi1, roi2 = cv2.stereoRectify(
            left_k, left_d, right_k, right_d, (WIDTH, HEIGHT),
            calibration['rotation'], calibration['translation_m'],
            flags=cv2.CALIB_ZERO_DISPARITY, alpha=0, newImageSize=self.size)
        self.focal_px = float(p1[0, 0])
        self.baseline_m = float(-p2[0, 3] / p2[0, 0])
        self.focal_baseline_m_px = self.focal_px * self.baseline_m
        if self.baseline_m <= 0 or abs(p1[0, 2] - p2[0, 2]) > 1e-6:
            raise ValueError('Rectification must produce positive baseline and equal principal points')
        # Rectify directly from factory-resolution input into the target grid.
        # P1/P2 carry its focal length; never resize a depth visualization and
        # mistake that for a lower-resolution metric depth computation.
        self.left_maps = cv2.initUndistortRectifyMap(left_k, left_d, r1, p1, self.size, cv2.CV_32FC1)
        self.right_maps = cv2.initUndistortRectifyMap(right_k, right_d, r2, p2, self.size, cv2.CV_32FC1)
        block = 5
        self.left_roi = cv2.getValidDisparityROI(roi1, roi2, 0, num_disparities, block)
        self.right_roi = cv2.getValidDisparityROI(roi2, roi1, -num_disparities + 1, num_disparities, block)
        options = dict(numDisparities=num_disparities, blockSize=block,
                       P1=8 * block**2, P2=32 * block**2, disp12MaxDiff=1,
                       preFilterCap=31, uniquenessRatio=10, speckleWindowSize=100,
                       speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        self.left_matcher = cv2.StereoSGBM_create(minDisparity=0, **options)
        self.right_matcher = cv2.StereoSGBM_create(minDisparity=-num_disparities + 1, **options)

    def estimate_rectified(self, left, right):
        if left.shape != (self.size[1], self.size[0], 3) or right.shape != left.shape:
            raise ValueError('Rectified stereo dimensions do not match processing scale')
        left_gray = cv2.cvtColor(left, cv2.COLOR_BGR2GRAY)
        right_gray = cv2.cvtColor(right, cv2.COLOR_BGR2GRAY)
        left_disparity = self.left_matcher.compute(left_gray, right_gray).astype(np.float32) / 16
        right_disparity = self.right_matcher.compute(right_gray, left_gray).astype(np.float32) / 16
        return depth_from_disparities(left_disparity, right_disparity, self.focal_baseline_m_px,
                                      self.left_roi, self.right_roi, self.num_disparities)

    def compute(self, pair):
        if pair.left.shape != (HEIGHT, WIDTH, 3) or pair.right.shape != pair.left.shape:
            raise ValueError('Source stereo dimensions do not match factory VGA calibration')
        left = cv2.remap(pair.left, *self.left_maps, cv2.INTER_LINEAR)
        right = cv2.remap(pair.right, *self.right_maps, cv2.INTER_LINEAR)
        return self.estimate_rectified(left, right), left

    def provenance(self):
        calibration = self.calibration
        return {'serial': SERIAL, 'path': calibration['path'], 'sha256': calibration['sha256'],
                'factory_source': f'https://calib.stereolabs.com/?SN={SERIAL}',
                'rotation_vector_rad': calibration['rotation_vector_rad'].tolist(),
                'translation_m': calibration['translation_m'].tolist(),
                'raw_baseline_m': calibration['raw_baseline_m'],
                'rectified_focal_px': self.focal_px, 'rectified_baseline_m': self.baseline_m,
                'rectified_size': list(self.size), 'processing_scale': self.scale,
                'rectification': 'opencv_stereoRectify_CALIB_ZERO_DISPARITY_alpha0',
                'left_valid_disparity_roi': list(self.left_roi),
                'right_valid_disparity_roi': list(self.right_roi)}


def atomic_payload(path, payload):
    temporary = path.with_name(path.name + f'.{os.getpid()}.tmp')
    temporary.write_bytes(payload)
    temporary.replace(path)
    return {'path': str(path), 'sha256': hashlib.sha256(payload).hexdigest()}


def write_result(output, sequence, pair, engine, depth, rectified_left, processing_start_ns,
                 observed_fps=0):
    """Keep source time: processing an old JPEG must not revive its freshness."""
    output = Path(output)
    if depth.shape != (engine.size[1], engine.size[0]) or rectified_left.shape != (*depth.shape, 3):
        raise ValueError('Depth/left output dimensions do not match rectified calibration')
    output.parent.mkdir(parents=True, exist_ok=True)
    finish_ns = time.monotonic_ns()
    if not fresh(pair.source, now_ns=finish_ns, max_age_s=.5):
        raise InputUnavailable('ZED source frame became stale during depth processing')
    slot = sequence % 2
    refs = []
    for stem, image in (('zed_depth', colorize_depth(depth)), ('zed_depth_left', rectified_left)):
        ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise OSError('Depth JPEG encoding failed')
        refs.append(atomic_payload(output.with_name(f'{stem}_{slot}.jpg'), encoded.tobytes()))
    matrix = io.BytesIO()
    np.save(matrix, depth.astype('<f4', copy=False), allow_pickle=False)
    depth_ref = atomic_payload(output.with_name(f'zed_depth_{slot}.npy'), matrix.getvalue())
    depth_ref.update(dtype='<f4', shape=list(depth.shape), unit='m')
    valid_fraction = float(np.count_nonzero(np.isfinite(depth))) / depth.size
    record = envelope('zed_depth', sequence)
    # Metadata at publication still describes the original left/right image.
    record.update(monotonic_ns=pair.source['monotonic_ns'],
                  host_timestamp_ns=pair.source.get('host_timestamp_ns'),
                  timestamp_source='zed_source_' + str(pair.source.get('timestamp_source', 'host_receive')),
                  source_sequence=pair.source['sequence'], observed_fps=observed_fps,
                  method='opencv_sgbm_cpu', unit='m', available=valid_fraction > 0,
                  reason='ok' if valid_fraction > 0 else 'no_consistent_stereo_matches',
                  visualization_range_m=[MIN_DEPTH, MAX_DEPTH], valid_fraction=valid_fraction,
                  depth_accuracy_verified=False, image_palette='turbo',
                  color_direction='near_blue_far_red', invalid_color='black', size=list(engine.size),
                  source_size=[WIDTH, HEIGHT], processing_scale=engine.scale,
                  image=refs[0], left_image=refs[1], depth_frame=depth_ref,
                  baseline_m=engine.baseline_m, calibration_sha256=engine.calibration['sha256'],
                  calibration=engine.provenance(), source_images=pair.source['images'],
                  source_compression='JPEG', num_disparities=engine.num_disparities,
                  left_right_max_difference_px=1.0,
                  processing_started_monotonic_ns=processing_start_ns,
                  processing_completed_monotonic_ns=finish_ns,
                  processing_ms=(finish_ns - processing_start_ns) / 1e6,
                  source_age_at_start_s=(processing_start_ns - pair.source['monotonic_ns']) / 1e9,
                  source_age_at_publish_s=(time.monotonic_ns() - pair.source['monotonic_ns']) / 1e9)
    if not fresh(record, max_age_s=.5):
        raise InputUnavailable('Depth result expired before publication')
    write_json(output, record)
    return record


def offline_record(sequence, reason):
    return {**envelope('zed_depth', sequence, online=False), 'available': False,
            'reason': reason, 'method': 'opencv_sgbm_cpu', 'unit': 'm',
            'visualization_range_m': [MIN_DEPTH, MAX_DEPTH], 'image_palette': 'turbo',
            'valid_fraction': 0, 'depth_accuracy_verified': False}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=STATE_DIR / 'zed.json')
    parser.add_argument('--output', type=Path, default=STATE_DIR / 'zed_depth.json')
    parser.add_argument('--calibration', type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument('--duration', type=float, default=0)
    parser.add_argument('--hz', type=float, default=5)
    parser.add_argument('--scale', type=float, choices=(.5, 1.0), default=.5,
                        help='Rectified processing scale; 0.5 gives 336x188 with 64 disparities')
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration < 0 or not math.isfinite(args.hz) or not 0 < args.hz <= 10:
        parser.error('duration must be finite/nonnegative and hz must be in (0,10]')
    args.output = args.output.resolve()
    if args.output == args.source.resolve():
        parser.error('Output must not overwrite the ZED source metadata')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lock = args.output.with_suffix('.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    cv2.setNumThreads(1)
    running = True
    previous = {}

    def stop(*_):
        nonlocal running
        running = False

    for sig in (signal.SIGINT, signal.SIGTERM):
        previous[sig] = signal.signal(sig, stop)
    started = time.monotonic()
    sequence = 0
    last_source = None
    engine = None
    first_finished = None
    last_reason = None
    last_offline = last_log = 0.0
    try:
        write_json(args.output, offline_record(sequence, 'starting'))
        while running and (not args.duration or time.monotonic() - started < args.duration):
            iteration = time.monotonic()
            try:
                if engine is None:
                    engine = CpuStereoDepth(load_calibration(args.calibration), scale=args.scale)
                pair = read_stereo_pair(args.source, last_source)
                last_source = pair.source['monotonic_ns']
                processing_start_ns = time.monotonic_ns()
                depth, left = engine.compute(pair)
                now = time.monotonic()
                fps = sequence / (now - first_finished) if first_finished is not None and now > first_finished else 0.0
                write_result(args.output, sequence, pair, engine, depth, left, processing_start_ns, fps)
                first_finished = now if first_finished is None else first_finished
                sequence += 1
                last_reason = None
            except NoNewFrame:
                pass
            except (OSError, ValueError, KeyError, TypeError, configparser.Error, cv2.error) as exc:
                now = time.monotonic()
                reason = f'{type(exc).__name__}: {exc}'
                if reason != last_reason or now - last_offline >= 1:
                    write_json(args.output, offline_record(sequence, reason))
                    last_offline = now
                if reason != last_reason or now - last_log >= 10:
                    print('ZED CPU depth: ' + reason, file=sys.stderr, flush=True)
                    last_log = now
                last_reason = reason
            # Slower processors naturally reduce output rate instead of queuing
            # old inputs; every iteration reads the newest hashed stereo pair.
            remaining = max(.01, 1 / args.hz - (time.monotonic() - iteration))
            until = time.monotonic() + remaining
            while running and time.monotonic() < until:
                time.sleep(min(.1, max(0, until - time.monotonic())))
    finally:
        write_json(args.output, offline_record(sequence, 'stopped'))
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        lock.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
