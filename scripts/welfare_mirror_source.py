#!/usr/bin/env python3
"""Read-only, bounded thermal frames for the Welfare mirror.

Consumes the existing Tiny-1C collector's atomic JSON and temperature NPY files.
No camera, ROS, CAN, service, subprocess, or recording is opened by this module.
Grayscale is derived directly from the radiometric plane, never a pseudocolor
JPEG. The returned array has the existing 90-degree clockwise presentation
rotation and optional horizontal mirror already applied.
"""
import argparse
import hashlib
import io
import json
import math
import os
from pathlib import Path
import stat
import time

import numpy as np

from telemetry_common import BOOT_ID, STATE_DIR


SENSOR_SHAPE = (192, 256)
MAX_JSON_BYTES = 32 * 1024
MAX_MATRIX_BYTES = 128 * 1024


def _read_bounded(path, directory, maximum):
    """Read only a regular file inside the telemetry directory, with a cap."""
    path = Path(path)
    if not path.is_absolute():
        path = directory / path
    if path.resolve().parent != directory:
        raise ValueError('文件路径不属于遥测目录')
    descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(descriptor, 'rb') as stream:
        info = os.fstat(stream.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_size > maximum:
            raise ValueError('遥测文件类型或大小无效')
        payload = stream.read(maximum + 1)
    if len(payload) > maximum:
        raise ValueError('遥测文件超出大小限制')
    return payload


def _decode_temperature(payload):
    """Validate the NPY header before interpreting its bounded pixel payload."""
    stream = io.BytesIO(payload)
    version = np.lib.format.read_magic(stream)
    length_bytes = 2 if version == (1, 0) else 4
    header_length = int.from_bytes(stream.read(length_bytes), 'little')
    if not 0 < header_length <= 8192:
        raise ValueError('温度矩阵头部长度无效')
    stream.seek(8)
    # Ubuntu 22.04's NumPy lacks the newer max_header_size keyword. Bound the
    # header explicitly above, then use the compatible public parser.
    if version == (1, 0):
        shape, fortran, dtype = np.lib.format.read_array_header_1_0(stream)
    elif version == (2, 0):
        shape, fortran, dtype = np.lib.format.read_array_header_2_0(stream)
    else:
        raise ValueError('不支持的温度矩阵文件格式')
    if shape != SENSOR_SHAPE or fortran or dtype.str != '<u2':
        raise ValueError('温度矩阵必须为 192×256 的小端 uint16')
    expected = SENSOR_SHAPE[0] * SENSOR_SHAPE[1] * 2
    if len(payload) - stream.tell() != expected:
        raise ValueError('温度矩阵长度无效')
    return np.frombuffer(payload, dtype='<u2', offset=stream.tell()).reshape(SENSOR_SHAPE)


def temperature_grayscale(raw, mirror=True):
    """Linear white-hot contrast from Kelvin×64 pixels; no calibrated claim."""
    if raw.shape != SENSOR_SHAPE or raw.dtype.str != '<u2':
        raise ValueError('温度矩阵类型或尺寸无效')
    temperature = raw.astype(np.float32) / 64.0 - 273.15
    valid = ((raw != 0) & (raw != 65535)
             & (temperature >= -60.0) & (temperature <= 650.0))
    if np.count_nonzero(valid) < math.ceil(raw.size * .99):
        raise ValueError('温度矩阵有效像素不足')
    lo, hi = int(raw[valid].min()), int(raw[valid].max())
    if hi == lo:
        gray = np.full(SENSOR_SHAPE, 127, dtype=np.uint8)
    else:
        gray = np.clip((raw.astype(np.float32) - lo) * (255.0 / (hi - lo)),
                       0, 255).astype(np.uint8)
    gray[~valid] = 0
    gray = np.rot90(gray, -1)
    if mirror:
        gray = np.fliplr(gray)
    gray = np.ascontiguousarray(gray)
    gray.setflags(write=False)
    return gray


class ThermalMirrorSource:
    """One-frame cache; call from a single worker, and share immutable outputs.

    Metadata is read only when its stat signature changes. Each new frame
    version reads and hashes at most one bounded NPY; repeated calls reuse the
    same array while checking its original monotonic timestamp every time.
    Invalid/offline/stale records always return ``gray8=None`` and ``live=False``.
    ``stamp_ns`` is the collector's original monotonic capture timestamp.
    """
    def __init__(self, telemetry_dir=STATE_DIR, *, max_age_s=.6, mirror=True,
                 now_ns=time.monotonic_ns, boot_id=BOOT_ID):
        if not math.isfinite(max_age_s) or not 0 < max_age_s <= 5:
            raise ValueError('max_age_s must be in (0, 5]')
        self.telemetry_dir = Path(telemetry_dir).resolve()
        self.max_age_s = float(max_age_s)
        self.mirror = bool(mirror)
        self._now_ns = now_ns
        self._boot_id = boot_id
        self._metadata_signature = None
        self._record = None
        self._metadata_error = None
        self._frame_version = None
        self._gray8 = None
        self._matrix_error = None
        self._last_returned_id = None
        self.metadata_reads = 0
        self.matrix_reads = 0

    def _metadata(self):
        path = self.telemetry_dir / 'thermal.json'
        info = path.stat()
        signature = (info.st_dev, info.st_ino, info.st_mtime_ns, info.st_size)
        if signature != self._metadata_signature:
            self._metadata_signature = signature
            self._record = None
            self._metadata_error = None
            try:
                self.metadata_reads += 1
                record = json.loads(_read_bounded(path, self.telemetry_dir, MAX_JSON_BYTES))
                if not isinstance(record, dict):
                    raise ValueError('热成像遥测格式无效')
                self._record = record
            except (OSError, ValueError, UnicodeError) as error:
                self._metadata_error = str(error)
        if self._metadata_error:
            raise ValueError(self._metadata_error)
        return self._record

    def _unavailable(self, result, reason, message, detail=''):
        # Deliberately do not expose last-good pixels during unavailable states.
        result.update(live=False, gray8=None, new_frame=False, reason=reason,
                      message=message, detail=str(detail)[:500])
        self._last_returned_id = None
        return result

    def read_frame(self):
        result = {'gray8': None, 'frame_id': None, 'stamp_ns': None, 'age_s': None,
                  'live': False, 'new_frame': False, 'reason': 'waiting',
                  'message': '等待热成像', 'detail': '', 'width': 192, 'height': 256,
                  'mirrored': self.mirror, 'rotation_clockwise': 90,
                  'gray_source': 'temperature_matrix', 'read_only': True}
        try:
            record = self._metadata()
        except FileNotFoundError:
            return self._unavailable(result, 'metadata_missing', '等待热成像采集数据')
        except (OSError, ValueError, UnicodeError) as error:
            return self._unavailable(result, 'metadata_invalid', '热成像数据暂不可用', error)
        if (record.get('schema_version') != 1 or record.get('kind') != 'thermal'
                or record.get('read_only') is not True):
            return self._unavailable(result, 'metadata_invalid', '热成像遥测格式无效')
        if record.get('boot_id') != self._boot_id:
            return self._unavailable(result, 'wrong_boot', '等待本次开机的热成像数据')
        if record.get('online') is not True:
            return self._unavailable(result, 'collector_offline', '热成像未连接',
                                     record.get('error', '采集器尚未提供实时画面'))
        if record.get('source_mode', 'live') != 'live':
            return self._unavailable(result, 'not_live', '等待实时热成像')
        stamp = record.get('monotonic_ns')
        sequence = record.get('sequence')
        if (type(stamp) is not int or stamp <= 0 or type(sequence) is not int
                or sequence < 0):
            return self._unavailable(result, 'timestamp_invalid', '热成像时间戳无效')
        result['stamp_ns'] = stamp
        result['age_s'] = (self._now_ns() - stamp) / 1e9
        if result['age_s'] < 0:
            return self._unavailable(result, 'future_stamp', '热成像时间戳异常')
        if result['age_s'] > self.max_age_s:
            return self._unavailable(result, 'stale', '热成像画面已过期，等待新画面')
        temperature = record.get('temperature')
        if not isinstance(temperature, dict) or temperature.get('available') is not True:
            return self._unavailable(result, 'temperature_unavailable', '等待有效热成像温度帧')
        matrix = record.get('temperature_frame')
        if (not isinstance(matrix, dict) or matrix.get('shape') != list(SENSOR_SHAPE)
                or matrix.get('dtype') != '<u2' or matrix.get('unit') != 'kelvin_x64'):
            return self._unavailable(result, 'matrix_invalid', '缺少有效的热成像温度矩阵')
        path, digest = matrix.get('path'), matrix.get('sha256')
        if (not isinstance(path, str) or Path(path).suffix.lower() != '.npy'
                or not isinstance(digest, str) or len(digest) != 64
                or any(character not in '0123456789abcdef' for character in digest)):
            return self._unavailable(result, 'matrix_invalid', '热成像矩阵文件信息无效')
        version = (record['boot_id'], sequence, stamp, path, digest, self.mirror)
        frame_id = f'{record["boot_id"]}:{sequence}:{stamp}:{digest[:12]}:{int(self.mirror)}'
        result['frame_id'] = frame_id
        if version != self._frame_version:
            self._frame_version = version
            self._gray8 = None
            self._matrix_error = None
            try:
                self.matrix_reads += 1
                payload = _read_bounded(path, self.telemetry_dir, MAX_MATRIX_BYTES)
                if hashlib.sha256(payload).hexdigest() != digest:
                    raise ValueError('矩阵已换帧，等待下一帧')
                self._gray8 = temperature_grayscale(_decode_temperature(payload), self.mirror)
            except (OSError, ValueError, EOFError) as error:
                self._matrix_error = str(error)
        if self._matrix_error:
            return self._unavailable(result, 'matrix_invalid', '热成像帧暂不可用', self._matrix_error)
        # Reading/hash/contrast work must not revive a frame that expired meanwhile.
        result['age_s'] = (self._now_ns() - stamp) / 1e9
        if not 0 <= result['age_s'] <= self.max_age_s:
            return self._unavailable(result, 'stale', '热成像画面已过期，等待新画面')
        result.update(gray8=self._gray8, live=True, reason='live', message='实时热成像灰度镜像',
                      new_frame=frame_id != self._last_returned_id)
        self._last_returned_id = frame_id
        return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--telemetry-dir', type=Path, default=STATE_DIR)
    parser.add_argument('--no-mirror', action='store_true')
    parser.add_argument('--max-age', type=float, default=.6)
    args = parser.parse_args(argv)
    source = ThermalMirrorSource(args.telemetry_dir, max_age_s=args.max_age,
                                 mirror=not args.no_mirror)
    frame = source.read_frame()
    frame['gray8'] = ({'shape': list(frame['gray8'].shape), 'dtype': 'uint8'}
                      if frame['gray8'] is not None else None)
    print(json.dumps(frame, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
