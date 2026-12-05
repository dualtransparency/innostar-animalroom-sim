#!/usr/bin/env python3
"""Tiny-1C image + temperature capture; never opens robot CAN/serial devices.

The isolated SDK helper supplies 256x384 YUYV-sized frames. The upper half is
the processed image; the lower half is little-endian uint16 Kelvin * 64.
See external/tiny1c_research/sdk_temperature.cpp, temp_value_converter().
No emissivity/distance correction or physical temperature calibration is implied.
"""
import argparse
import fcntl
import hashlib
import io
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import struct
import subprocess
import sys
import time

import numpy as np

from telemetry_common import STATE_DIR, envelope, write_json

WIDTH, HEIGHT = 256, 192
FRAME_BYTES = WIDTH * HEIGHT * 4
FRAME_HEADER = struct.Struct('<8sIIQQQ')
FRAME_MAGIC = b'T1CFRM01'
WORKSPACE = Path(__file__).resolve().parents[1]
METHOD = 'device_kelvin_x64: uint16_le / 64 - 273.15'


def default_helper(workspace=WORKSPACE):
    installed = Path(workspace) / 'install/svtrobo_swerve/lib/svtrobo_swerve/tiny1c_capture'
    return installed if installed.is_file() else Path(workspace) / 'build/tiny1c_capture'


def capture_lock_path(canonical=Path('/run/svtrobo-telemetry')):
    # The boot service and an interactive terminal may have different XDG paths.
    # Prefer the same canonical directory as the C helper's independent SDK lock.
    # Separate file names let this wrapper spawn its helper without self-deadlock.
    runtime = (Path(canonical) if Path(canonical).is_dir()
               else Path(os.environ.get('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}')))
    return runtime / 'svtrobo-tiny1c-capture.lock'


def validate_camera(usb_root=Path('/sys/bus/usb/devices')):
    """Match the actual USB camera, not unstable /dev/video numbering."""
    matches = []
    for candidate in Path(usb_root).iterdir():
        try:
            if ((candidate / 'idVendor').read_text().strip().lower(),
                    (candidate / 'idProduct').read_text().strip().lower()) != ('0bda', '5840'):
                continue
            matches.append({'usb_path': candidate.name, 'vid': '0bda', 'pid': '5840',
                            'serial': (candidate / 'serial').read_text().strip()
                            if (candidate / 'serial').exists() else None,
                            'usb_speed_mbps': float((candidate / 'speed').read_text().strip())})
        except (FileNotFoundError, NotADirectoryError):
            continue
    if len(matches) != 1:
        raise RuntimeError(f'Expected exactly one Tiny-1C USB 0bda:5840; found {len(matches)}')
    return matches[0]


def unavailable_temperature(reason):
    return {'available': False, 'min_c': None, 'max_c': None, 'center_c': None,
            'unit': 'degC', 'method': METHOD, 'calibration_verified': False,
            'reason': reason}


def decode_frame(raw, warmed_up=True):
    """Preserve raw values; reject startup/sentinel/implausible temperature planes."""
    if len(raw) != FRAME_BYTES:
        raise ValueError(f'Expected {FRAME_BYTES} bytes, got {len(raw)}')
    image_yuyv = np.frombuffer(raw, np.uint8, count=WIDTH * HEIGHT * 2).reshape(HEIGHT, WIDTH, 2)
    raw_temp = np.frombuffer(raw, dtype='<u2', offset=WIDTH * HEIGHT * 2).reshape(HEIGHT, WIDTH)
    temp_c = raw_temp.astype(np.float32) / 64.0 - 273.15
    # Observed on this camera during startup: the ENTIRE dual-plane frame is
    # repeating 00 80. The lower half is then 0x8000, not a measured 238.85 C.
    # Match both planes exactly so an ordinary uniform temperature scene stays
    # valid, including a genuinely uniform 0x8000 temperature plane.
    startup_blank = (bool(np.all(image_yuyv[:, :, 0] == 0))
                     and bool(np.all(image_yuyv[:, :, 1] == 128))
                     and bool(np.all(raw_temp == 0x8000)))
    # This is a broad corruption/startup check, not a claim about calibrated
    # operating range. Individual invalid pixels remain NaN in derived output.
    valid = ((raw_temp != 0) & (raw_temp != 65535)
             & (temp_c >= -60.0) & (temp_c <= 650.0))
    if startup_blank:
        valid[:] = False
    count = int(np.count_nonzero(valid))
    temp_c[~valid] = np.nan
    if startup_blank:
        stats = unavailable_temperature('startup_blank_frame')
    elif not warmed_up:
        stats = unavailable_temperature('startup_warmup')
    elif count < math.ceil(raw_temp.size * .99):
        stats = unavailable_temperature('invalid_or_unrecognized_temperature_plane')
    else:
        center = float(temp_c[HEIGHT // 2, WIDTH // 2])
        stats = {'available': True, 'min_c': float(np.nanmin(temp_c)),
                 'max_c': float(np.nanmax(temp_c)),
                 'center_c': center if math.isfinite(center) else None,
                 'unit': 'degC', 'method': METHOD, 'calibration_verified': False,
                 'reason': 'device_conversion_not_field_calibrated'}
    stats['invalid_pixels'] = raw_temp.size - count
    return image_yuyv, raw_temp, temp_c, stats


def preview_bgr(image_yuyv, temp_c, stats):
    """Pseudocolor temperatures when available; otherwise show image luminance."""
    import cv2
    if stats['available']:
        scale = max(stats['max_c'] - stats['min_c'], .01)
        normalized = np.nan_to_num((temp_c - stats['min_c']) / scale, nan=0.0)
        gray = np.clip(normalized * 255, 0, 255).astype(np.uint8)
    else:
        gray = image_yuyv[:, :, 0].copy()
    return cv2.applyColorMap(gray, cv2.COLORMAP_INFERNO)


def atomic_bytes(path, payload):
    path = Path(path)
    temporary = path.with_name(path.name + f'.{os.getpid()}.tmp')
    temporary.write_bytes(payload)
    temporary.replace(path)
    return {'path': str(path), 'sha256': hashlib.sha256(payload).hexdigest()}


def write_frame_files(output, sequence, bgr, raw_temp):
    import cv2
    ok, encoded = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise OSError('Thermal JPEG encoding failed')
    slot = sequence % 2
    image = atomic_bytes(output.with_name(f'thermal_{slot}.jpg'), encoded.tobytes())
    array = io.BytesIO()
    np.save(array, raw_temp, allow_pickle=False)
    matrix = atomic_bytes(output.with_name(f'thermal_temperature_{slot}.npy'), array.getvalue())
    matrix.update(dtype='<u2', shape=[HEIGHT, WIDTH], unit='kelvin_x64', method=METHOD)
    return image, matrix


class RawFrameReader:
    """Bounded raw/replay or timestamped SDK reads, including fragmented pipes."""
    def __init__(self, stream, framed=False):
        self.stream = stream
        self.framed = framed
        self.source_metadata = None
        self.last_source_sequence = None
        self.last_monotonic_ns = None
        self.source_frames_dropped = 0

    def read_frame(self, timeout_s, running=lambda: True, deadline=None):
        self.source_metadata = None
        expires = time.monotonic() + timeout_s
        if deadline is not None:
            expires = min(expires, deadline)
        metadata = None
        if self.framed:
            header = self._read_exact(FRAME_HEADER.size, expires, running, deadline)
            if header is None:
                return None
            magic, size, flags, source_sequence, monotonic_ns, wall_ns = FRAME_HEADER.unpack(header)
            if magic != FRAME_MAGIC or size != FRAME_BYTES or flags != 0:
                raise ValueError('Invalid Tiny-1C frame header magic/size/flags')
            if source_sequence == 0 or (self.last_source_sequence is not None
                                       and source_sequence <= self.last_source_sequence):
                raise ValueError('Tiny-1C source sequence is zero, repeated or out of order')
            if (monotonic_ns == 0 or wall_ns == 0 or monotonic_ns > time.monotonic_ns()
                    or wall_ns > time.time_ns()):
                raise ValueError('Tiny-1C callback timestamp is zero or in the future')
            if self.last_monotonic_ns is not None and monotonic_ns <= self.last_monotonic_ns:
                raise ValueError('Tiny-1C callback monotonic timestamp is out of order')
            gap = source_sequence - (self.last_source_sequence or 0) - 1
            metadata = {'source_sequence': source_sequence, 'source_gap': gap,
                        'source_frames_dropped': self.source_frames_dropped + gap,
                        'monotonic_ns': monotonic_ns, 'host_timestamp_ns': wall_ns}
        raw = self._read_exact(FRAME_BYTES, expires, running, deadline, allow_eof=not self.framed)
        if raw is not None and metadata is not None:
            self.source_metadata = metadata
            self.last_source_sequence = metadata['source_sequence']
            self.last_monotonic_ns = metadata['monotonic_ns']
            self.source_frames_dropped = metadata['source_frames_dropped']
        return raw

    def _read_exact(self, count, expires, running, deadline, allow_eof=True):
        remaining = count
        chunks = []
        while remaining:
            if not running() or (deadline is not None and time.monotonic() >= deadline):
                return None
            wait = expires - time.monotonic()
            if wait <= 0:
                raise TimeoutError('Tiny-1C frame timeout; no complete frame received')
            ready, _, _ = select.select([self.stream], [], [], min(wait, .2))
            if not ready:
                continue
            chunk = os.read(self.stream.fileno(), remaining)
            if not chunk:
                if remaining == count and allow_eof:
                    return None
                raise OSError(f'Truncated Tiny-1C frame part ({count - remaining}/{count} bytes)')
            chunks.append(chunk)
            remaining -= len(chunk)
        return b''.join(chunks)


def frame_envelope(sequence, source_metadata=None, live=True):
    record = envelope('thermal', sequence, online=live)
    if source_metadata is not None:
        record['host_receive_ns'] = record['host_timestamp_ns']
        record['host_receive_monotonic_ns'] = record['monotonic_ns']
        record.update(source_metadata)
        record['timestamp_source'] = 'host_sdk_callback'
        record['frame_age_s'] = (record['host_receive_monotonic_ns'] - record['monotonic_ns']) / 1e9
    # Retain the callback's original time, including when a pipe is delayed.
    # telemetry_common.fresh() will reject stale data instead of reviving it.
    return record


class SequenceRecorder:
    """Lossless source frames plus timestamps; bounded storage, no video codecs."""
    def __init__(self, directory, max_bytes, timestamp_source='host_sdk_callback'):
        self.directory = Path(directory).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        if any(self.directory.iterdir()):
            raise FileExistsError('Recording directory must be empty to preserve previous recordings')
        self.max_bytes = max_bytes
        self.frames = 0
        self.active = True
        self.reason = 'recording'
        self.sample_saved = False
        self.raw = (self.directory / 'frames.bin').open('xb')
        self.timestamps = (self.directory / 'timestamps.jsonl').open('x')
        self.manifest = {'schema_version': 1, 'camera': 'Tiny-1C',
                         'format': '256x384: upper YUYV image, lower uint16_le Kelvin*64',
                         'frame_bytes': FRAME_BYTES, 'size_image': [WIDTH, HEIGHT],
                         'temperature_method': METHOD, 'calibration_verified': False,
                         'timestamp_source': timestamp_source, 'created_ns': time.time_ns(),
                         'frames': 0, 'complete': False}
        write_json(self.directory / 'manifest.json', self.manifest)

    def append(self, raw, metadata, bgr, raw_temp):
        if not self.active:
            return
        if (self.frames + 1) * FRAME_BYTES > self.max_bytes:
            self.close('recording_size_limit')
            return
        if self.frames % 25 == 0 and shutil.disk_usage(self.directory).free < 128 * 1024**2:
            self.close('low_disk_space')
            return
        offset = self.frames * FRAME_BYTES
        self.raw.write(raw)
        self.timestamps.write(json.dumps({
            'frame_index': self.frames, 'byte_offset': offset,
            'host_timestamp_ns': metadata['host_timestamp_ns'],
            'monotonic_ns': metadata['monotonic_ns'], 'sequence': metadata['sequence'],
            'timestamp_source': metadata.get('timestamp_source', 'host_receive'),
            'host_receive_ns': metadata.get('host_receive_ns'),
            'host_receive_monotonic_ns': metadata.get('host_receive_monotonic_ns'),
            'source_sequence': metadata.get('source_sequence'),
            'source_gap': metadata.get('source_gap'),
            'source_frames_dropped': metadata.get('source_frames_dropped'),
            'temperature': metadata['temperature'],
        }, allow_nan=False) + '\n')
        self.frames += 1
        if self.frames % 25 == 0:
            self.raw.flush()
            self.timestamps.flush()
        if not self.sample_saved and metadata['temperature']['available']:
            import cv2
            if not cv2.imwrite(str(self.directory / 'first_valid_thermal.png'), bgr):
                raise OSError('Could not save recording preview')
            np.save(self.directory / 'first_valid_temperature_raw.npy', raw_temp, allow_pickle=False)
            self.sample_saved = True

    def state(self):
        return {'active': self.active, 'path': str(self.directory),
                'frames': self.frames, 'reason': self.reason}

    def close(self, reason='finished', complete=True):
        if self.active:
            self.raw.close()
            self.timestamps.close()
            self.active = False
            self.reason = reason
            self.manifest.update(frames=self.frames, complete=complete,
                                 ended_ns=time.time_ns(), stop_reason=reason)
            write_json(self.directory / 'manifest.json', self.manifest)


def stop_helper(process):
    if process is None:
        return
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)
    if process.stdout:
        process.stdout.close()


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, default=STATE_DIR / 'thermal.json')
    p.add_argument('--duration', type=float, default=0, help='Capture seconds; 0 runs until stopped')
    p.add_argument('--sdk-helper', type=Path, default=default_helper())
    p.add_argument('--start-preview', action='store_true', help='Ask SDK helper to start camera-side preview')
    p.add_argument('--input-raw', type=Path, help='Offline replay of frames.bin; never opens a USB device')
    p.add_argument('--warmup-seconds', type=float, default=9)
    p.add_argument('--frame-timeout', type=float, default=20,
                   help='Complete-frame timeout; exceeds the SDK helper 15 s startup timeout')
    p.add_argument('--publish-hz', type=float, default=10)
    p.add_argument('--record-dir', type=Path)
    p.add_argument('--record-max-mib', type=float, default=512)
    return p


def main(argv=None):
    argparser = parser()
    args = argparser.parse_args(argv)
    for name in ('duration', 'warmup_seconds', 'frame_timeout', 'publish_hz', 'record_max_mib'):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0:
            argparser.error(f'--{name.replace("_", "-")} must be finite and nonnegative')
    if not 0 < args.publish_hz <= 25 or not args.frame_timeout or not args.record_max_mib:
        argparser.error('publish-hz must be in (0,25]; timeouts and recording limits must be positive')
    args.output = args.output.resolve()
    if args.input_raw and args.output.is_relative_to(STATE_DIR.resolve()):
        argparser.error('Offline replay requires --output outside the live telemetry directory')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lock_path = (args.output.with_suffix('.lock') if args.input_raw
                 else capture_lock_path())
    lock = lock_path.open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    running = True
    previous_signals = {}

    def stop(*_):
        nonlocal running
        running = False

    for sig in (signal.SIGINT, signal.SIGTERM):
        previous_signals[sig] = signal.signal(sig, stop)
    sequence = 0
    process = source = recorder = None
    error = None
    identity = {}
    start = time.monotonic()
    deadline = start + args.duration if args.duration else None
    first_frame_ns = None
    next_publish = 0.0
    last_recording = {'active': False, 'path': None, 'frames': 0}
    backend = 'offline_raw_replay' if args.input_raw else 'Tiny-1C Linux SDK / libusb'
    try:
        write_json(args.output, {**envelope('thermal', sequence, online=False),
                                'backend': backend, 'temperature': unavailable_temperature('starting'),
                                'recording': last_recording})
        import cv2
        cv2.setNumThreads(1)
        if args.input_raw:
            source = args.input_raw.open('rb', buffering=0)
            identity = {'source_file': str(args.input_raw.resolve())}
        else:
            identity = validate_camera()
            helper = args.sdk_helper.resolve(strict=True)
            if not helper.is_file() or not os.access(helper, os.X_OK):
                raise OSError(f'Build the Tiny-1C SDK capture helper first: {helper}')
            command = [str(helper), '--duration', '0', '--framed']
            if args.start_preview:
                command.append('--start-preview')
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=None, bufsize=0)
            source = process.stdout
        if args.record_dir:
            recorder = SequenceRecorder(args.record_dir, int(args.record_max_mib * 1024**2),
                                        'host_receive' if args.input_raw else 'host_sdk_callback')
        reader = RawFrameReader(source, framed=not bool(args.input_raw))
        print(f'Tiny-1C: {backend}; 256x192 image + temperature; host timestamps', file=sys.stderr, flush=True)
        while running and (deadline is None or time.monotonic() < deadline):
            raw = reader.read_frame(args.frame_timeout, lambda: running, deadline)
            if raw is None:
                if process and running and (deadline is None or time.monotonic() < deadline):
                    # EOF can precede waitpid becoming observable by a few ms.
                    try:
                        status = process.wait(timeout=.5)
                    except subprocess.TimeoutExpired:
                        raise OSError('Tiny-1C helper closed its frame stream before exiting')
                    raise OSError(f'Tiny-1C helper exited (status {status}); see capture log')
                break
            record = frame_envelope(sequence, reader.source_metadata, live=not bool(args.input_raw))
            first_frame_ns = record['monotonic_ns'] if first_frame_ns is None else first_frame_ns
            elapsed = (record['monotonic_ns'] - first_frame_ns) / 1e9
            image_yuyv, raw_temp, temp_c, stats = decode_frame(raw, elapsed >= args.warmup_seconds)
            bgr = preview_bgr(image_yuyv, temp_c, stats)
            record.update(identity=identity, backend=backend, size=[WIDTH, HEIGHT],
                          source_mode='replay' if args.input_raw else 'live',
                          observed_fps=sequence / elapsed if elapsed else 0.0,
                          temperature=stats, image_palette='inferno',
                          image_source='temperature' if stats['available'] else 'image_luminance')
            if recorder:
                recorder.append(raw, record, bgr, raw_temp)
                last_recording = recorder.state()
            record['recording'] = last_recording
            now = time.monotonic()
            if now >= next_publish or args.input_raw:
                record['image'], record['temperature_frame'] = write_frame_files(args.output, sequence, bgr, raw_temp)
                write_json(args.output, record)
                next_publish = now + 1.0 / args.publish_hz
            sequence += 1
    except Exception as exc:
        error = f'{type(exc).__name__}: {exc}'
        print(f'Tiny-1C: {error}', file=sys.stderr, flush=True)
    finally:
        stop_helper(process)
        if source and process is None:
            source.close()
        if recorder:
            recorder.close('capture_error' if error else 'finished', complete=error is None)
            last_recording = recorder.state()
        offline = {**envelope('thermal', sequence, online=False), 'backend': backend,
                   'identity': identity, 'size': [WIDTH, HEIGHT],
                   'temperature': unavailable_temperature('capture_error' if error else 'stopped'),
                   'recording': last_recording}
        if error:
            offline['error'] = error
        write_json(args.output, offline)
        for sig, previous in previous_signals.items():
            signal.signal(sig, previous)
        lock.close()
    return 1 if error else 0


if __name__ == '__main__':
    raise SystemExit(main())
