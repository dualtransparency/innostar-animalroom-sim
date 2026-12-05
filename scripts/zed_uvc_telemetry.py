#!/usr/bin/env python3
"""Acquire unrectified ZED 2i stereo images using UVC; no SDK/depth/robot control."""
import argparse
import fcntl
import hashlib
from pathlib import Path
import signal
import time

from telemetry_common import STATE_DIR, envelope, write_json

DEVICE = '/dev/v4l/by-id/usb-Technologies__Inc._ZED_2i_OV0001-video-index0'
HID_SERIAL = '37220230'


def validate_camera(device=DEVICE):
    path = Path(device).resolve(strict=True)
    if not path.is_char_device():
        raise ValueError('Expected ZED video character device')
    sys_path = (Path('/sys/class/video4linux') / path.name).resolve()
    usb = next((p for p in sys_path.parents if (p / 'idVendor').exists()), None)
    if (usb is None or (usb / 'idVendor').read_text().strip() != '2b03'
            or (usb / 'idProduct').read_text().strip() != 'f880'
            or (Path('/sys/class/video4linux') / path.name / 'index').read_text().strip() != '0'):
        raise ValueError('Unexpected video device; refusing capture')
    # The UVC serial OV0001 is generic. Require this robot's HID serial, and a
    # unique ZED UVC device. Do not accidentally use yesterday's reference serial.
    videos, serials = [], []
    for candidate in Path('/sys/bus/usb/devices').iterdir():
        try:
            if (candidate / 'idVendor').read_text().strip() != '2b03':
                continue
            product = (candidate / 'idProduct').read_text().strip()
            if product == 'f880':
                videos.append(candidate.name)
            elif product == 'f881':
                serials.append((candidate / 'serial').read_text().strip())
        except FileNotFoundError:
            continue
    if len(videos) != 1 or serials != [HID_SERIAL]:
        raise ValueError('Missing/ambiguous ZED identity; expected one ZED 2i with HID ' + HID_SERIAL)
    return {'device': device, 'resolved_device': str(path), 'paired_hid_serial': HID_SERIAL,
            'usb_speed_mbps': int((usb / 'speed').read_text().strip()),
            'usb_path': usb.name}


def split_stereo(frame):
    if frame is None or frame.ndim != 3 or frame.shape != (376, 1344, 3):
        raise ValueError('Unexpected stereo dimensions; refusing to split an unknown format')
    return {'left': frame[:, :672], 'right': frame[:, 672:]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=STATE_DIR / 'zed.json')
    parser.add_argument('--duration', type=float, default=0)
    parser.add_argument('--ros', action='store_true')
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lock = args.output.with_suffix('.lock').open('w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    camera = publisher = None
    sequence = 0
    start = time.monotonic()
    try:
        write_json(args.output, envelope('zed', sequence, online=False))
        import cv2
        cv2.setNumThreads(1)
        identity = validate_camera()
        if args.ros:
            from sensor_ros import SensorPublisher
            publisher = SensorPublisher('zed', camera=True)
        camera = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
        if not camera.isOpened():
            raise OSError('Could not open verified ZED 2i')
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1344)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 376)
        camera.set(cv2.CAP_PROP_FPS, 15)
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        first_frame = None
        print('ZED UVC: 1344x376 stereo / 15 fps requested, host timestamps, no depth', flush=True)
        while running and (not args.duration or time.monotonic() - start < args.duration):
            ok, frame = camera.read()
            record = envelope('zed', sequence)
            if not ok:
                raise OSError('ZED frame acquisition failed')
            views = split_stereo(frame)
            first_frame = record['monotonic_ns'] if first_frame is None else first_frame
            elapsed = (record['monotonic_ns'] - first_frame) / 1e9
            images = {}
            for side, view in views.items():
                encoded, data = cv2.imencode('.jpg', view, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not encoded:
                    raise OSError('JPEG encoding failed')
                images[side] = data.tobytes()
            # Keep only two frame slots in RAM. Hashes let file consumers reject a
            # slot overwritten between reading metadata and reading the JPEG.
            files = {}
            for side, data in images.items():
                path = args.output.with_name(f'zed_{side}_{sequence % 2}.jpg')
                temporary = path.with_suffix('.tmp')
                temporary.write_bytes(data)
                temporary.replace(path)
                files[side] = {'path': str(path), 'sha256': hashlib.sha256(data).hexdigest()}
            record.update({**identity, 'backend': 'UVC/V4L2', 'size_stereo': [1344, 376],
                           'size_each_eye': [672, 376], 'observed_fps': sequence / elapsed if elapsed else 0,
                           'rectified': False, 'depth_available': False, 'imu_acquired': False,
                           'intrinsics_loaded': False, 'extrinsics_verified': False, 'images': files})
            write_json(args.output, record)
            if publisher:
                publisher.publish(record, images)
            sequence += 1
    finally:
        if camera:
            camera.release()
        offline = envelope('zed', sequence, online=False)
        write_json(args.output, offline)
        if publisher:
            publisher.publish(offline)
            publisher.close()
        lock.close()


if __name__ == '__main__':
    main()
