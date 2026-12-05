#!/usr/bin/env python3
"""Export a recorded Tiny-1C sequence to images and temperature arrays, offline."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from tiny1c_telemetry import FRAME_BYTES, decode_frame, preview_bgr


def export_sequence(source, destination, stride=1):
    import cv2
    source, destination = Path(source), Path(destination)
    if stride < 1:
        raise ValueError('stride must be positive')
    manifest = json.loads((source / 'manifest.json').read_text())
    if manifest.get('frame_bytes') != FRAME_BYTES:
        raise ValueError('Unknown source frame format')
    size = (source / 'frames.bin').stat().st_size
    if size % FRAME_BYTES or size // FRAME_BYTES != manifest.get('frames'):
        raise ValueError('Source size disagrees with manifest; finish recording first')
    destination.mkdir(parents=True, exist_ok=True)
    if any(destination.iterdir()):
        raise FileExistsError('Export directory must be empty')
    written = 0
    with (source / 'frames.bin').open('rb') as frames, \
            (source / 'timestamps.jsonl').open() as timestamps, \
            (destination / 'index.csv').open('w', newline='') as index:
        writer = csv.writer(index)
        writer.writerow(['frame_index', 'host_timestamp_ns', 'monotonic_ns',
                         'temperature_available', 'min_c', 'max_c', 'center_c',
                         'image', 'temperature_raw', 'temperature_c'])
        for frame_index in range(manifest['frames']):
            raw = frames.read(FRAME_BYTES)
            metadata = json.loads(next(timestamps))
            if metadata['frame_index'] != frame_index or metadata['byte_offset'] != frame_index * FRAME_BYTES:
                raise ValueError('Frame/timestamp ordering mismatch')
            if frame_index % stride:
                continue
            stored = metadata.get('temperature', {})
            image, raw_temperature, temperature_c, stats = decode_frame(
                raw, warmed_up=stored.get('available') is True)
            base = f'{frame_index:08d}'
            image_name, raw_name, temp_name = base + '.png', base + '_raw.npy', base + '_c.npy'
            if not cv2.imwrite(str(destination / image_name), preview_bgr(image, temperature_c, stats)):
                raise OSError('PNG encoding failed')
            np.save(destination / raw_name, raw_temperature, allow_pickle=False)
            if not stats['available']:
                temperature_c[:] = np.nan
            np.save(destination / temp_name, temperature_c, allow_pickle=False)
            writer.writerow([frame_index, metadata['host_timestamp_ns'], metadata['monotonic_ns'],
                             stats['available'], stats['min_c'], stats['max_c'], stats['center_c'],
                             image_name, raw_name, temp_name])
            written += 1
        if next(timestamps, None) is not None:
            raise ValueError('Extra timestamp rows without source frames')
    (destination / 'source.json').write_text(json.dumps({
        'source': str(source.resolve()), 'source_manifest': manifest,
        'exported_frames': written, 'stride': stride,
        'temperature_c': 'float32 degrees Celsius; invalid/warmup frames are NaN',
        'temperature_raw': 'uint16 little-endian Kelvin*64',
        'calibration_verified': False,
    }, ensure_ascii=False, indent=2) + '\n')
    return written


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--stride', type=int, default=1)
    args = parser.parse_args()
    print(f'Exported {export_sequence(args.source, args.destination, args.stride)} frames')


if __name__ == '__main__':
    main()
