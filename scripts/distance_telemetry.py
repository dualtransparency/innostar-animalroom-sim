#!/usr/bin/env python3
"""Continuous SEN0492 reads. Does not write sensor registers or control motion."""
import argparse
import fcntl
from pathlib import Path
import signal
import time

from read_distance_sensors import ADDRESSES, DEFAULT_PORT, DistanceBus
from telemetry_common import STATE_DIR, envelope, write_json
from distance_mapping import DEFAULT_MAPPING, load_distance_mapping


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=STATE_DIR / 'distance.json')
    parser.add_argument('--duration', type=float, default=0)
    parser.add_argument('--ros', action='store_true')
    parser.add_argument('--mapping', type=Path, default=DEFAULT_MAPPING)
    args = parser.parse_args(argv)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lock = args.output.with_suffix('.lock').open('w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    publisher = bus = None
    mapping = None
    failure_reason = None
    sequence = failures = 0
    start = time.monotonic()
    try:
        write_json(args.output, envelope('distance', sequence, online=False))
        # Only direction labels change: addresses on the devices are never written.
        mapping = load_distance_mapping(args.mapping, legacy_addresses=ADDRESSES)
        if args.ros:
            from sensor_ros import SensorPublisher
            publisher = SensorPublisher('distance')
        bus = DistanceBus()
        print('SEN0492: read-only, 115200 8N1, addresses 0x51..0x54; direction mapping '+
              ('physically verified' if mapping['physical_verified'] else 'legacy / unverified'), flush=True)
        while running and (not args.duration or time.monotonic() - start < args.duration):
            cycle = time.monotonic()
            readings = {name: bus.sample(address) for name, address in mapping['addresses'].items()}
            record = envelope('distance', sequence)
            record.update({'port': DEFAULT_PORT, 'resolved_port': bus.port, 'baudrate': 115200,
                           'direction_mapping_verified': mapping['physical_verified'],
                           'direction_mapping_source': mapping['source'],
                           'direction_mapping_config': mapping['config_path'],
                           'direction_mapping_evidence': mapping['evidence_path'],
                           'direction_mapping_sha256': mapping['mapping_sha256'], 'sensors': readings})
            write_json(args.output, record)
            if publisher:
                publisher.publish(record)
            # A disconnected/re-enumerated adapter needs to be reopened by the service.
            failures = failures + 1 if all(r['status'] == 'read_error' for r in readings.values()) else 0
            if failures >= 3:
                raise OSError('All sensors failed three cycles; reopen verified adapter')
            sequence += 1
            time.sleep(max(0, 0.2 - (time.monotonic() - cycle)))
    except Exception as exc:
        failure_reason = str(exc)
        raise
    finally:
        if bus:
            bus.close()
        offline = envelope('distance', sequence, online=False)
        offline.update(reason=failure_reason or 'distance_reader_stopped',
                       direction_mapping_verified=False,
                       direction_mapping_source=mapping['source'] if mapping else 'configuration_invalid',
                       direction_mapping_config=str(args.mapping))
        write_json(args.output, offline)
        if publisher:
            publisher.publish(offline)
            publisher.close()
        lock.close()


if __name__ == '__main__':
    main()
