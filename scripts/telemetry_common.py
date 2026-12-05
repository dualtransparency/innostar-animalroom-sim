#!/usr/bin/env python3
"""Local telemetry files use host receive times and explicit freshness."""
import json
import os
from pathlib import Path
import time

STATE_DIR = Path(os.environ.get('SVT_TELEMETRY_DIR', '/run/svtrobo-telemetry'))
BOOT_ID = Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def envelope(kind, sequence, online=True):
    return {'schema_version': 1, 'kind': kind, 'read_only': True, 'online': online,
            'boot_id': BOOT_ID, 'sequence': sequence, 'host_timestamp_ns': time.time_ns(),
            'monotonic_ns': time.monotonic_ns(), 'timestamp_source': 'host_receive'}


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + f'.{os.getpid()}.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n')
    temporary.replace(path)


def fresh(record, now_ns=None, max_age_s=0.5):
    if not record or record.get('boot_id') != BOOT_ID or not record.get('online'):
        return False
    now_ns = time.monotonic_ns() if now_ns is None else now_ns
    return 0 <= now_ns - record.get('monotonic_ns', 0) <= max_age_s * 1e9
