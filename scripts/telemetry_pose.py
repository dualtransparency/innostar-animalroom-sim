#!/usr/bin/env python3
"""Select fresh measured poses for a viewer, never produce motor commands."""
import math
import time
from telemetry_common import fresh


def feedback_pose(snapshot, names, now_ns=None):
    now_ns = time.monotonic_ns() if now_ns is None else now_ns
    if not fresh(snapshot, now_ns) or snapshot.get('kind') != 'upper_body':
        return {}, list(names)
    positions, missing = {}, []
    for name in names:
        item = snapshot.get('joints', {}).get(name, {})
        value = item.get('position_rad')
        age = now_ns - item.get('monotonic_ns', 0)
        if (item.get('valid') is True and isinstance(value, (int, float))
                and math.isfinite(value) and 0 <= age <= 500_000_000):
            positions[name] = value
        else:
            missing.append(name)
    return positions, missing
