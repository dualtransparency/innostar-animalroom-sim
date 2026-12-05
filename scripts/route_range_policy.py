#!/usr/bin/env python3
"""Local route sensing policy. Reading configuration never operates a device."""
import json
from pathlib import Path


DEFAULT_PATH = Path(__file__).resolve().parents[1]/'simulation/config/route_range_policy.json'
POLICIES = ('required', 'skip_invalid')


def validate_policy(value):
    if not isinstance(value, str) or value not in POLICIES:
        raise ValueError('Unknown route missing-range policy')
    return value


def load_route_range_policy(path=DEFAULT_PATH):
    path = Path(path)
    try:
        with path.open('rb') as stream:
            raw = stream.read(4097)
    except FileNotFoundError:
        return 'required'
    if len(raw) > 4096:
        raise ValueError('Route range policy file exceeds 4096 bytes')
    data = json.loads(raw)
    if (not isinstance(data, dict) or type(data.get('schema_version')) is not int
            or data['schema_version'] != 1 or data.get('kind') != 'route_range_policy'):
        raise ValueError('Invalid route range policy document')
    return validate_policy(data.get('missing_range_policy'))
