"""Read-only installation settings pinned into each reviewed route program."""
import json
from pathlib import Path

PATH = Path(__file__).resolve().parents[1]/'simulation/config/local_recovery.json'


def load_settings():
    if not PATH.exists():
        return dict(enabled=False, footprint_m=None, use_codex=False)
    value = json.loads(PATH.read_text())
    if (not isinstance(value, dict) or set(value) != {'enabled', 'footprint_m', 'use_codex'}
            or type(value['enabled']) is not bool or type(value['use_codex']) is not bool):
        raise ValueError('Invalid local recovery settings')
    size = value['footprint_m']
    if size is not None and (not isinstance(size, list) or len(size) != 2
            or not all(type(x) in (int, float) and .3 <= x <= 1.5 for x in size)):
        raise ValueError('Measured footprint must be [length_m, width_m]')
    return value


def authorize_reference(reference, source):
    settings = load_settings()
    if (settings['enabled'] and settings['footprint_m'] is not None
            and isinstance(source, dict) and source.get('type') in ('route', 'waypoints')):
        from route_local_recovery import POLICY
        reference['local_recovery_policy'] = dict(POLICY)
        reference['local_recovery_footprint_m'] = list(settings['footprint_m'])
    return reference
