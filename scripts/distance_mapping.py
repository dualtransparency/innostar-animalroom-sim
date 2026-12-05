#!/usr/bin/env python3
"""Load operator-verified direction labels; never access sensors or write registers.

The physical_verified flag is an operator assertion linked to saved evidence,
not a conclusion this loader can infer from a distance reading.
"""
import copy
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAPPING = ROOT/'simulation/config/distance_mapping.json'
LEGACY_ADDRESSES = {'front': 0x51, 'right': 0x52, 'rear': 0x53, 'left': 0x54}
DIRECTIONS = tuple(LEGACY_ADDRESSES)
FIELDS = {'schema_version', 'kind', 'addresses', 'physical_verified', 'source', 'evidence_path'}


def _addresses(value):
    if (not isinstance(value, dict) or set(value) != set(DIRECTIONS)
            or any(type(v) is not int for v in value.values())
            or set(value.values()) != {0x51, 0x52, 0x53, 0x54}):
        raise ValueError('Directions must map one-to-one to integer addresses 0x51..0x54')
    return {name: value[name] for name in DIRECTIONS}


def validate_distance_mapping(document):
    """Pure schema validation; returns a detached copy without proving hardware."""
    if (not isinstance(document, dict) or set(document) != FIELDS
            or type(document['schema_version']) is not int or document['schema_version'] != 1
            or document['kind'] != 'distance_direction_mapping'):
        raise ValueError('Unsupported distance direction mapping schema')
    addresses = _addresses(document['addresses'])
    if document['physical_verified'] is not True:
        raise ValueError('Saved mapping requires physical_verified=true after physical direction checks')
    for field in ('source', 'evidence_path'):
        value = document[field]
        if not isinstance(value, str) or not value.strip() or len(value) > 2048 or '\x00' in value:
            raise ValueError('Mapping requires a nonempty '+field)
    result = copy.deepcopy(document)
    result['addresses'] = addresses
    return result


def load_distance_mapping(path=DEFAULT_MAPPING, *, legacy_addresses=None, evidence_root=ROOT):
    """Load once at collector start; corrupt installed config never falls back."""
    path = Path(path)
    try:
        with path.open('rb') as stream:
            raw = stream.read(16385)
    except FileNotFoundError:
        return dict(addresses=_addresses(LEGACY_ADDRESSES if legacy_addresses is None else legacy_addresses),
                    physical_verified=False, source='legacy_repo', evidence_path=None,
                    config_path=str(path), mapping_sha256=None)
    try:
        if len(raw) > 16384:
            raise ValueError('Mapping configuration exceeds 16 KiB')
        def invalid_constant(value):
            raise ValueError('Nonfinite JSON value in mapping')
        document = validate_distance_mapping(json.loads(raw, parse_constant=invalid_constant))
        evidence = Path(document['evidence_path'])
        if not evidence.is_absolute():
            evidence = Path(evidence_root)/evidence
        evidence = evidence.resolve(strict=True)
        if not evidence.is_file() or evidence.stat().st_size <= 0:
            raise ValueError('Mapping evidence must be an existing nonempty file')
        digest = hashlib.sha256(json.dumps(document, sort_keys=True, separators=(',', ':'),
                                          ensure_ascii=False, allow_nan=False).encode()).hexdigest()
        return dict(addresses=document['addresses'], physical_verified=True, source=document['source'],
                    evidence_path=str(evidence), config_path=str(path.resolve()), mapping_sha256=digest)
    except (OSError, ValueError, TypeError, UnicodeError) as exc:
        raise ValueError('Invalid distance direction mapping '+str(path)+': '+str(exc)) from exc
