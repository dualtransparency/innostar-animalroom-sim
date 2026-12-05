#!/usr/bin/env python3
"""Two-point lift geometry and soft limits only; no actuator/device interface.

One observed low point can be remembered, but cannot establish metres/turn or
authorize motion. Calibration is boot-bound until encoder restart semantics
are independently established. Saving or converting a target never executes it.
"""
import copy
import json
import math
from pathlib import Path

FIELDS = {'schema_version', 'kind', 'calibration_id', 'encoder_reference',
          'travel_limit_m', 'soft_margin_m', 'physical_verified', 'points'}


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _text(value):
    return isinstance(value, str) and bool(value.strip()) and len(value) <= 2048 and '\x00' not in value


def validate_lift_calibration(document):
    """Validate complete or explicitly incomplete calibration without IO."""
    if (not isinstance(document, dict) or set(document) != FIELDS
            or type(document['schema_version']) is not int or document['schema_version'] != 1
            or document['kind'] != 'lift_height_calibration' or not _text(document['calibration_id'])
            or type(document['physical_verified']) is not bool):
        raise ValueError('Invalid lift calibration schema')
    encoder = document['encoder_reference']
    if (not isinstance(encoder, dict) or set(encoder) != {'mode', 'boot_id'}
            or encoder['mode'] != 'boot_bound' or not _text(encoder['boot_id'])):
        raise ValueError('Lift calibration requires an explicitly boot-bound encoder reference')
    travel, margin = document['travel_limit_m'], document['soft_margin_m']
    if not _finite(travel) or not 0 < travel <= 1.5 or not _finite(margin) or not 0 < margin < travel/2:
        raise ValueError('Invalid measured travel or soft-limit margin')
    points = document['points']
    if not isinstance(points, list) or not 1 <= len(points) <= 2:
        raise ValueError('Lift calibration needs one or two measured points')
    for point in points:
        if (not isinstance(point, dict) or set(point) != {'motor_turns','height_m','source','evidence_path'}
                or not _finite(point['motor_turns']) or abs(point['motor_turns']) > 1e9
                or not _finite(point['height_m']) or not 0 <= point['height_m'] <= travel
                or not _text(point['source']) or not _text(point['evidence_path'])):
            raise ValueError('Each lift point requires finite measurements and evidence description')
    if points[0]['height_m'] != 0.:
        raise ValueError('First lift point must be the measured physical lower reference at 0 m')
    if len(points) == 1:
        if document['physical_verified']:
            raise ValueError('One point cannot qualify a height scale')
    else:
        turns = points[1]['motor_turns']-points[0]['motor_turns']
        height = points[1]['height_m']-points[0]['height_m']
        if abs(turns) <= .01 or height < .001 or not 1e-5 <= abs(height/turns) <= .1:
            raise ValueError('Lift scale needs distinct, plausible measured turns and heights')
    return copy.deepcopy(document)


def load_lift_calibration(path, *, evidence_root=None):
    """Read remembered calibration, verifying linked evidence exists on disk."""
    path = Path(path)
    with path.open('rb') as stream:
        raw = stream.read(16385)
    if len(raw) > 16384:
        raise ValueError('Lift configuration exceeds 16 KiB')
    def invalid_constant(value):
        raise ValueError('Nonfinite JSON value in lift calibration')
    document = validate_lift_calibration(json.loads(raw, parse_constant=invalid_constant))
    root = Path(evidence_root) if evidence_root is not None else Path(__file__).resolve().parents[1]
    for point in document['points']:
        evidence = Path(point['evidence_path'])
        if not evidence.is_absolute():
            evidence = root/evidence
        if not evidence.is_file() or evidence.stat().st_size <= 0:
            raise ValueError('Lift calibration evidence is absent or empty: '+str(evidence))
    return document


def calibration_status(document, boot_id):
    document = validate_lift_calibration(document)
    points = document['points']
    if len(points) != 2:
        reason = 'second_measured_height_point_missing'
    elif not document['physical_verified']:
        reason = 'physical_scale_verification_pending'
    elif document['encoder_reference']['boot_id'] != boot_id:
        reason = 'encoder_reference_boot_changed'
    else:
        reason = 'ok'
    ready = reason == 'ok'
    scale = ((points[1]['height_m']-points[0]['height_m']) /
             (points[1]['motor_turns']-points[0]['motor_turns'])) if ready else None
    margin = document['soft_margin_m']
    return dict(height_calibrated=ready, reason=reason, metres_per_motor_turn=scale,
                lower_reference=copy.deepcopy(points[0]),
                soft_min_m=margin, soft_max_m=document['travel_limit_m']-margin,
                calibration_id=document['calibration_id'], physical_execution_available=False)


def height_from_turns(motor_turns, document, *, boot_id):
    status = calibration_status(document, boot_id)
    if not status['height_calibrated']:
        raise ValueError('Lift height unavailable: '+status['reason'])
    if not _finite(motor_turns):
        raise ValueError('Finite measured motor turns required')
    origin = status['lower_reference']
    height = origin['height_m']+(motor_turns-origin['motor_turns'])*status['metres_per_motor_turn']
    if not _finite(height) or not 0 <= height <= document['travel_limit_m']:
        raise ValueError('Measured lift position is outside calibrated mechanical travel')
    return height


def plan_lift_target(motor_turns, delta_m, document, *, boot_id, max_delta_m=.02):
    """Calculate a bounded candidate only, never a motor command/permission."""
    start = height_from_turns(motor_turns, document, boot_id=boot_id)
    status = calibration_status(document, boot_id)
    if (not _finite(delta_m) or not _finite(max_delta_m) or not 0 < max_delta_m <= .02
            or abs(delta_m) > max_delta_m):
        raise ValueError('Lift candidate exceeds the small-step calculation envelope')
    target = start+delta_m
    if not status['soft_min_m'] <= target <= status['soft_max_m']:
        raise ValueError('Lift candidate crosses a soft limit; no clipping or execution performed')
    turns = motor_turns+delta_m/status['metres_per_motor_turn']
    return dict(start_height_m=start, target_height_m=target, target_motor_turns=turns,
                delta_m=delta_m, calibration_id=status['calibration_id'],
                physical_execution_available=False)
