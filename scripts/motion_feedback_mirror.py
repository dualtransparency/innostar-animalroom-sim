#!/usr/bin/env python3
"""Read-only measured limb mirror for an explicitly leased motion program.

No targets, commands, device access, or timestamp refreshes occur here.
"""
import json
import math
from pathlib import Path
import time

from inspect_upper_body import HAND_ORDER
from telemetry_common import BOOT_ID, envelope

ROOT = Path(__file__).resolve().parents[1]
RUN = Path('/run/svtrobo-control')
IDENTITY = ('boot_id', 'session_id', 'request_id', 'ticket_id', 'plan_hash')
MAPPING = {'can0': ('left', 0x28), 'can1': ('right', 0x27)}
O6_RAD_MAX = (.58, 1.36, 1.6, 1.6, 1.6, 1.6)
WORKER_PHASES = {'preload', 'enable', 'ramp', 'ready', 'running', 'segment_complete', 'motion_complete'}


def capture_hand_fields(samples):
    """Copy the wire's measured bytes and original receive times, never targets."""
    return {bus: {name: dict(values=list(samples[(bus, code)][0]),
                            receive_monotonic_s=samples[(bus, code)][1])
                  for code, name in ((1, 'position_raw'), (0x33, 'temperature_raw'), (0x35, 'fault_raw'))
                  if (bus, code) in samples} for bus in MAPPING}


def number(value):
    try: return type(value) in (int, float) and math.isfinite(value)
    except OverflowError: return False


def fresh(record, now, boot, limit=.25):
    return (isinstance(record, dict) and record.get('boot_id') == boot
            and number(record.get('monotonic_s')) and 0 <= now-record['monotonic_s'] <= limit)


def claimed(state, control, boot=BOOT_ID):
    """A stale active claim still prevents substitution with old resident data."""
    return any(isinstance(row, dict) and row.get('boot_id') == boot and (
        row.get('active') is True or row.get('awaiting_terminal') is True
        or row.get('phase') in ('preparing', 'running') and row.get('request_id') is not None)
        for row in (state, control))


def empty_snapshot(sequence, now, reason):
    result = envelope('upper_body', sequence, online=False)
    result.update(monotonic_ns=int(now*1e9), paused_for_controller=True,
                  telemetry_source='motion_program_measured_feedback', reason=reason,
                  arms={side: {} for side, _ in MAPPING.values()}, hands={}, joints={},
                  missing_arm_ids={side: list(range(1, 8)) for side, _ in MAPPING.values()},
                  physical_mapping={'can0': 'left', 'can1': 'right'},
                  pose_mapping_verified=False, real_control_available=False)
    for bus, (side, hand_id) in MAPPING.items():
        result['hands'][side] = dict(can_id=hand_id, bus=bus, valid=False, fields={},
            reason='No separately fresh measured program hand feedback',
            mapping='SDK_estimate_unverified_physically')
    return result


def program_snapshot(state, control, lease, arms, arms_before, hands, sequence, *, now, boot=BOOT_ID):
    """Pure bridge. Only worker receive times can make individual joints valid."""
    result = empty_snapshot(sequence, now, 'Motion program source/identity/lease unavailable')
    if not all(fresh(row, now, boot) for row in (state, control, lease)):
        return result
    identity = {k: state.get(k) for k in IDENTITY}
    if (not all(isinstance(v, str) and v for v in identity.values())
            or type(state.get('schema_version')) is not int or state['schema_version'] != 1
            or state.get('kind') != 'gui_motion_plan_v1'
            or type(control.get('schema_version')) is not int or control['schema_version'] != 1
            or control.get('kind') != 'gui_motion_plan_input_v1'
            or type(lease.get('schema_version')) is not int or lease['schema_version'] != 1
            or lease.get('kind') != 'motion_program_lease_v1'
            or any(any(row.get(k) != v for k, v in identity.items()) for row in (control, lease))
            or state.get('phase') not in ('preparing', 'running')
            or control.get('active') is not True or control.get('awaiting_terminal') is not True
            or control.get('execution_enabled') is not True or control.get('ready') is not True
            or control.get('neutral') is not True or control.get('manual_armed') is not False
            or control.get('arm_resident_owner') is not None
            or lease.get('continue') is not True
            or lease.get('phase') not in ('preparing', 'running', 'settling', 'finishing')):
        return result
    index = state.get('active_segment_index')
    if type(index) is not int or not 0 <= index < 64 or lease.get('segment_index') != index:
        return result
    result.update(**identity, active_segment_index=index, source_monotonic_s=state['monotonic_s'])

    def worker_ok(row):
        return (fresh(row, now, boot, .15) and all(row.get(k) == v for k, v in identity.items())
                and row.get('segment_index') == index and row.get('phase') in WORKER_PHASES)

    before_ok = isinstance(arms_before, dict) and all(arms_before.get(k) == v for k, v in identity.items())
    if worker_ok(arms) and before_ok and isinstance(arms.get('states'), dict):
        scales = arms_before.get('limits', {})
        if not isinstance(scales, dict): scales = {}
        for bus, (side, _) in MAPPING.items():
            missing = []
            for motor in range(1, 8):
                key = f'{bus}:{motor}'
                sample, scale = arms['states'].get(key), scales.get(key)
                numeric = ('position_rad', 'velocity_rad_s', 'reported_torque_Nm',
                           'mos_temperature_C', 'rotor_temperature_C', 'time')
                if (not isinstance(sample, dict) or not all(number(sample.get(k)) for k in numeric)
                        or not isinstance(scale, (list, tuple)) or len(scale) != 3
                        or not all(number(v) and v > 0 for v in scale)):
                    result['arms'][side][str(motor)] = dict(valid=False, reason='missing_feedback_or_scale')
                    missing.append(motor)
                    continue
                age, stamp = now-sample['time'], int(sample['time']*1e9)
                valid = (0 <= age <= .15 and type(sample.get('status_nibble')) is int
                         and sample['status_nibble'] in (0, 1))
                result['arms'][side][str(motor)] = dict(sample, valid=valid, age_s=age,
                    position_deg=math.degrees(sample['position_rad']),
                    monotonic_ns=stamp, bus=bus, source='motion_program_motor_feedback',
                    parameters=dict(zip(('pmax', 'vmax', 'tmax'), scale)))
                result['joints'][f'openarm_{side}_joint{motor}'] = dict(
                    position_rad=sample['position_rad'], velocity_rad_s=sample['velocity_rad_s'],
                    reported_torque_Nm=sample['reported_torque_Nm'], valid=valid,
                    monotonic_ns=stamp, source='motion_program_motor_feedback',
                    mapping='driver_identity_unverified_physically')
                if not valid: missing.append(motor)
            result['missing_arm_ids'][side] = missing

    if worker_ok(hands) and isinstance(hands.get('measured_fields'), dict):
        for bus, (side, _) in MAPPING.items():
            raw_fields = hands['measured_fields'].get(bus, {})
            if not isinstance(raw_fields, dict): continue
            fields = {}
            for name in ('position_raw', 'temperature_raw', 'fault_raw'):
                field = raw_fields.get(name)
                if (isinstance(field, dict) and number(field.get('receive_monotonic_s'))
                        and isinstance(field.get('values'), list) and len(field['values']) == 6
                        and all(type(v) is int and 0 <= v <= 255 for v in field['values'])):
                    fields[name] = dict(values=list(field['values']),
                        monotonic_ns=int(field['receive_monotonic_s']*1e9),
                        source='motion_program_O6_receive')
            position, temp, fault = (fields.get(k) for k in ('position_raw', 'temperature_raw', 'fault_raw'))
            valid = bool(position and temp and fault and all(
                0 <= now-field['monotonic_ns']/1e9 <= limit
                for field, limit in ((position, .2), (temp, .5), (fault, .5)))
                and not any(fault['values']) and max(temp['values']) < 45)
            result['hands'][side].update(fields=fields, valid=valid,
                reason='ok' if valid else 'Measured position/health missing, stale or faulted')
            if position:
                for i, name in enumerate(HAND_ORDER):
                    result['joints'][('lh_' if side == 'left' else 'rh_')+name] = dict(
                        position_rad=(255-position['values'][i])/255*O6_RAD_MAX[i],
                        raw_0_255=position['values'][i], valid=valid,
                        monotonic_ns=position['monotonic_ns'], source='motion_program_O6_feedback_SDK_mapping',
                        mapping='SDK_estimate_unverified_physically')
    result['online'] = any(item['valid'] for item in result['joints'].values())
    result['reason'] = 'Measured worker feedback' if result['online'] else 'No fresh measured worker joints'
    return result


def read_json(path):
    try:
        with Path(path).open() as stream: return json.load(stream)
    except (OSError, ValueError, TypeError): return None


def load_program_snapshot(sequence, *, run_dir=RUN, log_root=ROOT/'log', clock=time.monotonic, boot=BOOT_ID):
    """Return None only when no generic program claims ownership of the bus."""
    state = read_json(Path(run_dir)/'svtrobo-motion-plan-state.json')
    control = read_json(Path(run_dir)/'svtrobo-motion-plan-input.json')
    if not claimed(state, control, boot): return None
    now = clock()
    if not isinstance(state, dict) or not isinstance(state.get('log_dir'), str):
        return empty_snapshot(sequence, now, 'Active motion program has no verified feedback directory')
    try:
        folder = Path(state['log_dir']).resolve()
        if not folder.is_relative_to(Path(log_root).resolve()) or folder == Path(log_root).resolve():
            raise ValueError('Outside configured log root')
        records = [read_json(folder/name) for name in ('lease.json', 'arms_state.json', 'arms_before.json', 'hands_state.json')]
    except (OSError, ValueError, RuntimeError):
        return empty_snapshot(sequence, now, 'Motion program feedback directory is invalid')
    return program_snapshot(state, control, *records, sequence, now=clock(), boot=boot)
