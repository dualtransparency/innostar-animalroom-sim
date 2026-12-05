#!/usr/bin/env python3
"""Bounded semantic motion proposals and pure kinematic previews, never control."""
import copy
import json
import math
from pathlib import Path

CUES = ('none', 'left', 'right', 'both')
STEP_KEYS = ('duration_s', 'dx_m', 'dy_m', 'yaw_deg', 'arm_cue', 'elbow_delta_deg',
             'hand_cue', 'finger_raw_delta')
PLAN_SCHEMA = {
    'type': 'object', 'additionalProperties': False,
    'properties': {'schema_version': {'type': 'integer', 'enum': [1]},
                   'intent_zh': {'type': 'string'},
                   'steps': {'type': 'array', 'items': {
                       'type': 'object', 'additionalProperties': False,
                       'properties': {**{k: {'type': 'number'} for k in STEP_KEYS if not k.endswith('_cue')},
                                      'arm_cue': {'type': 'string', 'enum': list(CUES)},
                                      'hand_cue': {'type': 'string', 'enum': list(CUES)}},
                       'required': list(STEP_KEYS)}},
                   },
    'required': ['schema_version', 'intent_zh', 'steps'],
}


def finite(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def validate_plan(plan):
    """Strict schema plus coupled limits; JSON Schema alone is not sufficient."""
    if not isinstance(plan, dict) or set(plan) != {'schema_version', 'intent_zh', 'steps'}:
        raise ValueError('Plan must contain only schema_version, intent_zh and steps')
    if type(plan['schema_version']) is not int or plan['schema_version'] != 1:
        raise ValueError('Unsupported schema version')
    if not isinstance(plan['intent_zh'], str) or not 1 <= len(plan['intent_zh'].strip()) <= 320:
        raise ValueError('A concise intent of 1–320 characters is required')
    if not any('\u4e00' <= c <= '\u9fff' for c in plan['intent_zh']):
        raise ValueError('intent_zh must include a Chinese description')
    steps = plan['steps']
    if not isinstance(steps, list) or not 1 <= len(steps) <= 4:
        raise ValueError('One to four steps are required')
    normalized, path = [], 0.
    for i, row in enumerate(steps):
        if not isinstance(row, dict) or set(row) != set(STEP_KEYS):
            raise ValueError(f'Step {i}: unsupported or missing fields')
        if any(not finite(row[k]) for k in STEP_KEYS if not k.endswith('_cue')):
            raise ValueError(f'Step {i}: finite numeric values are required')
        if row['arm_cue'] not in CUES or row['hand_cue'] not in CUES:
            raise ValueError(f'Step {i}: unsupported semantic cue')
        if not 3 <= row['duration_s'] <= 12:
            raise ValueError(f'Step {i}: duration must be 3–12 seconds')
        distance = math.hypot(row['dx_m'], row['dy_m'])
        if distance > .3+1e-12 or abs(row['yaw_deg']) > 15:
            raise ValueError(f'Step {i}: translation norm <=0.30 m and yaw <=15 degrees')
        if not 0 <= row['elbow_delta_deg'] <= 25 or not -32 <= row['finger_raw_delta'] <= 0:
            raise ValueError(f'Step {i}: arm/hand proposal exceeds preview limits')
        if ((row['arm_cue'] == 'none' and row['elbow_delta_deg'] != 0)
                or (row['hand_cue'] == 'none' and row['finger_raw_delta'] != 0)):
            raise ValueError(f'Step {i}: nonzero amplitude with a disabled cue')
        path += distance
        normalized.append({k: row[k] if k.endswith('_cue') else float(row[k]) for k in STEP_KEYS})
    if path > 1.+1e-12:
        raise ValueError('Total proposed translation path exceeds 1 metre')
    return dict(schema_version=1, intent_zh=plan['intent_zh'].strip(), steps=normalized)


def load_plan(path):
    """Accept raw model JSON or an application report; never trust prior flags."""
    path = Path(path)
    if path.stat().st_size > 256*1024:
        raise ValueError('Plan file exceeds 256 KiB')
    document = json.loads(path.read_text())
    if isinstance(document, dict) and document.get('kind') == 'twin_motion_plan_report':
        document = document.get('plan')
    return validate_plan(document)


def plan_summary(plan):
    plan = validate_plan(plan)
    return dict(duration_s=sum(s['duration_s'] for s in plan['steps']),
                translation_path_m=sum(math.hypot(s['dx_m'], s['dy_m']) for s in plan['steps']),
                absolute_yaw_sum_deg=sum(abs(s['yaw_deg']) for s in plan['steps']),
                hardware_execution_eligible=False,
                hardware_ineligible_reasons=['Joint mapping signs/zeros and hand angular calibration remain provisional.',
                    'No verified contact, collision, dynamic or whole-body execution model.',
                    'This software only previews model poses; it has no robot command interface.'])


def _reference_base(snapshot):
    base = snapshot.get('base_pose')
    if not isinstance(base, dict) or base.get('valid') is not True:
        return [0., 0., 0.], [1., 0., 0., 0.], ['Base preview uses an unobserved CAD origin, not a measured pose.']
    xyz, q = base.get('xyz'), base.get('quaternion_wxyz')
    if (not isinstance(xyz, list) or len(xyz) != 3 or not isinstance(q, list) or len(q) != 4
            or not all(finite(x) for x in xyz+q)):
        raise ValueError('Invalid reference base pose')
    norm = math.hypot(*q)
    if not 1e-12 < norm < 1e6:
        raise ValueError('Invalid reference quaternion norm')
    return list(xyz), [v/norm for v in q], []


def _yaw(q):
    w, x, y, z = q
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def _rotate_yaw(q, angle):
    w, x, y, z = q
    c, s = math.cos(angle/2), math.sin(angle/2)
    return [c*w-s*z, c*x-s*y, c*y+s*x, c*z+s*w]


def sample_plan(plan, elapsed_s, start_snapshot, mapping):
    """Revalidate and sample FK-only motion against a frozen named-pose origin.

    Each base delta is relative to that step's initial body frame. Arms and
    fingers return to the supplied start pose at the end of every step. There
    is no interpolation of source sessions, no control output and no dynamics.
    """
    plan = validate_plan(plan)
    if not finite(elapsed_s) or elapsed_s < 0:
        raise ValueError('Elapsed time must be finite and nonnegative')
    if not isinstance(start_snapshot, dict) or not start_snapshot.get('boot_id'):
        raise ValueError('A frozen reference snapshot with boot identity is required')
    positions = copy.deepcopy(start_snapshot.get('joint_positions_rad_m', {}))
    if not isinstance(positions, dict) or any(not finite(v) for v in positions.values()):
        raise ValueError('Invalid named reference positions')
    xyz, quat, warnings = _reference_base(start_snapshot)
    qualities = start_snapshot.get('joint_quality', {})
    elapsed, step_index, blend = elapsed_s, 0, 0.
    active = None
    for step_index, step in enumerate(plan['steps']):
        phase = min(1., elapsed/step['duration_s'])
        progress = phase**3*(10+phase*(-15+6*phase))
        heading = _yaw(quat)
        dx, dy = step['dx_m']*progress, step['dy_m']*progress
        xyz[0] += dx*math.cos(heading)-dy*math.sin(heading)
        xyz[1] += dx*math.sin(heading)+dy*math.cos(heading)
        quat = _rotate_yaw(quat, math.radians(step['yaw_deg'])*progress)
        if phase < 1:
            active, blend = step, math.sin(math.pi*phase)**2
            break
        elapsed -= step['duration_s']
    if active is not None:
        for side, sign in (('left', 1), ('right', -1)):
            if active['arm_cue'] in (side, 'both'):
                name = 'openarm_'+side+'_joint4'
                if name in positions:
                    positions[name] += sign*math.radians(active['elbow_delta_deg'])*blend
                else:
                    warnings.append('Unknown elbow reference; omitted '+name)
            if active['hand_cue'] not in (side, 'both'):
                continue
            entries = [e for e in mapping.get('joints', []) if e.get('feedback', {}).get('kind') == 'hand_raw'
                       and e['feedback'].get('side') == side and e['feedback'].get('channel') in (2, 3, 4, 5)]
            if not entries:
                warnings.append('No explicit finger mapping for '+side)
            for entry in entries:
                name, scale = entry['model_joint'], entry.get('scale_to_model_unit')
                raw = qualities.get(name, {}).get('source_value')
                if (name not in positions or not finite(scale) or scale <= 0 or entry.get('sign') not in (-1, 1)
                        or not finite(raw) or not 0 <= raw <= 255):
                    warnings.append('Unknown finger reference or scale; omitted '+name)
                    continue
                target_raw = max(0., raw+active['finger_raw_delta'])
                positions[name] += entry['sign']*scale*(target_raw-raw)*blend
    return dict(joint_positions_rad_m=positions,
                base_pose=dict(valid=True, xyz=xyz, quaternion_wxyz=quat, source='offline_kinematic_plan',
                               preview_only=True, world_localized=False),
                reference_identity=dict(boot_id=start_snapshot['boot_id'],
                    captured_monotonic_ns=start_snapshot.get('captured_monotonic_ns'),
                    mapping_sha256=start_snapshot.get('mapping_sha256'),
                    base_source_identity=(start_snapshot.get('base_pose') or {}).get('identity')),
                preview_warnings=warnings, complete=active is None, step_index=step_index,
                hardware_execution_eligible=False)
