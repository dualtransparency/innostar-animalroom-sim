"""Offline surveyed SE(2) registration and *proposal* export, never dispatch.

T_map_odom maps odometry coordinates into the animal-room design map. Scale is
fixed at one. JSON flags are recorded survey assertions, not sensor evidence.
This module does not read telemetry, open IPC, or import a hardware client.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import time


MAX_POINTS = 512
MAX_FILE_BYTES = 2 * 1024 * 1024
IDENTITY_KEYS = {'boot_id', 'session_id', 'calibration_id'}


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=False, allow_nan=False).encode()


def _hash(value):
    return hashlib.sha256(_canonical(value)).hexdigest()


def _finite(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


def _vector(value, count):
    return (isinstance(value, (list, tuple)) and len(value) == count
            and all(_finite(v) and abs(v) <= 1e6 for v in value))


def _identity(value):
    return (isinstance(value, dict) and set(value) == IDENTITY_KEYS
            and all(isinstance(v, str) and 0 < len(v) <= 256 for v in value.values()))


def _text(value):
    return isinstance(value, str) and 0 < len(value.strip()) <= 256


def registration_template(scenario=None):
    """Input template. Empty measurements and false verification are deliberate."""
    result = dict(map_points_xy_m=[], odom_points_xy_m=[], metadata=dict(
        survey_id='', survey_verified=False, source_values_verified=False,
        map_revision='', map_sha256='', odometry_identity=dict(
            boot_id='', session_id='', calibration_id='')), localization=dict(
        pose_xyyaw=[0., 0., 0.], captured_unix_s=0.,
        source_values_verified=False, odometry_identity=dict(
            boot_id='', session_id='', calibration_id='')))
    if scenario is not None:
        if scenario not in ('dog', 'monkey'): raise ValueError('Unknown animal-room scenario')
        result['metadata']['scenario'] = scenario
        from animalroom_scene import scenario_resources
        resources=scenario_resources(scenario)
        result['metadata']['map_sha256']=hashlib.sha256(resources['scene'].read_bytes()).hexdigest()
        result['metadata']['map_revision']=resources['revision']
    result['instructions'] = [
        'Measure corresponding fixed landmarks in map metres and current odometry metres; retain pairing order',
        'Prefer three or more widely separated landmarks; do not invent measurements or fit scale',
        'Map hash/revision identify the design file only; survey_verified still requires a physical survey',
        'Copy real boot/session/calibration identity and fresh localization only after checking their source',
        'Verification flags deliberately remain false until the operator has verified each source']
    return result


def fit_registration(map_points_xy_m, odom_points_xy_m, metadata=None):
    """Least-squares rigid fit from >=2 corresponding, measured 2-D points."""
    if (not isinstance(map_points_xy_m, (list, tuple))
            or not isinstance(odom_points_xy_m, (list, tuple))
            or not 2 <= len(map_points_xy_m) <= MAX_POINTS
            or len(map_points_xy_m) != len(odom_points_xy_m)
            or not all(_vector(p, 2) for p in list(map_points_xy_m)+list(odom_points_xy_m))):
        raise ValueError('Supply 2..512 finite paired map and odometry XY measurements')
    if metadata is not None and not isinstance(metadata, dict):
        raise ValueError('Registration metadata must be an object')
    points = [[list(map(float, p)) for p in group]
              for group in (map_points_xy_m, odom_points_xy_m)]
    target, source = points
    n = len(source)
    mc = [sum(p[k] for p in target)/n for k in range(2)]
    oc = [sum(p[k] for p in source)/n for k in range(2)]
    spread = [sum((p[0]-c[0])**2+(p[1]-c[1])**2 for p in group)/n
              for group, c in ((target, mc), (source, oc))]
    if min(spread) < .01:
        raise ValueError('Survey points need a useful baseline (at least 20 cm for two points)')
    dot = cross = 0.
    for m, o in zip(target, source):
        ox, oy, mx, my = o[0]-oc[0], o[1]-oc[1], m[0]-mc[0], m[1]-mc[1]
        dot += ox*mx+oy*my
        cross += ox*my-oy*mx
    if math.hypot(dot, cross) < 1e-10:
        raise ValueError('Point correspondence does not define a rigid orientation')
    yaw = math.atan2(cross, dot)
    c, s = math.cos(yaw), math.sin(yaw)
    translation = [mc[0]-c*oc[0]+s*oc[1], mc[1]-s*oc[0]-c*oc[1]]
    residuals = [math.hypot(c*o[0]-s*o[1]+translation[0]-m[0],
                           s*o[0]+c*o[1]+translation[1]-m[1])
                 for m, o in zip(target, source)]
    metadata = copy.deepcopy(metadata or {})
    _canonical(metadata)  # Reject NaN and non-JSON fields before storing anything.
    result = dict(schema_version=1, kind='dengo_map_registration',
                  transform_convention='T_map_odom', scale=1.,
                  translation_xy_m=translation, yaw_rad=yaw,
                  map_points_xy_m=target, odom_points_xy_m=source,
                  rms_error_m=math.sqrt(sum(e*e for e in residuals)/n),
                  max_error_m=max(residuals), residuals_m=residuals,
                  point_count=n, metadata=metadata,
                  hardware_execution_eligible=False, physical_calibration_validated=False)
    result['registration_hash'] = _hash(result)
    return result


def validate_registration(registration):
    if not isinstance(registration, dict) or registration.get('kind') != 'dengo_map_registration':
        raise ValueError('Expected a Dengo map registration')
    payload = {k: v for k, v in registration.items() if k != 'registration_hash'}
    if registration.get('registration_hash') != _hash(payload):
        raise ValueError('Registration content hash mismatch')
    expected = fit_registration(registration.get('map_points_xy_m'),
                                registration.get('odom_points_xy_m'), registration.get('metadata'))
    if _canonical(expected) != _canonical(registration):
        raise ValueError('Registration differs from its paired rigid fit')
    return copy.deepcopy(registration)


def transform_pose(registration, pose_xyyaw, direction='map_to_odom'):
    """Transform an XY/yaw pose. Heading rotates; scale remains exactly one."""
    validate_registration(registration)
    if not _vector(pose_xyyaw, 3):
        raise ValueError('Pose must be three finite XY/yaw values')
    if direction not in ('map_to_odom', 'odom_to_map'):
        raise ValueError('Unknown transform direction')
    x, y, yaw = pose_xyyaw
    tx, ty = registration['translation_xy_m']; angle = registration['yaw_rad']
    c, s = math.cos(angle), math.sin(angle)
    if direction == 'map_to_odom':
        x, y = x-tx, y-ty
        return [c*x+s*y, -s*x+c*y, math.remainder(yaw-angle, 2*math.pi)]
    return [c*x-s*y+tx, s*x+c*y+ty, math.remainder(yaw+angle, 2*math.pi)]


def transform_waypoints(registration, points, direction='map_to_odom'):
    if not isinstance(points, (list, tuple)) or not len(points) <= 4096 or not all(_vector(p, 2) for p in points):
        raise ValueError('Expected at most 4096 finite XY waypoints')
    return [transform_pose(registration, [*p, 0.], direction)[:2] for p in points]


def qualify_registration(registration, localization, *, map_sha256=None,
                         map_revision=None, now_s=None, max_age_s=5.):
    """Check supplied provenance and freshness; never establish it ourselves."""
    validate_registration(registration)
    if not _finite(max_age_s) or not 0 < max_age_s <= 60:
        raise ValueError('Localization freshness interval must be within 0..60 seconds')
    now_s = time.time() if now_s is None else now_s
    if not _finite(now_s):
        raise ValueError('Current time must be finite')
    m = registration['metadata']; blockers = []
    for field in ('survey_id', 'map_revision', 'map_sha256'):
        if not _text(m.get(field)): blockers.append('Missing '+field)
    for field in ('survey_verified', 'source_values_verified'):
        if m.get(field) is not True: blockers.append(field+' is not confirmed')
    if not _identity(m.get('odometry_identity')): blockers.append('Missing surveyed odometry identity')
    if map_sha256 is not None and m.get('map_sha256') != map_sha256:
        blockers.append('Survey map hash differs from mission map')
    if map_revision is not None and m.get('map_revision') != map_revision:
        blockers.append('Survey map revision differs from mission revision')
    if registration['rms_error_m'] > .03 or registration['max_error_m'] > .06:
        blockers.append('Rigid-fit residual exceeds 3 cm RMS or 6 cm maximum')
    localization = localization if isinstance(localization, dict) else {}
    if not _vector(localization.get('pose_xyyaw'), 3): blockers.append('Missing finite current odometry pose')
    if not _identity(localization.get('odometry_identity')) or localization.get('odometry_identity') != m.get('odometry_identity'):
        blockers.append('Current odometry identity differs from survey')
    if localization.get('source_values_verified') is not True:
        blockers.append('Current localization source is not user verified')
    captured = localization.get('captured_unix_s')
    age = now_s-captured if _finite(captured) else None
    if age is None or not 0 <= age <= max_age_s: blockers.append('Current localization is stale or future dated')
    return dict(qualified=not blockers, blockers=blockers, localization_age_s=age,
                rms_error_m=registration['rms_error_m'], max_error_m=registration['max_error_m'],
                hardware_execution_eligible=False, physical_calibration_validated=False,
                warnings=['Survey and localization assertions require independent physical verification',
                          'Registration qualification does not validate robot dynamics, obstacles or actuator mapping'])


def _artifact_path(path):
    path = Path(path).expanduser().resolve()
    if any(path == p or p in path.parents for p in map(Path, ('/run', '/dev', '/proc', '/sys'))):
        raise ValueError('Offline artifacts cannot be written to runtime or device directories')
    if path.exists() and not path.is_file():
        raise ValueError('Artifact destination must be a regular file')
    return path


def _save(path, value):
    path = _artifact_path(path); payload = json.dumps(value,indent=2,allow_nan=False)+'\n'
    if len(payload.encode()) > MAX_FILE_BYTES: raise ValueError('Artifact exceeds 2 MiB')
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix='.'+path.name+'.', suffix='.tmp', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as stream:
            stream.write(payload)
            stream.flush(); os.fsync(stream.fileno())
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp): os.unlink(tmp)
    return path


def save_registration(path, registration):
    return _save(path, validate_registration(registration))


def load_registration(path):
    path = _artifact_path(path)
    if path.stat().st_size > MAX_FILE_BYTES: raise ValueError('Registration exceeds 2 MiB')
    document = json.loads(path.read_text())
    if isinstance(document,dict) and {'map_points_xy_m','odom_points_xy_m','metadata'} <= set(document) and 'kind' not in document:
        return fit_registration(document['map_points_xy_m'],document['odom_points_xy_m'],document['metadata'])
    return validate_registration(document)


def load_localization(path):
    """Read an explicitly supplied measurement, never acquire live robot data."""
    path = _artifact_path(path)
    if path.stat().st_size > MAX_FILE_BYTES: raise ValueError('Localization exceeds 2 MiB')
    value = json.loads(path.read_text())
    if isinstance(value,dict) and 'localization' in value: value = value['localization']
    if not isinstance(value,dict) or not _vector(value.get('pose_xyyaw'),3):
        raise ValueError('Localization requires pose_xyyaw')
    _canonical(value)
    return value


def export_mission_proposals(plan, registration, localization, output_path=None, *, now_s=None,
                             validation_report=None):
    """Export compiler-shaped proposals plus semantic annotations; send nothing.

    Chunks are bounded to 48 <=1m translations (at most 144 compiler segments).
    Later chunks contain a predicted reference and MUST be rebound to a fresh
    localization by a future executor. Doors, dwell, capture, and final viewing
    yaw remain annotations because the current base compiler cannot encode them.
    """
    from motion_program import MAX_SEGMENTS, MAX_WAYPOINTS, VERSION
    if not isinstance(plan, dict) or plan.get('kind') not in ('dengo_inspection_mission', 'dengo_patrol_mission'):
        raise ValueError('Expected an offline animal-room mission')
    clean = {k:v for k,v in plan.items() if k != 'plan_hash'}
    if plan.get('plan_hash') != _hash(clean): raise ValueError('Mission content hash mismatch')
    legs = plan.get('legs', [plan])
    if not isinstance(legs, list) or not 1 <= len(legs) <= 64:
        raise ValueError('Export requires one to 64 inspection legs')
    map_sha = plan.get('scene_sha256') or legs[0].get('scene_sha256')
    revision = plan.get('source_revision') or legs[0].get('source_revision')
    if registration is None:
        artifact = dict(schema_version=1,kind='dengo_real_mission_export_proposal',
            source_plan_hash=plan['plan_hash'],registration_hash=None,scene_sha256=map_sha,
            map_revision=revision,compiler_version=VERSION,target_ids=[l['target']['id'] for l in legs],
            qualification=dict(qualified=False,blockers=['No surveyed map registration supplied']),
            proposals=[],semantic_legs=[],geometry_validation=copy.deepcopy(validation_report),
            hardware_execution_eligible=False,dispatched=False,dynamics_validated=False,
            warnings=['Blocked offline review artifact only; no controller or IPC was contacted'])
        artifact['export_hash']=_hash(artifact)
        if output_path is not None: _save(output_path,artifact)
        return artifact
    qualification = qualify_registration(registration, localization, map_sha256=map_sha,
                                         map_revision=revision, now_s=now_s)
    if not isinstance(validation_report,dict):
        qualification['blockers'].append('No bound geometry validation report supplied')
    else:
        content={k:v for k,v in validation_report.items() if k!='report_hash'}
        if (validation_report.get('report_hash') != _hash(content)
                or validation_report.get('plan_hash') != plan['plan_hash']
                or validation_report.get('map_sha256') != map_sha):
            qualification['blockers'].append('Geometry validation report hash/plan/map binding differs')
        if validation_report.get('passed') is not True:
            qualification['blockers'].append('Sampled geometry screening did not pass')
    identity = copy.deepcopy(registration['metadata'].get('odometry_identity'))
    if not _identity(identity): identity = dict(boot_id='UNVERIFIED', session_id='UNVERIFIED', calibration_id='UNVERIFIED')
    entries = []; all_ids = []
    expected_start = transform_pose(registration, plan['start_pose_xyyaw'])
    if isinstance(localization, dict) and _vector(localization.get('pose_xyyaw'), 3):
        current = localization['pose_xyyaw']
        if (math.dist(current[:2], expected_start[:2]) > .01
                or abs(math.remainder(current[2]-expected_start[2], 2*math.pi)) > .02):
            qualification['blockers'].append('Current pose differs from registered mission start')
    qualification['qualified'] = not qualification['blockers']
    for leg_index, leg in enumerate(legs):
        target = leg.get('target', {}); target_id = target.get('id')
        if not _text(target_id): raise ValueError('Inspection target ID is required')
        all_ids.append(target_id)
        start = transform_pose(registration, leg['start_pose_xyyaw'])
        waypoints = transform_waypoints(registration, leg['waypoints_xy_m'])
        points = []; origin = start[:2]
        for end in waypoints:
            distance = math.dist(origin, end)
            if distance < .015:
                if distance > 1e-8:
                    qualification['warnings'].append('Sub-1.5 cm waypoint omitted in export for '+target_id)
                continue
            count = math.ceil(distance-1e-10)
            if count > 4096: raise ValueError('Export path exceeds resource budget')
            points.extend([[origin[k]+(end[k]-origin[k])*i/count for k in range(2)] for i in range(1,count+1)])
            origin = end
        if len(points) > 4096: raise ValueError('Export leg exceeds 4096 metre-size intervals')
        speed = leg.get('speed_m_s', .2)
        if not _finite(speed) or not .02 <= speed <= .5: raise ValueError('Invalid mission speed')
        # Short chunks also bound nominal duration at the compiler's minimum speed.
        chunk_size = min(48, MAX_WAYPOINTS, MAX_SEGMENTS//3, max(1, int(1000*speed)))
        reference = start
        if not entries and leg_index == 0 and isinstance(localization,dict) and _vector(localization.get('pose_xyyaw'),3):
            reference=list(localization['pose_xyyaw'])
        for offset in range(0, len(points), chunk_size):
            chunk = points[offset:offset+chunk_size]
            chunk_id = f"{target_id}:leg-{leg_index+1}:chunk-{offset//chunk_size+1}"
            proposal = dict(schema_version=1, kind='motion_proposal',
                source=dict(type='waypoints', id=chunk_id, title='Dengo animal-room: '+target_id),
                motion=dict(type='waypoints', points_xy_m=chunk, heading_policy='face_next_segment',
                    speed_m_s=float(speed), upper_body_cue='none', reference_odom_identity=identity,
                    reference_pose_xyyaw=reference[:]))
            entries.append(dict(proposal=proposal, target_id=target_id, leg_index=leg_index,
                room_id=target.get('room_id'), cage_id=target.get('cage_id'),
                compartment_id=target.get('compartment_id'), chunk_id=chunk_id,
                requires_fresh_reference=True, reference_is_predicted=bool(entries),
                maximum_compiler_segments=len(chunk)*3))
            prior = chunk[-2] if len(chunk)>1 else reference[:2]
            reference = [*chunk[-1], math.atan2(chunk[-1][1]-prior[1], chunk[-1][0]-prior[0])]
    artifact = dict(schema_version=1, kind='dengo_real_mission_export_proposal',
        source_plan_hash=plan['plan_hash'], registration_hash=registration['registration_hash'],
        scene_sha256=map_sha, map_revision=revision, compiler_version=VERSION,
        target_ids=all_ids, qualification=qualification, proposals=entries,
        semantic_legs=[dict(target=copy.deepcopy(l['target']),
            viewing_pose_odom_xyyaw=transform_pose(registration, l['goal_pose_xyyaw']),
            dwell_s=l.get('dwell_s'), gesture=l.get('gesture'),
            synthetic_door_ids=l.get('crossed_door_ids', [])) for l in legs],
        geometry_validation=copy.deepcopy(validation_report),
        hardware_execution_eligible=False, dispatched=False, dynamics_validated=False,
        unsupported_execution=['synthetic_doors', 'inspection_capture', 'final_viewing_yaw',
                               'inspection_dwell', 'arm_hand_gesture'],
        warnings=['Proposal export only; no controller or IPC was contacted',
                  'Each chunk requires fresh localization and existing compiler/executor review',
                  'Map correspondence does not establish real obstacle clearance'])
    artifact['export_hash'] = _hash(artifact)
    if output_path is not None: _save(output_path, artifact)
    return artifact
