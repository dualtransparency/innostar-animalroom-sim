#!/usr/bin/env python3
"""Pure semantic program compilation and its matching nominal FK preview.

No device, process, ROS, file, clock or network access. Physical execution uses
native relative elbow/finger primitives, never inverses of model qpos values.
"""
import copy
import hashlib
import json
import math

VERSION = '4'
PRECISION_FINAL_POSITION_TOLERANCE_M = .005
NAVIGATION_FINAL_POSITION_TOLERANCE_M = .015
MAX_WAYPOINTS = 256
MAX_SEGMENTS = 256
MAX_PROGRAM_BYTES = 192*1024
MAX_COORDINATE_M = 1e6  # Numerical/resource guard, not a navigation radius.
STEP_KEYS = {'duration_s', 'dx_m', 'dy_m', 'yaw_deg', 'arm_cue',
             'elbow_delta_deg', 'hand_cue', 'finger_raw_delta'}
CUES = ('none', 'left', 'right', 'both')
LIMITS = dict(command_wheel_speed_m_s=.5, measured_wheel_speed_m_s=.6,
    max_translation_path_m=None, max_origin_radius_m=None,
    max_segment_translation_m=1., max_segment_yaw_rad=math.pi/2,
    max_segments=MAX_SEGMENTS, max_nominal_duration_s=3600.,
    precision_final_position_tolerance_m=PRECISION_FINAL_POSITION_TOLERANCE_M,
    navigation_final_position_tolerance_m=NAVIGATION_FINAL_POSITION_TOLERANCE_M,
    min_rpm=2, max_rpm=50, max_elbow_deg=25., max_finger_raw=32.)
REFERENCE_KEYS = {'boot_id', 'odometry_identity', 'odometry_config',
    'base_pose_xyyaw', 'native_arm_positions', 'hands_raw',
    'model_joint_positions', 'native_to_model', 'mapping_sha256',
    'captured_monotonic_s'}
SEGMENT_KEYS = {'index', 'base_type', 'start_pose_xyyaw', 'target_pose_xyyaw',
    'dx_m', 'dy_m', 'yaw_rad', 'duration_s', 'arm_cue', 'elbow_delta_deg',
    'hand_cue', 'finger_raw_delta', 'speed_limit_m_s'}
PROGRAM_KEYS = {'schema_version', 'kind', 'compiler_version', 'source',
    'intent_zh', 'reference', 'segments', 'limits', 'needs_arms', 'needs_hands',
    'nominal_duration_s', 'plan_hash'}


def require(value, reason):
    if not value:
        raise ValueError(reason)


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def vector(value, size):
    return isinstance(value, list) and len(value) == size and all(finite(v) for v in value)


def text(value, maximum=256):
    return isinstance(value, str) and 0 < len(value) <= maximum


def canonical(document):
    return json.dumps(document, sort_keys=True, separators=(',', ':'),
                      ensure_ascii=False, allow_nan=False).encode('utf-8')


def program_hash(program):
    require(isinstance(program, dict), 'Program must be an object')
    return hashlib.sha256(canonical({k: v for k, v in program.items() if k != 'plan_hash'})).hexdigest()


def _source(source):
    require(isinstance(source, dict) and set(source) == {'type', 'id', 'title'}, 'Invalid plan source')
    require(source['type'] in ('preset', 'route', 'waypoints', 'gpt')
            and text(source['id']) and text(source['title']), 'Invalid plan source values')


def _reference(reference):
    recovery = {'local_recovery_policy', 'local_recovery_footprint_m'}
    optional = recovery | {'environment_context'}
    require(isinstance(reference, dict) and REFERENCE_KEYS <= set(reference)
            and set(reference) <= REFERENCE_KEYS | optional, 'Invalid reference fields')
    if recovery & set(reference):
        from route_local_recovery import POLICY
        policy=reference.get('local_recovery_policy')
        require(recovery <= set(reference) and isinstance(policy,dict) and policy == POLICY
                and all(finite(value) for value in policy.values())
                and type(policy.get('version')) is int and type(policy.get('max_steps')) is int,
                'Unknown local recovery policy')
        footprint = reference['local_recovery_footprint_m']
        require(vector(footprint, 2) and all(.3 <= v <= 1.5 for v in footprint),
                'Measured local recovery footprint required')
    require(text(reference['boot_id']) and vector(reference['base_pose_xyyaw'], 3)
            and all(abs(v) <= MAX_COORDINATE_M for v in reference['base_pose_xyyaw'])
            and finite(reference['captured_monotonic_s']) and reference['captured_monotonic_s'] >= 0,
            'Invalid observed base reference')
    identity = reference['odometry_identity']
    require(isinstance(identity, dict) and set(identity) == {'boot_id', 'session_id', 'calibration_id'}
            and all(text(v) for v in identity.values()) and identity['boot_id'] == reference['boot_id'],
            'Invalid odometry identity')
    config = reference['odometry_config']
    require(isinstance(config, dict) and finite(config.get('wheel_perimeter_m'))
            and .1 <= config['wheel_perimeter_m'] <= 2.
            and finite(config.get('driver_chassis_radius_m')) and .05 <= config['driver_chassis_radius_m'] <= .5,
            'Invalid wheel perimeter or command geometry')
    xy = config.get('wheel_xy_m')
    require(isinstance(xy, list) and len(xy) == 4 and all(vector(p, 2) for p in xy)
            and all(.05 <= math.hypot(*p) <= .5 for p in xy), 'Invalid odometry wheel geometry')
    require(config.get('calibration_id') == identity['calibration_id'], 'Calibration identity mismatch')
    if 'environment_context' in reference:
        from motion_environment import validate_context
        validate_context(reference['environment_context'],identity)
    for key in ('native_arm_positions', 'model_joint_positions'):
        require(isinstance(reference[key], dict)
                and all(text(k) and finite(v) for k, v in reference[key].items()), 'Invalid '+key)
    hands = reference['hands_raw']
    require(isinstance(hands, dict) and set(hands) <= {'can0', 'can1'}
            and all(vector(v, 6) and all(0 <= n <= 255 for n in v) for v in hands.values()),
            'Invalid raw hand reference')
    require(text(reference['mapping_sha256']) and len(reference['mapping_sha256']) == 64,
            'Mapping hash required')
    mappings = reference['native_to_model']
    require(isinstance(mappings, dict), 'Native/model mapping required')
    for key, item in mappings.items():
        require(text(key) and isinstance(item, dict) and set(item) == {'joint', 'scale'}
                and text(item['joint']) and finite(item['scale']) and 0 < abs(item['scale']) <= 10.,
                'Invalid native/model relative mapping')


def _cue(row):
    require(row['arm_cue'] in CUES and row['hand_cue'] in CUES, 'Unknown arm/hand cue')
    require(finite(row['elbow_delta_deg']) and 0 <= row['elbow_delta_deg'] <= 25.
            and finite(row['finger_raw_delta']) and -32. <= row['finger_raw_delta'] <= 0.,
            'Elbow/finger cue outside qualified native envelope')
    require(row['arm_cue'] != 'none' or row['elbow_delta_deg'] == 0., 'Amplitude without an arm cue')
    require(row['hand_cue'] != 'none' or row['finger_raw_delta'] == 0., 'Amplitude without a hand cue')


def _world_delta(pose, dx, dy):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [pose[0]+c*dx-s*dy, pose[1]+s*dx+c*dy, pose[2]]


def _body_delta(start, end):
    dx, dy = end[0]-start[0], end[1]-start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c*dx+s*dy, -s*dx+c*dy


def _geometry_radius(reference):
    return sum(math.hypot(*p) for p in reference['odometry_config']['wheel_xy_m'])/4.


def _duration(base_type, distance, angle, requested, reference, elbow, fingers, speed_limit=.05):
    # A nominal timing estimate; actual progress is closed on measured feedback.
    speed = min(speed_limit, (50 if base_type == 'translate' else 4)*reference['odometry_config']['wheel_perimeter_m']/60.)
    travel = distance if base_type == 'translate' else abs(angle)*_geometry_radius(reference)
    if base_type == 'translate' and travel:
        # Symmetric .25 m/s² profile, plus feedback settling/terminal crawl.
        peak = min(speed, math.sqrt(travel*.25))
        motion_time = travel/peak+peak/.25+2.
    else:
        motion_time = travel/speed+2. if travel else 0.
    return max(3., requested, motion_time,
               math.pi*math.radians(elbow)/.50, math.pi*abs(fingers)/32.)


def compile_proposal(proposal, reference):
    required={'schema_version', 'kind', 'source', 'motion'}
    require(isinstance(proposal, dict) and required <= set(proposal) <= required | {'environment_context'}
            and type(proposal['schema_version']) is int and proposal['schema_version'] == 1
            and proposal['kind'] == 'motion_proposal', 'Unsupported motion proposal')
    _source(proposal['source']); _reference(reference)
    require('local_recovery_policy' not in reference or proposal['source']['type'] in ('route','waypoints'),
            'Local recovery requires a route source')
    reference = copy.deepcopy(reference)
    if 'environment_context' in proposal:
        from motion_environment import validate_context
        context=validate_context(proposal['environment_context'],reference['odometry_identity'])
        require('environment_context' not in reference or reference['environment_context']==context,
                'Execution environment differs from captured reference')
        reference['environment_context']=context
    segments, pose = [], list(reference['base_pose_xyyaw'])
    origin = pose[:]

    def add(base_type, target, requested=3., arm='none', elbow=0., hand='none', fingers=0., speed_limit=.05):
        nonlocal pose
        require(len(segments) < MAX_SEGMENTS, 'Program resource limit: more than 256 segments; split into tasks')
        dx, dy = _body_delta(pose, target)
        yaw = target[2]-pose[2]
        if base_type != 'translate': dx, dy = 0., 0.
        cap = speed_limit if base_type == 'translate' else .05 if base_type == 'rotate' else 0.
        duration = _duration(base_type, math.hypot(dx, dy), yaw, requested, reference, elbow, fingers, cap)
        segments.append(dict(index=len(segments), base_type=base_type,
            start_pose_xyyaw=list(pose), target_pose_xyyaw=list(target), dx_m=dx, dy_m=dy,
            yaw_rad=yaw, duration_s=duration, arm_cue=arm, elbow_delta_deg=float(elbow),
            hand_cue=hand, finger_raw_delta=float(fingers), speed_limit_m_s=float(cap)))
        pose = list(target)

    def turn_to(target_yaw, requested=3., arm='none', elbow=0., hand='none', fingers=0.):
        delta = target_yaw-pose[2]
        count = max(1, math.ceil(abs(delta)/(math.pi/2)-1e-10))
        start_yaw = pose[2]
        for i in range(count):
            target = [pose[0], pose[1], start_yaw+delta*(i+1)/count]
            add('rotate', target, requested/count, arm, elbow, hand, fingers)

    motion = proposal['motion']
    require(isinstance(motion, dict), 'Motion must be an object')
    if motion.get('type') == 'semantic_steps':
        require(set(motion) == {'type', 'steps'} and isinstance(motion['steps'], list)
                and 1 <= len(motion['steps']) <= 4, 'One to four semantic steps are required')
        for row in motion['steps']:
            require(isinstance(row, dict) and set(row) == STEP_KEYS, 'Invalid semantic step fields')
            _cue(row)
            require(all(finite(row[k]) for k in ('duration_s', 'dx_m', 'dy_m', 'yaw_deg'))
                    and 3. <= row['duration_s'] <= 12. and math.hypot(row['dx_m'], row['dy_m']) <= .30+1e-10
                    and abs(row['yaw_deg']) <= 15., 'Semantic step exceeds preview envelope')
            target = _world_delta(pose, row['dx_m'], row['dy_m'])
            target[2] += math.radians(row['yaw_deg'])
            cues = dict(arm=row['arm_cue'], elbow=row['elbow_delta_deg'],
                        hand=row['hand_cue'], fingers=row['finger_raw_delta'])
            translating = math.hypot(row['dx_m'], row['dy_m']) > 1e-9
            turning = abs(row['yaw_deg']) > 1e-9
            if translating and turning:
                # Preserve the endpoint while explicitly previewing a sequential
                # turn and translation, never an unverified mixed Twist.
                turn_to(target[2])
                add('translate', target, row['duration_s'], **cues)
            elif turning:
                turn_to(target[2], row['duration_s'], **cues)
            else:
                add('translate' if translating else 'hold', target, row['duration_s'], **cues)
    elif motion.get('type') == 'waypoints':
        required = {'type', 'points_xy_m', 'heading_policy', 'speed_m_s',
                    'reference_odom_identity', 'reference_pose_xyyaw'}
        require(required <= set(motion) <= required | {'upper_body_cue'}, 'Invalid waypoint fields')
        upper_cue = motion.get('upper_body_cue', 'none')
        require(upper_cue in ('none', 'gentle_wave'), 'Unknown route upper-body cue')
        require(motion['heading_policy'] == 'face_next_segment'
                and finite(motion['speed_m_s']) and .02 <= motion['speed_m_s'] <= .5,
                'Invalid route heading policy or speed')
        require(motion['reference_odom_identity'] == reference['odometry_identity']
                and vector(motion['reference_pose_xyyaw'], 3), 'Route odometry reference changed')
        old = motion['reference_pose_xyyaw']
        require(math.hypot(old[0]-pose[0], old[1]-pose[1]) <= .01
                and abs(math.remainder(old[2]-pose[2], 2*math.pi)) <= .02,
                'Route origin moved; select or draw the route again')
        points = motion['points_xy_m']
        require(isinstance(points, list) and 1 <= len(points) <= MAX_WAYPOINTS
                and all(vector(p, 2) for p in points), 'Route needs one to 256 finite XY points')
        # Bound geometry before allocating subdivisions (including huge finite input).
        require(all(all(abs(v) <= MAX_COORDINATE_M for v in p) for p in points),
                'Waypoint coordinate exceeds numerical range')
        translation_index = 0
        for point in points:
            dx, dy = point[0]-pose[0], point[1]-pose[1]
            length = math.hypot(dx, dy)
            if length < 1e-8: continue
            require(length >= .015, 'Waypoint segments shorter than 1.5 cm are not executable')
            heading = math.atan2(dy, dx)
            delta = math.remainder(heading-pose[2], 2*math.pi)
            if abs(delta) >= math.radians(2.):
                turn_to(pose[2]+delta)
            # Tiny heading differences are normal after a completed patrol.
            # Retain heading and use the verified holonomic translation path;
            # the target XY is unchanged and no sub-resolution yaw is commanded.
            start = pose[:]
            count = math.ceil(length/1.-1e-10)
            require(count <= MAX_SEGMENTS-len(segments),
                    'Program resource limit: more than 256 segments; split into tasks')
            for i in range(count):
                target = [start[0]+dx*(i+1)/count, start[1]+dy*(i+1)/count, pose[2]]
                side = ('left', 'right')[translation_index % 2]
                cue = dict(arm=side, elbow=25., hand=side, fingers=-32.) if upper_cue == 'gentle_wave' else {}
                add('translate', target, speed_limit=motion['speed_m_s'], **cue)
                translation_index += 1
    else:
        raise ValueError('Unsupported motion kind')
    require(segments, 'The plan has no motion or gesture')
    needs_hands = any(s['hand_cue'] != 'none' and s['finger_raw_delta'] != 0 for s in segments)
    needs_arms = needs_hands or any(s['arm_cue'] != 'none' and s['elbow_delta_deg'] != 0 for s in segments)
    program = dict(schema_version=1, kind='compiled_motion_program', compiler_version=VERSION,
        source=copy.deepcopy(proposal['source']), intent_zh=proposal['source']['title'],
        reference=reference, segments=segments, limits=dict(LIMITS), needs_arms=needs_arms,
        needs_hands=needs_hands, nominal_duration_s=sum(s['duration_s'] for s in segments))
    program['plan_hash'] = program_hash(program)
    return validate_program(program)


def validate_program(program):
    require(isinstance(program, dict) and set(program) == PROGRAM_KEYS
            and type(program['schema_version']) is int and program['schema_version'] == 1
            and program['kind'] == 'compiled_motion_program' and program['compiler_version'] == VERSION,
            'Unsupported compiled program')
    require(len(canonical(program)) <= MAX_PROGRAM_BYTES, 'Compiled program exceeds 192 KiB')
    _source(program['source']); _reference(program['reference'])
    require('local_recovery_policy' not in program['reference'] or program['source']['type'] in ('route','waypoints'),
            'Local recovery requires a route source')
    require(text(program['intent_zh']) and program['limits'] == LIMITS, 'Unknown program limits')
    require(program['plan_hash'] == program_hash(program), 'Program hash mismatch')
    rows = program['segments']
    require(isinstance(rows, list) and 1 <= len(rows) <= MAX_SEGMENTS, 'Program segment count exceeds 256')
    origin = program['reference']['base_pose_xyyaw']
    previous, path, duration = origin, 0., 0.
    for index, row in enumerate(rows):
        require(isinstance(row, dict) and set(row) == SEGMENT_KEYS
                and type(row['index']) is int and row['index'] == index
                and row['base_type'] in ('translate', 'rotate', 'hold'), 'Invalid program segment')
        _cue(row)
        require(vector(row['start_pose_xyyaw'], 3) and vector(row['target_pose_xyyaw'], 3)
                and all(abs(a-b) <= 1e-9 for a,b in zip(previous, row['start_pose_xyyaw'])),
                'Program segment poses are discontinuous')
        require(all(finite(row[k]) for k in ('dx_m', 'dy_m', 'yaw_rad', 'duration_s'))
                and 3 <= row['duration_s'] <= 52., 'Invalid segment timing or displacement')
        start, target = row['start_pose_xyyaw'], row['target_pose_xyyaw']
        dx, dy = _body_delta(start, target)
        require(abs(dx-row['dx_m']) <= 1e-8 and abs(dy-row['dy_m']) <= 1e-8
                and abs(target[2]-start[2]-row['yaw_rad']) <= 1e-8, 'Segment displacement disagrees with target')
        distance, yaw = math.hypot(dx,dy), abs(row['yaw_rad'])
        require(distance <= 1.+1e-9 and yaw <= math.pi/2+1e-9, 'Segment exceeds distance/angle limit')
        cap=row['speed_limit_m_s']
        require(finite(cap) and ((row['base_type']=='translate' and .02 <= cap <= .5)
                or (row['base_type']=='rotate' and cap==.05)
                or (row['base_type']=='hold' and cap==0.)), 'Invalid segment speed limit')
        require((row['base_type']=='translate' and distance >= .015 and yaw <= 1e-9)
                or (row['base_type']=='rotate' and distance <= 1e-9 and yaw >= math.radians(2.)-1e-9)
                or (row['base_type']=='hold' and distance <= 1e-9 and yaw <= 1e-9), 'Invalid separated base primitive')
        require(all(abs(v) <= MAX_COORDINATE_M for v in target), 'Target coordinate exceeds numerical range')
        require(math.pi*math.radians(row['elbow_delta_deg'])/row['duration_s'] <= .50+1e-9
                and math.pi*abs(row['finger_raw_delta'])/row['duration_s'] <= 32.+1e-9,
                'Native limb sampler exceeds qualified rates')
        path += distance; duration += row['duration_s']; previous=target
    require(duration <= LIMITS['max_nominal_duration_s']+1e-9, 'Program exceeds one-hour nominal task budget; split into tasks')
    require(finite(program['nominal_duration_s']) and abs(duration-program['nominal_duration_s']) < 1e-8,
            'Program duration mismatch')
    hands = any(s['hand_cue'] != 'none' and s['finger_raw_delta'] != 0 for s in rows)
    arms = hands or any(s['arm_cue'] != 'none' and s['elbow_delta_deg'] != 0 for s in rows)
    require(type(program['needs_arms']) is bool and type(program['needs_hands']) is bool
            and program['needs_arms'] == arms and program['needs_hands'] == hands, 'Actuator requirements mismatch')
    if 'environment_context' in program['reference']:
        from motion_environment import require_program
        require_program(program['reference']['environment_context'],rows)
    return copy.deepcopy(program)


def active_joints(program):
    return tuple(key for side,key in (('left','can0:4'),('right','can1:4'))
                 if any(s['arm_cue'] in (side,'both') and s['elbow_delta_deg'] > 0
                        for s in program['segments']))


def sample_segment(program, index, elapsed_s):
    require(type(index) is int and 0 <= index < len(program['segments']) and finite(elapsed_s),
            'Invalid segment sample')
    row=program['segments'][index]; duration=row['duration_s']
    u=min(1.,max(0.,elapsed_s/duration))
    blend=math.sin(math.pi*u)**2 if 0 < u < 1 else 0.
    rate=math.pi*math.sin(2*math.pi*u)/duration if 0 < u < 1 else 0.
    p=u*u*u*(10.+u*(-15.+6.*u)); v=30.*u*u*(1.-u)**2/duration
    arms,velocities,hands={},{},{}
    for side,bus in (('left','can0'),('right','can1')):
        amplitude=math.radians(row['elbow_delta_deg']) if row['arm_cue'] in (side,'both') else 0.
        arms[bus+':4'],velocities[bus+':4']=amplitude*blend,amplitude*rate
        finger=row['finger_raw_delta']*blend if row['hand_cue'] in (side,'both') else 0.
        hands[bus]=[0.,0.]+[finger]*4
    displacement=[row['dx_m']*p,row['dy_m']*p,row['yaw_rad']*p]
    return dict(arm_delta_rad=arms,arm_velocity_rad_s=velocities,hand_delta_raw=hands,
                base_displacement_m=displacement,
                base_velocity=[row['dx_m']*v,row['dy_m']*v,row['yaw_rad']*v],
                done=elapsed_s >= duration,phase='done' if elapsed_s>=duration else 'running')


def preview_program(program, elapsed_s):
    require(finite(elapsed_s) and elapsed_s >= 0, 'Invalid preview elapsed time')
    rows=program['segments']; t=elapsed_s; index=0
    for index,row in enumerate(rows):
        if t < row['duration_s'] or index == len(rows)-1: break
        t-=row['duration_s']
    row=rows[index]; sample=sample_segment(program,index,t)
    ref=program['reference']; joints=copy.deepcopy(ref['model_joint_positions'])
    deltas=dict(sample['arm_delta_rad'])
    for bus,values in sample['hand_delta_raw'].items():
        deltas.update({f'{bus}:hand:{i}':value for i,value in enumerate(values)})
    warnings=[]
    for key,delta in deltas.items():
        if not delta: continue
        mapping=ref['native_to_model'].get(key)
        if mapping is None or mapping['joint'] not in joints:
            warnings.append('Missing observed model mapping: '+key); continue
        joints[mapping['joint']]+=mapping['scale']*delta
    start=row['start_pose_xyyaw']; dx,dy,yaw=sample['base_displacement_m']
    pose=_world_delta(start,dx,dy);pose[2]+=yaw
    return dict(joints=joints,base_pose=dict(xyz=[pose[0],pose[1],0.],
                quaternion_wxyz=[math.cos(pose[2]/2),0.,0.,math.sin(pose[2]/2)]),
                segment_index=index,complete=elapsed_s>=program['nominal_duration_s'],
                preview_warnings=warnings,preview_only=True,collision_checked=False)
