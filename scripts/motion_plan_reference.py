#!/usr/bin/env python3
"""Read-only preparation/reference checks for native semantic motion programs.

Reads existing telemetry/configuration JSON only. A successful check is not a
stop proof, collision check or motor enable: the execution supervisor and native
workers still perform their independent live preflights after authorization.
"""
import copy
import hashlib
import json
import math
from pathlib import Path

import digital_twin_state as twin
import motion_program
import social_session as ipc
from arm_semantic_trial import ELBOW_NATIVE_LIMITS
from social_program_timeline import baseline_region_valid, baseline_region_errors, baseline_region_warnings
from wheel_odometry import load_config as load_odometry_config
from whole_robot_mapping import convert_position

DEFAULT_TELEMETRY, DEFAULT_MAPPING = twin.DEFAULT_TELEMETRY, twin.DEFAULT_MAPPING
SIDES = {'can0': 'left', 'can1': 'right'}
HAND_IDS = {'can0': 0x28, 'can1': 0x27}
ARM_KEYS = {f'{bus}:{motor}' for bus in SIDES for motor in range(1, 8)}
WHEEL_FRESH_S, ARM_FRESH_S, HAND_POSITION_FRESH_S = .25, .25, .2
# The collector publishes/query-polls at roughly 10 Hz. The .25 s admission
# window is for cached preparation only; arm workers independently requery and
# preserve their .15 s feedback and .12 s scheduling guards before every write.
# The read-only collector polls O6 health once per second. This cache admission
# bound is not the execution bound: HandWire actively queries and still requires
# temperature/fault samples <= .5 s (and positions <= .2 s) before every write.
HAND_HEALTH_FRESH_S = 1.25


def require(condition, message):
    if not condition:
        raise ValueError(message)


def recent(stamp_ns, now, limit, header_ns=None):
    return (twin.number(stamp_ns) and 0 <= now-stamp_ns/1e9 <= limit
            and (header_ns is None or stamp_ns <= header_ns))


def _upper_valid(upper, boot, now):
    return (isinstance(upper, dict) and type(upper.get('schema_version')) is int
            and upper['schema_version'] == 1 and upper.get('kind') == 'upper_body'
            and upper.get('online') is True and upper.get('boot_id') == boot
            and upper.get('timestamp_source') == 'host_receive'
            and upper.get('physical_mapping') == SIDES
            and recent(twin.timestamp_ns(upper), now, WHEEL_FRESH_S))


def _arm_item(upper, bus, motor, now):
    side = SIDES[bus]
    item = upper.get('arms', {}).get(side, {}).get(str(motor), {})
    joint = upper.get('joints', {}).get(f'openarm_{side}_joint{motor}', {})
    require(isinstance(item, dict) and isinstance(joint, dict) and item.get('bus') == bus
            and item.get('valid') is True and joint.get('valid') is True,
            f'Missing/invalid native arm feedback {bus}:{motor}')
    header = twin.timestamp_ns(upper)
    require(recent(item.get('monotonic_ns'), now, ARM_FRESH_S, header)
            and recent(joint.get('monotonic_ns'), now, ARM_FRESH_S, header)
            and item.get('monotonic_ns') == joint.get('monotonic_ns'),
            f'Stale/inconsistent native arm sample {bus}:{motor}')
    require(twin.number(item.get('position_rad')) and twin.number(joint.get('position_rad'))
            and item['position_rad'] == joint['position_rad']
            and joint.get('source') == 'motor_feedback', f'Arm source mismatch {bus}:{motor}')
    return item


def _hand_fields(upper, bus, now, *, health):
    item = upper.get('hands', {}).get(SIDES[bus], {})
    require(isinstance(item, dict) and item.get('valid') is True and item.get('bus') == bus
            and item.get('can_id') == HAND_IDS[bus], f'Missing/invalid O6 identity {bus}')
    fields = item.get('fields', {})
    require(isinstance(fields, dict), f'Missing O6 fields {bus}')
    names = ('position_raw', 'temperature_raw', 'fault_raw') if health else ('position_raw',)
    for name in names:
        value = fields.get(name, {})
        values = value.get('values') if isinstance(value, dict) else None
        limit = HAND_POSITION_FRESH_S if name == 'position_raw' else HAND_HEALTH_FRESH_S
        require(twin.vector(values, 6) and all(type(v) is int and 0 <= v <= 255 for v in values)
                and recent(value.get('monotonic_ns'), now, limit, twin.timestamp_ns(upper)),
                f'Missing/stale/invalid O6 {bus}/{name}')
    if health:
        require(not any(fields['fault_raw']['values']), f'O6 fault {bus}')
        require(max(fields['temperature_raw']['values']) < 45, f'O6 temperature {bus}')
    return fields


def _wheel(snapshot, now):
    modality = snapshot['modalities']['wheel_odometry']
    wheel = modality['data']
    require(snapshot['base_pose']['valid'] is True and modality['valid'] is True
            and type(wheel.get('schema_version')) is int and wheel['schema_version'] == 1
            and wheel.get('kind') == 'wheel_odometry', 'Fresh wheel odometry base pose required')
    stamp = twin.timestamp_ns(wheel)
    require(recent(stamp, now, WHEEL_FRESH_S), 'Wheel publication timestamp stale/inconsistent')
    feedback = wheel.get('feedback', {})
    times, sample = feedback.get('source_times_s'), wheel.get('sample_time_s')
    require(twin.vector(times, 8) and all(recent(t*1e9, now, WHEEL_FRESH_S, stamp) for t in times)
            and twin.number(sample) and abs(sample-min(times[:4])) <= 1e-6
            and twin.number(feedback.get('sample_time_s'))
            and abs(sample-feedback['sample_time_s']) <= 1e-6,
            'Wheel source sample timestamps disagree or are stale')
    config = load_odometry_config()
    require(wheel.get('config') == config and wheel.get('calibration_id') == config.get('calibration_id'),
            'Wheel feedback configuration differs from current disk configuration')
    require(max(times)-min(times) <= config['max_skew_s'], 'Wheel source timestamp skew exceeded')
    require(twin.vector(feedback.get('wheel_rpm'), 4) and twin.vector(feedback.get('steering_rad'), 4),
            'Wheel RPM or steering feedback missing')
    faults = feedback.get('fault_codes', {})
    require(isinstance(faults, dict) and all(type(faults.get(k)) is int and faults[k] == 0 for k in ('front', 'rear'))
            and isinstance(faults.get('steering'), list) and len(faults['steering']) == 4
            and all(type(v) is int and v == 0 for v in faults['steering']), 'Wheel drive/steering fault status')
    ages = feedback.get('fault_age_s')
    header_age = now-stamp/1e9
    require(twin.vector(ages, 2) and all(0 <= a and a+header_age <= WHEEL_FRESH_S for a in ages),
            'Wheel fault feedback stale or missing')
    require(all(twin.number(wheel.get(k)) for k in ('vx_m_s','vy_m_s','wz_rad_s')),
            'Measured wheel body velocity missing')
    return wheel


def _capture(telemetry_dir, mapping_path, now):
    require(now is None or twin.number(now) and now >= 0, 'Finite monotonic seconds required')
    snapshot = twin.read_snapshot(telemetry_dir, mapping_path, boot_id=ipc.BOOT,
                                  now_ns=None if now is None else now*1e9)
    now = snapshot['captured_monotonic_ns']/1e9
    mapping = json.loads(Path(mapping_path).read_text())
    digest = hashlib.sha256(json.dumps(mapping, sort_keys=True, allow_nan=False).encode()).hexdigest()
    require(snapshot['mapping_sha256'] == digest, 'Mapping changed during reference capture')
    wheel = _wheel(snapshot, now)
    upper = snapshot['modalities']['upper_body']['data']
    native, hands = {}, {}
    if _upper_valid(upper, ipc.BOOT, now):
        for bus in SIDES:
            for motor in range(1, 8):
                try:
                    native[f'{bus}:{motor}'] = _arm_item(upper, bus, motor, now)['position_rad']
                except (ValueError, TypeError, KeyError, AttributeError):
                    pass  # Base-only programs may lack upper-body feedback.
            try:
                hands[bus] = list(_hand_fields(upper, bus, now, health=False)['position_raw']['values'])
            except (ValueError, TypeError, KeyError, AttributeError):
                pass
    model = copy.deepcopy(snapshot['joint_positions_rad_m'])
    native_to_model = {}
    for entry in mapping.get('joints', []):
        source, name = entry.get('feedback', {}), entry.get('model_joint')
        if (entry.get('preview_enabled') is not True or entry.get('identity_and_unit_verified') is not True
                or name not in model or entry.get('model_unit') != 'rad'):
            continue
        bus = source.get('bus')
        if bus not in SIDES or source.get('side') != SIDES[bus]:
            continue
        key = None
        if source.get('kind') == 'arm' and entry.get('source_unit') == 'rad' and type(source.get('motor_id')) is int:
            key = f"{bus}:{source['motor_id']}"
            if key not in native:
                continue
        elif source.get('kind') == 'hand_raw' and entry.get('source_unit') == 'raw' and type(source.get('channel')) is int:
            channel = source['channel']
            if bus not in hands or not 0 <= channel < 6 or source.get('can_id') != HAND_IDS[bus]:
                continue
            key = f'{bus}:hand:{channel}'
        if key is None:
            continue
        try:
            scale = convert_position(entry, 1)-convert_position(entry, 0)
            require(twin.number(scale) and 0 < abs(scale) <= 10., 'Invalid relative mapping scale')
            require(key not in native_to_model, 'Duplicate native/model mapping')
        except (ValueError, KeyError, TypeError):
            # A duplicate source mapping is ambiguous, not an alternate source.
            if key in native_to_model:
                raise ValueError('Duplicate native/model mapping: '+key)
            continue
        native_to_model[key] = dict(joint=name, scale=scale)
    result = dict(boot_id=ipc.BOOT, odometry_identity=twin.identity(wheel),
                  odometry_config=copy.deepcopy(wheel['config']),
                  base_pose_xyyaw=[wheel['x_m'],wheel['y_m'],wheel['yaw_rad']],
                  native_arm_positions=native, hands_raw=hands, model_joint_positions=model,
                  native_to_model=native_to_model, mapping_sha256=digest,captured_monotonic_s=now)
    require(set(result) == motion_program.REFERENCE_KEYS, 'Reference schema mismatch')
    return result, snapshot


def capture_reference(telemetry_dir=DEFAULT_TELEMETRY, mapping_path=DEFAULT_MAPPING, now=None):
    """Capture existing file feedback; ``now`` is optional monotonic seconds."""
    return _capture(telemetry_dir, mapping_path, now)[0]


def _blockers(program, reference, snapshot):
    result = []
    def check(code, condition, message):
        if not condition:
            result.append(dict(code=code,message=message))
    upper, wheel = snapshot['modalities']['upper_body']['data'], snapshot['modalities']['wheel_odometry']['data']
    now = reference['captured_monotonic_s']
    check('reference_time', program['reference']['captured_monotonic_s'] <= now,
          '冻结预览的单调时钟不能晚于当前实测时间。')
    check('base_moving', max(abs(v) for v in wheel['feedback']['wheel_rpm']) <= .3
          and math.hypot(wheel['vx_m_s'],wheel['vy_m_s']) <= .005 and abs(wheel['wz_rad_s']) <= .02,
          '底盘反馈仍在运动；本检查不替代执行器独立停车确认。')
    native = reference['native_arm_positions']
    required = set()
    if program['needs_arms']:
        original_native = program['reference']['native_arm_positions']
        check('compiled_arm_reference', set(original_native) == ARM_KEYS and baseline_region_valid(original_native),
              '编译起始姿态需核对：'+'；'.join(baseline_region_errors(original_native)))
        check('upper_source', _upper_valid(upper, reference['boot_id'], now), '双臂数据源身份、时钟或实时性不符合要求。')
        check('arm_pose', set(native) == ARM_KEYS and baseline_region_valid(native),
              '实时起始姿态需核对：'+'；'.join(baseline_region_errors(native)))
        required.update(ARM_KEYS)
        for bus,side in SIDES.items():
            for motor in range(1,8):
                key = f'{bus}:{motor}'
                try:
                    item = _arm_item(upper,bus,motor,now)
                    require(type(item.get('status_nibble')) is int and item['status_nibble'] == 0,
                            '关节须处于失能且无故障状态')
                    values = ('velocity_rad_s','reported_torque_Nm','mos_temperature_C','rotor_temperature_C')
                    require(all(twin.number(item.get(k)) for k in values), '关节健康数值缺失')
                    require(abs(item['velocity_rad_s']) <= .05, '关节尚未静止')
                    require(max(item['mos_temperature_C'],item['rotor_temperature_C']) < 50, '关节温度达到上限')
                    active = key in motion_program.active_joints(program)
                    torque_limit = 3. if active else 2.5 if motor == 4 else 2. if motor in (1,2) else .60
                    require(abs(item['reported_torque_Nm']) <= torque_limit, '关节力矩反馈超过原控制器监视范围')
                    parameters = item.get('parameters', {})
                    scale = (12.5,45.,54.) if motor < 3 else (12.5,10.,28.) if motor < 5 else (12.5,30.,10.)
                    require(type(parameters.get('control_mode')) is int and parameters['control_mode'] == 1 and
                            tuple(parameters.get(k) for k in ('pmax','vmax','tmax')) == scale, '关节MIT模式或编码范围不符')
                except (ValueError,TypeError,KeyError,AttributeError) as exc:
                    result.append(dict(code='arm_health',message=key+': '+str(exc)))
        for key in motion_program.active_joints(program):
            side = SIDES[key.split(':')[0]]
            maximum = max(s['elbow_delta_deg'] for s in program['segments'] if s['arm_cue'] in (side,'both'))
            for label, positions in (('编译', original_native), ('实时', native)):
                q = positions.get(key)
                lower = q if twin.number(q) and key == 'can0:4' and -math.radians(1) < q < 0 else ELBOW_NATIVE_LIMITS[0]
                check('native_elbow_limit', twin.number(q) and lower <= q and q+math.radians(maximum) <= ELBOW_NATIVE_LIMITS[1],
                      key+f': {label}起始位置加计划屈肘幅度超出原生关节范围。')
    if program['needs_hands']:
        check('compiled_hand_reference', set(program['reference']['hands_raw']) == set(SIDES),
              '编译时必须保存双手各6通道的原始位置。')
        for bus,side in SIDES.items():
            required.update(f'{bus}:hand:{i}' for i in range(6))
            try:
                fields = _hand_fields(upper,bus,now,health=True)
                amount = max((-s['finger_raw_delta'] for s in program['segments'] if s['hand_cue'] in (side,'both')),default=0.)
                require(all(v >= amount for v in fields['position_raw']['values'][2:]), '手指原始位置余量不足，禁止裁剪目标')
            except (ValueError,TypeError,KeyError,AttributeError) as exc:
                result.append(dict(code='hand_health',message=bus+': '+str(exc)))
    for key in sorted(required):
        for label, item in (('current',reference),('compiled',program['reference'])):
            mapping = item['native_to_model'].get(key)
            check('model_mapping', isinstance(mapping,dict) and mapping.get('joint') in item['model_joint_positions'],
                  f'{label} 模型缺少有效的 {key} 映射或实测姿态。')
    return result


def program_warnings(program, telemetry_dir=DEFAULT_TELEMETRY, mapping_path=DEFAULT_MAPPING, now=None):
    """Read-only advisory posture findings; hard failures stay in blockers.

    This does not rebase the plan or permit a changed reference at execution.
    """
    try:
        program = motion_program.validate_program(program)
        if not program['needs_arms']:
            return []
        current, _ = _capture(telemetry_dir, mapping_path, now)
        messages = baseline_region_warnings(program['reference']['native_arm_positions'])
        messages += baseline_region_warnings(current['native_arm_positions'])
        return [dict(code='arm_start_advisory', message=message) for message in dict.fromkeys(messages)]
    except (ValueError, TypeError, KeyError, OSError, OverflowError, AttributeError):
        return []  # Invalid/missing reference is a blocker, never downgraded here.


def program_blockers(program, telemetry_dir=DEFAULT_TELEMETRY, mapping_path=DEFAULT_MAPPING, now=None):
    """Return explicit preparation blockers; never repair/rebase a reference."""
    try:
        program = motion_program.validate_program(program)
    except (ValueError,TypeError,KeyError,OverflowError) as exc:
        return [dict(code='invalid_program',message=str(exc))]
    try:
        reference,snapshot = _capture(telemetry_dir,mapping_path,now)
        return _blockers(program,reference,snapshot)
    except (OSError,ValueError,TypeError,KeyError,AttributeError,OverflowError) as exc:
        return [dict(code='reference_unavailable',message=str(exc))]


def validate_start(program, telemetry_dir=DEFAULT_TELEMETRY, mapping_path=DEFAULT_MAPPING, now=None):
    """Revalidate frozen start; any identity, pose or health failure aborts."""
    program = motion_program.validate_program(program)
    current,snapshot = _capture(telemetry_dir,mapping_path,now)
    errors = _blockers(program,current,snapshot)
    require(not errors, 'Start blocked: '+json.dumps(errors,ensure_ascii=False))
    original = program['reference']
    for key in ('boot_id','odometry_identity','odometry_config','mapping_sha256'):
        require(current[key] == original[key], 'Frozen reference changed: '+key)
    x,y,yaw = current['base_pose_xyyaw']; old_x,old_y,old_yaw = original['base_pose_xyyaw']
    require(math.hypot(x-old_x,y-old_y) <= .01 and abs(math.remainder(yaw-old_yaw,2*math.pi)) <= .02,
            'Base moved from frozen preview start; prepare again')
    required = set()
    if program['needs_arms']:
        require(set(original['native_arm_positions']) == ARM_KEYS and
                all(abs(current['native_arm_positions'][k]-original['native_arm_positions'][k]) <= math.radians(2)
                    for k in ARM_KEYS), 'Arm moved from frozen preview start')
        required.update(ARM_KEYS)
    if program['needs_hands']:
        require(set(original['hands_raw']) == set(SIDES) and
                all(max(abs(a-b) for a,b in zip(current['hands_raw'][bus],original['hands_raw'][bus])) <= 2
                    for bus in SIDES), 'Hand moved from frozen preview start')
        required.update(f'{bus}:hand:{i}' for bus in SIDES for i in range(6))
    require(all(current['native_to_model'].get(k) == original['native_to_model'].get(k) for k in required),
            'Required native/model mapping changed from compiled reference')
    return current
