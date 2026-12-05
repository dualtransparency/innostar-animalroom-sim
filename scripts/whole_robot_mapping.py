#!/usr/bin/env python3
"""Prepare named poses from recorded feedback. No ROS, CAN or command output."""
import math


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def recent(stamp, now_ns, timeout_s):
    return (finite_number(stamp) and finite_number(now_ns)
            and 0 <= now_ns - stamp <= timeout_s * 1e9)


def convert_position(entry, value):
    """Same affine convention as the supplied PoseMapper; no silent clamping."""
    if not finite_number(value):
        raise ValueError('non-finite or non-numeric position')
    unit, target = entry['source_unit'], entry['model_unit']
    if unit == target and unit in ('rad', 'm'):
        scale = 1.
    elif (unit, target) == ('deg', 'rad'):
        scale = math.pi / 180
    elif (unit, target) == ('mm', 'm'):
        scale = .001
    elif unit == 'raw':
        scale = entry.get('scale_to_model_unit')
        if not finite_number(scale) or scale <= 0:
            raise ValueError('missing positive raw-to-model scale')
    elif unit == 'encoder_counts' and target == 'rad':
        cpr = entry.get('counts_per_output_revolution')
        if not finite_number(cpr) or cpr <= 0:
            raise ValueError('missing counts_per_output_revolution')
        scale = 2 * math.pi / cpr
    else:
        raise ValueError(f'incompatible position units: {unit} -> {target}')
    sign, zero, ref = entry['sign'], entry['source_reference'], entry['model_reference']
    if isinstance(sign, bool) or sign not in (-1, 1) or not all(map(finite_number, (zero, ref))):
        raise ValueError('invalid sign or reference')
    q = sign * scale * (value - zero) + ref
    if not finite_number(q):
        raise ValueError('non-finite converted position')
    return q


def source_value(snapshot, entry, timeout_s):
    """Validate source at capture time, not at a later offline replay time."""
    now = snapshot['captured_monotonic_ns']
    source = entry['feedback']
    kind = source['kind']
    if kind in ('arm', 'hand_raw'):
        upper = snapshot['upper_body']
        if (not snapshot.get('boot_id') or upper.get('boot_id') != snapshot['boot_id']
                or upper.get('online') is not True
                or not recent(upper.get('monotonic_ns'), now, timeout_s)):
            raise ValueError('upper-body snapshot offline, stale, or from another boot')
        if upper.get('physical_mapping', {}).get(source['bus']) != source['side']:
            raise ValueError('arm CAN identity mismatch')
        if kind == 'arm':
            motor = upper['arms'][source['side']][str(source['motor_id'])]
            item = upper['joints'][source['joint_name']]
            if (motor.get('bus') != source['bus'] or motor.get('valid') is not True
                    or motor.get('status_nibble') not in (0, 1)
                    or item.get('valid') is not True
                    or not recent(motor.get('monotonic_ns'), now, timeout_s)
                    or not recent(item.get('monotonic_ns'), now, timeout_s)):
                raise ValueError('arm feedback invalid, stale, faulted, or wrong bus')
            value = item['position_rad']
        else:
            hand = upper['hands'][source['side']]
            if (hand.get('valid') is not True or hand.get('bus') != source['bus']
                    or hand.get('can_id') != source['can_id']):
                raise ValueError('hand feedback invalid or wrong CAN identity')
            position = hand['fields']['position_raw']
            fault = hand['fields']['fault_raw']
            if (len(position['values']) != 6 or len(fault['values']) != 6
                    or any(fault['values'])
                    or not recent(position.get('monotonic_ns'), now, timeout_s)
                    or not recent(fault.get('monotonic_ns'), now, 2.)):
                raise ValueError('hand feedback stale, faulted, or wrong channel count')
            value = position['values'][source['channel']]
            if not finite_number(value) or not 0 <= value <= 255 or int(value) != value:
                raise ValueError('hand raw position is not an integer byte')
    elif kind in ('ros_array', 'ros_scalar'):
        msg = snapshot['ros_topics'][source['topic']]
        if not recent(msg.get('received_monotonic_ns'), now, timeout_s):
            raise ValueError('ROS message missing or stale at capture time')
        value = msg['data']
        if kind == 'ros_array':
            if not isinstance(value, list) or len(value) != source['expected_length']:
                raise ValueError('unexpected ROS array length')
            value = value[source['index']]
    else:
        raise ValueError('unknown feedback source kind')
    if not finite_number(value):
        raise ValueError('invalid source value')
    return value


def prepare_sample(config, snapshot, allow_candidates=False):
    """Unknown scales remain withheld, even when candidate previews are enabled."""
    entries = config['joints']
    if (len({e['source_name'] for e in entries}) != len(entries)
            or len({e['model_joint'] for e in entries}) != len(entries)):
        raise ValueError('duplicate source or model joint mapping')
    if snapshot.get('kind') != 'whole_robot_recorded_snapshot':
        raise ValueError('expected an explicitly recorded whole-robot snapshot')
    if not finite_number(snapshot.get('captured_monotonic_ns')):
        raise ValueError('invalid capture timestamp')
    sample = {'name': [], 'position': []}
    report = {'recorded_snapshot': True, 'hardware_control_available': False,
              'physical_calibration_complete': False, 'mapped': {}, 'withheld': {},
              'base_pose': 'not_estimated; fixed CAD scene origin',
              'chassis_hardware_freshness': 'unknown; topic receipt is not hardware receipt'}
    for entry in entries:
        name = entry['model_joint']
        if entry.get('preview_enabled') is not True:
            report['withheld'][name] = {'reason': 'mapping_disabled_pending_scale_or_reference',
                                        'pending': entry.get('calibration_pending', [])}
            continue
        if entry.get('calibrated') is not True and not allow_candidates:
            report['withheld'][name] = {'reason': 'physical_calibration_pending'}
            continue
        try:
            value = source_value(snapshot, entry, config['feedback_timeout_seconds'])
            q = convert_position(entry, value)
        except (KeyError, IndexError, TypeError, ValueError) as exc:
            report['withheld'][name] = {'reason': str(exc)}
            continue
        sample['name'].append(entry['source_name'])
        sample['position'].append(value)
        report['mapped'][name] = {'source_value': value, 'model_position': q,
                                  'unit': entry['model_unit'],
                                  'physically_calibrated': entry.get('calibrated') is True}
    report['mapped_count'] = len(sample['name'])
    report['withheld_count'] = len(report['withheld'])
    return sample, report
