#!/usr/bin/env python3
"""Read existing telemetry files into an explicitly provisional whole-robot view.

No device, ROS, network, motor command or service interface is used. This is a
stateless reader: missing/stale data is withheld, never extrapolated or joined
to a previous source session. Source timestamps remain distinct from view time.
"""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import time

from whole_robot_mapping import convert_position, source_value

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_TELEMETRY = Path('/run/svtrobo-telemetry')
DEFAULT_MAPPING = ROOT / 'simulation/config/whole_robot_mapping.json'
SOURCES = ('upper_body', 'wheel_odometry', 'wheel_imu_odometry', 'zed_imu', 'zed', 'zed_depth', 'thermal', 'distance', 'lift')
WHEEL_NAMES = ('front_left', 'front_right', 'rear_left', 'rear_right')
IDENTITY_KEYS = ('boot_id', 'session_id', 'calibration_id')


def number(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def clean_json(value):
    """Retain raw data, but never emit JSON NaN/Infinity from a broken source."""
    if isinstance(value, (int, float)) and not isinstance(value, bool) and not number(value):
        return None, False
    if isinstance(value, dict):
        rows = {k: clean_json(v) for k, v in value.items()}
        return {k: v[0] for k, v in rows.items()}, all(v[1] for v in rows.values())
    if isinstance(value, list):
        rows = [clean_json(v) for v in value]
        return [v[0] for v in rows], all(v[1] for v in rows)
    return value, True


def identity(document):
    return {k: document.get(k) for k in IDENTITY_KEYS}


def timestamp_ns(document):
    ns, seconds = document.get('monotonic_ns'), document.get('monotonic_s')
    if ns is not None and (not number(ns) or ns < 0):
        return None
    if seconds is not None and (not number(seconds) or seconds < 0):
        return None
    if ns is not None and seconds is not None and abs(ns-seconds*1e9) > 1e6:
        return None
    return ns if ns is not None else seconds*1e9 if seconds is not None else None


def age_s(stamp, now_ns):
    return (now_ns-stamp)/1e9 if number(stamp) else None


def fresh(stamp, now_ns, limit=.5):
    age = age_s(stamp, now_ns)
    return age is not None and 0 <= age <= limit


def modality(name, document, boot_id, now_ns):
    if not isinstance(document, dict):
        return dict(valid=False, fresh=False, reason='missing_or_unreadable', age_s=None,
                    source_stamp_ns=None, identity={}, data={})
    data, finite = clean_json(copy.deepcopy(document))
    stamp = timestamp_ns(document)
    is_fresh = fresh(stamp, now_ns)
    reason = 'ok'
    if not finite:
        reason = 'nonfinite_source_data'
    elif document.get('boot_id') != boot_id:
        reason = 'wrong_boot'
    elif not is_fresh:
        reason = 'missing_stale_or_future_source_timestamp'
    elif document.get('online') is not True:
        reason = 'source_offline'
    elif name in ('wheel_odometry', 'wheel_imu_odometry', 'zed_imu') and not all(
            isinstance(document.get(k), str) and document[k] for k in IDENTITY_KEYS):
        reason = 'missing_source_identity'
    elif name in ('wheel_odometry', 'wheel_imu_odometry', 'zed_imu') and not fresh(
            document.get('sample_time_s', -1)*1e9 if number(document.get('sample_time_s')) else None, now_ns):
        reason = 'stale_or_future_sample'
    elif name in ('wheel_odometry', 'wheel_imu_odometry') and document.get('valid') is not True:
        reason = 'source_invalid:'+str(document.get('reason', 'unknown'))
    elif name == 'zed_imu' and document.get('raw_valid') is not True:
        reason = 'raw_imu_invalid'
    elif name == 'lift':
        if document.get('valid') is not True:
            reason = 'source_invalid:'+str(document.get('reason', 'unknown'))
        elif (document.get('kind') != 'lift' or document.get('source_topic') != '/aimotor/position_state'
                or document.get('source_message_type') != 'std_msgs/msg/Float64'
                or document.get('raw_unit') != 'motor_turns'
                or not isinstance(document.get('session_id'), str) or not document['session_id']):
            reason = 'lift_source_identity_or_unit_mismatch'
        elif not fresh(document.get('received_monotonic_ns'), now_ns):
            reason = 'stale_or_future_lift_ros_receipt'
        elif document.get('ros_receive_fresh') is not True or not number(document.get('raw_motor_turns')):
            reason = 'invalid_lift_raw_turns_or_ros_receipt'
        elif (document.get('height_m') is not None or document.get('metres_per_motor_turn') is not None
                or document.get('height_calibrated') is not False):
            reason = 'unsupported_lift_height_calibration_claim'
    return dict(valid=reason == 'ok', fresh=is_fresh, reason=reason,
                age_s=age_s(stamp, now_ns), source_stamp_ns=stamp,
                sample_time_s=data.get('sample_time_s'), identity=identity(data),
                sequence=data.get('sequence'), coverage_complete=data.get('coverage_complete'),
                gap_count=data.get('gap_count'), data=data)


def vector(value, length):
    return isinstance(value, list) and len(value) == length and all(number(v) for v in value)


def dictionary(value):
    return value if isinstance(value, dict) else {}


def build_snapshot(documents, boot_id, now_ns, mapping):
    """Pure function; ``documents`` is keyed by source stem (e.g. upper_body).

    joint_positions_rad_m contains candidate model coordinates, never motor
    targets. Every row has an independent joint_quality entry. No model-unit
    value is invented for uncalibrated lift scale or wheel encoder phase.
    """
    if not isinstance(boot_id, str) or not boot_id or not number(now_ns) or now_ns < 0:
        raise ValueError('Current boot identity and finite monotonic time are required')
    if not isinstance(documents, dict) or not isinstance(mapping, dict):
        raise ValueError('Documents and mapping must be dictionaries')
    entries = mapping.get('joints', [])
    if not isinstance(entries, list) or any(not isinstance(e, dict) or not e.get('model_joint') for e in entries):
        raise ValueError('Invalid joint mapping')
    if len({e['model_joint'] for e in entries}) != len(entries):
        raise ValueError('Duplicate model-joint mapping')
    timeout = mapping.get('feedback_timeout_seconds', .5)
    if not number(timeout) or not 0 < timeout <= 2:
        raise ValueError('Invalid feedback timeout')
    modalities = {name: modality(name, documents.get(name), boot_id, now_ns) for name in SOURCES}
    lift = modalities['lift']
    if not isinstance(documents.get('lift'), dict):
        lift['reason'] = 'lift_file_bridge_missing_height_uncalibrated'
    lift.update(raw_motor_turns=lift['data'].get('raw_motor_turns') if lift['valid'] else None,
                raw_unit='motor_turns', height_m=None, metres_per_motor_turn=None,
                height_calibrated=False, hardware_timestamp_known=False,
                hardware_freshness_verified=False,
                receipt_scope='ROS host reception only; no hardware acquisition timestamp')
    wheel = modalities['wheel_odometry']
    feedback = dictionary(wheel['data'].get('feedback'))
    times = feedback.get('source_times_s', [])
    wheel_feedback_valid = (wheel['valid'] and feedback.get('valid') is True
                           and vector(times, 8) and all(fresh(t*1e9, now_ns, .25) for t in times)
                           and dictionary(wheel['data'].get('config')).get('physical_wheel_order') == ['FL', 'FR', 'RL', 'RR'])
    wheel['hardware_feedback_valid'] = wheel_feedback_valid
    if wheel['valid'] and not wheel_feedback_valid:
        wheel['valid'], wheel['reason'] = False, 'invalid_or_stale_physical_wheel_feedback'
    imu = modalities['zed_imu']
    imu['yaw_valid'] = (imu['valid'] and imu['data'].get('valid') is True
                        and imu['data'].get('bias_ready') is True and number(imu['data'].get('yaw_rad')))
    fusion = modalities['wheel_imu_odometry']
    if fusion['valid']:
        sources = dictionary(fusion['data'].get('source_ids'))
        if (not wheel['valid'] or not imu['yaw_valid'] or
                sources.get('wheel') != wheel['identity'] or sources.get('imu') != imu['identity']):
            fusion['valid'], fusion['reason'] = False, 'fusion_source_invalid_or_identity_mismatch'
    range_source = modalities['distance']
    range_source['channels'] = {}
    for direction in ('front', 'right', 'rear', 'left'):
        item = dictionary(dictionary(range_source['data'].get('sensors')).get(direction))
        valid = (range_source['valid'] and item.get('valid') is True and item.get('status_code') == 0
                 and fresh(item.get('monotonic_ns'), now_ns) and number(item.get('distance_m'))
                 and 0 <= item['distance_m'] <= 4.)
        range_source['channels'][direction] = dict(valid=valid,
            distance_m=item.get('distance_m') if valid else None, address=item.get('address'),
            source_stamp_ns=item.get('monotonic_ns'), reason='ok' if valid else item.get('status', 'unavailable'),
            direction_verified=range_source['data'].get('direction_mapping_verified') is True)
    upper = modalities['upper_body']
    recorded = dict(kind='whole_robot_recorded_snapshot', boot_id=boot_id,
                    captured_monotonic_ns=now_ns, upper_body=upper['data'], ros_topics={})
    positions, quality, withheld = {}, {}, {}
    for entry in entries:
        name = entry['model_joint']
        source = entry.get('feedback', {})
        try:
            if entry.get('preview_enabled') is not True:
                raise ValueError('mapping_disabled_pending_scale_or_reference')
            kind = source.get('kind')
            if kind in ('arm', 'hand_raw'):
                if not upper['valid']:
                    raise ValueError('upper_body:'+upper['reason'])
                value = source_value(recorded, entry, timeout)
                if kind == 'arm':
                    stamp = upper['data']['joints'][source['joint_name']]['monotonic_ns']
                else:
                    stamp = upper['data']['hands'][source['side']]['fields']['position_raw']['monotonic_ns']
                source_name, source_id = 'upper_body', upper['identity']
            elif name in [n+'_steer_joint' for n in WHEEL_NAMES]:
                if not wheel_feedback_valid:
                    raise ValueError('wheel_feedback_missing_invalid_or_stale')
                index = WHEEL_NAMES.index(name[:-len('_steer_joint')])
                angles = feedback.get('steering_rad')
                if not vector(angles, 4):
                    raise ValueError('invalid_steering_angle_vector')
                value, stamp = angles[index], times[index+4]*1e9
                source_name, source_id = 'wheel_odometry.feedback', wheel['identity']
            else:
                raise ValueError('no_verified_file_feedback_adapter')
            q = convert_position(entry, value)
            positions[name] = q
            quality[name] = dict(calibrated=entry.get('calibrated') is True,
                candidate=entry.get('calibrated') is not True, unit=entry['model_unit'],
                source=source_name, source_value=value, source_stamp_ns=stamp,
                age_s=age_s(stamp, now_ns), identity=source_id,
                calibration_pending=entry.get('calibration_pending', []))
        except (ValueError, KeyError, TypeError, IndexError, AttributeError) as exc:
            withheld[name] = dict(reason=str(exc), calibration_pending=entry.get('calibration_pending', []))
    velocities = {}
    if wheel_feedback_valid and vector(feedback.get('wheel_rpm'), 4):
        velocities = {name+'_wheel_joint': rpm*2*math.pi/60
                      for name, rpm in zip(WHEEL_NAMES, feedback['wheel_rpm'])}
    pose = dict(valid=False, xyz=None, quaternion_wxyz=None, source='wheel_odometry',
                source_stamp_ns=None, identity=wheel['identity'], frame='odom', child_frame='base_link',
                world_localized=False, estimate_is_ground_truth=False,
                coverage_complete=wheel['data'].get('coverage_complete') is True,
                gap_count=wheel['data'].get('gap_count'), reason=wheel['reason'])
    if wheel['valid'] and all(number(wheel['data'].get(k)) for k in ('x_m', 'y_m', 'yaw_rad')):
        x, y, yaw = (wheel['data'][k] for k in ('x_m', 'y_m', 'yaw_rad'))
        pose.update(valid=True, xyz=[x, y, 0.], quaternion_wxyz=[math.cos(yaw/2), 0., 0., math.sin(yaw/2)],
                    yaw_rad=yaw, source_stamp_ns=wheel['data']['sample_time_s']*1e9,
                    frame=dictionary(wheel['data'].get('config')).get('frame_id', 'odom'),
                    reason='local_planar_estimate', height_and_tilt_measured=False)
    elif wheel['valid']:
        pose['reason'] = 'missing_finite_planar_pose'
    camera = modalities['zed']
    image_refs = {}
    for eye in ('left', 'right'):
        item = dictionary(dictionary(camera['data'].get('images')).get(eye))
        image_refs[eye] = dict(valid=camera['valid'] and isinstance(item.get('path'), str)
                               and isinstance(item.get('sha256'), str) and len(item['sha256']) == 64,
                               path=item.get('path'), sha256=item.get('sha256'),
                               source_stamp_ns=camera['source_stamp_ns'],
                               content_verified=False, note='Verify hash at image read: publisher reuses alternating paths.')
    thermal = modalities['thermal']
    item = dictionary(thermal['data'].get('image'))
    image_refs['thermal'] = dict(valid=thermal['valid'] and isinstance(item.get('path'), str)
                                and isinstance(item.get('sha256'), str) and len(item['sha256']) == 64,
                                path=item.get('path'), sha256=item.get('sha256'),
                                source_stamp_ns=thermal['source_stamp_ns'], content_verified=False,
                                note='Thermal display image; temperatures come from explicit device telemetry, not image colors.')
    depth = modalities['zed_depth']
    depth_data = depth['data']
    depth_ok = (depth['valid'] and depth_data.get('available') is True
                and depth_data.get('kind') == 'zed_depth' and depth_data.get('unit') == 'm'
                and depth_data.get('method') == 'opencv_sgbm_cpu')
    for key, field in (('depth', 'image'), ('depth_left', 'left_image')):
        item = dictionary(depth_data.get(field))
        image_refs[key] = dict(valid=depth_ok and isinstance(item.get('path'), str)
            and isinstance(item.get('sha256'), str) and len(item['sha256']) == 64,
            path=item.get('path'), sha256=item.get('sha256'),
            source_stamp_ns=depth['source_stamp_ns'], content_verified=False,
            note='Matched CPU stereo depth and rectified left image; verify both hashes before presenting as a pair.')
    result = dict(schema_version=1, kind='digital_twin_snapshot', read_only=True,
        hardware_control_available=False, captured_monotonic_ns=now_ns, boot_id=boot_id,
        mapping_sha256=hashlib.sha256(json.dumps(mapping, sort_keys=True, allow_nan=False).encode()).hexdigest(),
        joint_positions_rad_m=positions, joint_velocities_rad_s=velocities, joint_quality=quality,
        withheld_joints=withheld, modalities=modalities, base_pose=pose, image_refs=image_refs,
        physical_calibration_complete=False, temporally_synchronized=False,
        quality=dict(mapped_count=len(positions), withheld_count=len(withheld),
                     calibrated_count=sum(q['calibrated'] for q in quality.values()),
                     invalid_modalities=[n for n, m in modalities.items() if not m['valid']],
                     known_mapping_conflicts=copy.deepcopy(mapping.get('known_conflicts', []))),
        limitations=['Candidate joint signs, zeros and O6 angular scale are not physical calibration.',
                     'Local odometry is not global position; gaps and source identities are preserved.',
                     'Wheel angular velocity is measured; absolute wheel phase and lift height remain unknown.',
                     'Lift values are raw motor turns; fresh ROS receipt does not prove hardware acquisition freshness.',
                     'Sensors are received asynchronously, with no fabricated common acquisition timestamp.',
                     'No actuation, automatic calibration, collision clearance or dynamics validation.'])
    json.dumps(result, allow_nan=False)
    return result


def load_json(path):
    with Path(path).open() as stream:
        return json.load(stream)


def read_snapshot(telemetry_dir=DEFAULT_TELEMETRY, mapping_path=DEFAULT_MAPPING, *, boot_id=None, now_ns=None):
    """Read JSON only. Optional times/boot are for deterministic offline replay."""
    mapping = load_json(mapping_path)
    documents, errors = {}, {}
    for name in SOURCES:
        try:
            documents[name] = load_json(Path(telemetry_dir)/(name+'.json'))
        except (OSError, ValueError) as exc:
            documents[name] = None
            errors[name] = type(exc).__name__
    if boot_id is None:
        boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    result = build_snapshot(documents, boot_id, time.monotonic_ns() if now_ns is None else now_ns, mapping)
    result['file_read_errors'] = errors
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--telemetry-dir', type=Path, default=DEFAULT_TELEMETRY)
    parser.add_argument('--mapping', type=Path, default=DEFAULT_MAPPING)
    parser.add_argument('--output', type=Path, help='Optional report path; default stdout')
    args = parser.parse_args(argv)
    text = json.dumps(read_snapshot(args.telemetry_dir, args.mapping), ensure_ascii=False, indent=2, allow_nan=False)+'\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile('w', dir=args.output.parent, delete=False) as handle:
            handle.write(text)
            tmp = Path(handle.name)
        os.replace(tmp, args.output)
    else:
        print(text, end='')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
