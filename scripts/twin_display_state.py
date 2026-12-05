#!/usr/bin/env python3
"""Pure presentation data for the robot screen; no IO or control interfaces.

All freshness is evaluated against the supplied snapshot clock. Callers read
control status before taking the snapshot. Graphics may retain a last pose,
but this adapter never labels stale measurements or execution as current.
"""
import math

from dengo_ui_text import ui_title


def _dict(value):
    return value if isinstance(value, dict) else {}


def _finite(value):
    try:
        return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def _number(value):
    return float(value) if _finite(value) else None


def _text(value, fallback=''):
    return value[:100] if isinstance(value, str) and value else fallback


def _fresh(stamp, now, limit=.5):
    return _finite(stamp) and _finite(now) and 0 <= now-stamp <= limit


def _source(snapshot, name):
    item = _dict(_dict(snapshot.get('modalities')).get(name))
    now = snapshot.get('captured_monotonic_ns')
    stamp = item.get('source_stamp_ns')
    valid = (item.get('valid') is True and item.get('fresh') is True
             and _finite(now) and _finite(stamp) and _fresh(stamp/1e9, now/1e9))
    return item, _dict(item.get('data')), valid


def _control_fresh(document, snapshot):
    now = snapshot.get('captured_monotonic_ns')
    boot = snapshot.get('boot_id')
    return (isinstance(boot, str) and bool(boot) and document.get('boot_id') == boot
            and _finite(now) and _fresh(document.get('monotonic_s'), now/1e9))


def _title(document, fallback):
    return ui_title(_text(_dict(document.get('source')).get('title'), fallback))


STAGES = {
    'local_recovery_stopping': 'Avoidance · confirming stop',
    'local_recovery_planning': 'Avoidance · selecting a route',
    'local_recovery_alignment': 'Avoidance · aligning wheels',
    'local_recovery_moving': 'Avoidance · moving clear',
    'local_recovery_observing': 'Avoidance · observing',
    'local_recovery_rejoining': 'Avoidance · rejoining the route',
    'local_recovery_held': 'Task held · no available detour',
    'obstacle_stop': 'Stopped by range protection',
    'obstacle_paused': 'Obstacle pause · task retained',
    'obstacle_resuming': 'Resuming the route',
    'obstacle_held': 'Task held · reroute or cancel',
    'range_wait': 'Range unavailable · stopped',
    'request_accepted': 'Request accepted', 'steering_alignment': 'Aligning wheels',
    'steering_release': 'Wheels aligned', 'waiting_for_query_lock': 'Preparing joint feedback',
    'checking_wheels': 'Checking base feedback', 'resident_preparing': 'Preparing arms',
    'preparing': 'Preparing motion', 'running': 'Executing', 'finishing': 'Finishing',
    'waiting_for_stationary': 'Waiting for stop', 'stopping': 'Stopping',
    'resident_stopping': 'Releasing arm hold', 'verifying_stopped': 'Confirming stop',
    'ready': 'Preview ready', 'idle': 'Standing by', 'validating': 'Validating',
    'fault_latched': 'Review needed', 'terminal': 'Session ended',
    'limbs_degrading': 'Checking upper-body stop · base task retained',
    'base_only_continuing': 'Base-only route continuation',
}
DIRECTIONS = {'up': 'Follow me', 'down': 'Give way', 'left': 'Guide left', 'right': 'Guide right'}


def _task(snapshot, task_view, proposal, social_state, social_input):
    view, proposal = _dict(task_view), _dict(proposal)
    gui = _dict(view.get('state'))
    social, inputs = _dict(social_state), _dict(social_input)
    gui_fresh = view.get('connected') is True and _control_fresh(gui, snapshot)
    input_fresh = _control_fresh(inputs, snapshot)
    social_fresh = _control_fresh(social, snapshot)
    selected = _title(proposal, 'Untitled plan' if proposal else 'No task selected')
    task = dict(active=False, source='selection' if proposal else 'observation',
                phase='selected' if proposal else 'idle', title=selected,
                status='Selected · preview required' if proposal else 'Choose a plan in Studio', progress=None,
                step_index=None, step_count=None, note='Live observation', history=None)
    program = _dict(view.get('program'))
    stopping = ('stopping', 'resident_stopping', 'verifying_stopped')
    gui_active = (gui_fresh and bool(gui.get('request_id')) and
                  (gui.get('phase') in ('preparing', 'running') or gui.get('stage') in stopping))
    social_active = (social_fresh and input_fresh and bool(inputs.get('request_id'))
                     and social.get('request_id') == inputs.get('request_id')
                     and (inputs.get('active') is True or inputs.get('awaiting_terminal') is True)
                     and (social.get('phase') in ('preparing', 'running') or social.get('stage') in stopping))
    if gui_active:
        state, source, title = gui, 'gui', _title(program, 'Studio motion')
    elif social_active:
        state, source, title = social, 'gamepad', DIRECTIONS.get(inputs.get('direction'), 'Gamepad sequence')
    else:
        state, source, title = None, None, None
    if state is not None:
        index = state.get('active_segment_index')
        count = state.get('segment_count', state.get('active_segment_count'))
        if type(count) is not int or count <= 0:
            count = len(program.get('segments', [])) if source == 'gui' and isinstance(program.get('segments'), list) else None
        task.update(active=True, source=source, phase=_text(state.get('phase'), 'running'), title=title,
                    status=STAGES.get(state.get('stage'), 'Executing'),
                    step_index=index if type(index) is int and index >= 0 else None,
                    step_count=count, note='Studio plan' if source == 'gui' else 'Gamepad D-pad action')
        if state.get('stage') == 'limbs_degrading':
            task['note'] = 'Upper-body issue; base continues only after stop verification'
        elif state.get('upper_body_skipped') is True:
            task['note'] = 'Upper-body expression stopped; no retry'
        control = _dict(state.get('tracking')) or _dict(state.get('distance_control'))
        progress, remaining = control.get('progress_m'), control.get('remaining_m')
        if control.get('valid') is not False and _finite(progress) and _finite(remaining) and progress+remaining > 0:
            fraction = max(0., min(1., progress/(progress+remaining)))
            # Overall segment fraction is only known for a segmented GUI plan.
            if task['step_index'] is not None and count and task['step_index'] < count:
                fraction = (task['step_index']+fraction)/count
            task['progress'] = fraction
        return task
    # A stale running record is not proof of ongoing motion or completion.
    uncertain = ((not gui_fresh and gui.get('phase') in ('preparing', 'running'))
                 or (input_fresh and (inputs.get('active') is True or inputs.get('awaiting_terminal') is True)))
    if uncertain:
        task.update(source='unknown', phase='unknown', title='Awaiting task feedback',
                    status='Status unavailable', note='No matching fresh execution feedback')
        return task
    if (gui_fresh and (gui.get('fault_latched') or gui.get('recovery_required'))
            or social_fresh and social.get('fault_latched')):
        task.update(phase='fault', status='Review needed', note='Open Studio to review the control status')
    elif input_fresh and inputs.get('armed') is True:
        task.update(source='gamepad', phase='manual', title='Gamepad control', status='Gamepad enabled',
                    note='Sticks for driving · D-pad for actions')
    elif gui_fresh and view.get('preview_checked') is True and (proposal or program):
        task.update(status='Preview validated · review execution in Studio')
    prepared = _dict(view.get('prepared'))
    if gui_fresh and task['phase'] in ('selected', 'idle') and prepared:
        if prepared.get('upper_body_skipped') is True:
            task.update(title=_title(program, selected), note='Base-only plan; arm and hand expression skipped')
        elif isinstance(prepared.get('warnings'), list) and prepared['warnings']:
            task['note'] = 'Advisories available in Studio'
    historical = _dict(gui.get('last_execution')) if gui_fresh else {}
    if not historical and social_fresh and social.get('phase') in ('finished', 'aborted'):
        historical = social
    if historical.get('stop_confirmed') is True and historical.get('phase') in ('finished', 'aborted'):
        result = _dict(historical.get('result'))
        if result.get('base_completed') is True and result.get('upper_body_skipped') is True:
            task['history'] = ('Previous base route reached · issue needs review' if result.get('error') else
                               'Previous base route complete · upper-body expression skipped')
        else:task['history'] = 'Previous task complete' if historical['phase'] == 'finished' else 'Previous task stopped'
    return task


def thermal_summary(snapshot):
    """Separate a live thermal image from available, calibrated temperature data."""
    snapshot = _dict(snapshot)
    source, data, live = _source(snapshot, 'thermal')
    reference = _dict(_dict(snapshot.get('image_refs')).get('thermal'))
    temperature = _dict(data.get('temperature'))
    values = [temperature.get(key) for key in ('min_c', 'max_c', 'center_c')]
    available = bool(live and temperature.get('available') is True
                     and temperature.get('unit') == 'degC' and all(_finite(v) for v in values[:2])
                     and values[0] <= values[1]
                     and (values[2] is None or _finite(values[2]) and values[0] <= values[2] <= values[1]))
    calibrated = available and temperature.get('calibration_verified') is True
    if not live:
        note = 'Waiting for fresh thermal data'
    elif not available:
        note = 'Thermal online · temperature unavailable'
    else:
        note = 'Sensor temperature · '+('accuracy verified' if calibrated else 'accuracy unverified')
        if values[2] is None:
            note += ' · center pixel unavailable'
    error = data.get('error')
    reason = temperature.get('reason') if live and not available else error if not live else None
    if isinstance(reason, str) and reason and reason != 'ok':
        note += ' · '+reason[:180]
    recording = _dict(data.get('recording'))
    frames = recording.get('frames')
    return dict(valid=live, image_valid=bool(live and reference.get('valid') is True),
                fps=_number(data.get('observed_fps')) if live else None,
                available=available, calibration_verified=bool(calibrated),
                min_c=float(values[0]) if available else None,
                max_c=float(values[1]) if available else None,
                center_c=float(values[2]) if available and values[2] is not None else None,
                unit='degC', method=_text(temperature.get('method')) if available else None,
                note=note, recording=dict(active=bool(live and recording.get('active') is True),
                    frames=frames if live and type(frames) is int and frames >= 0 else None,
                    path=_text(recording.get('path')) if live else None))


def depth_summary(snapshot):
    """CPU stereo estimates remain separate from measured range and RGB health."""
    snapshot = _dict(snapshot)
    source, data, live = _source(snapshot, 'zed_depth')
    refs = _dict(snapshot.get('image_refs'))
    pair = all(_dict(refs.get(key)).get('valid') is True for key in ('depth', 'depth_left'))
    valid = bool(live and pair and data.get('available') is True and data.get('kind') == 'zed_depth'
                 and data.get('method') == 'opencv_sgbm_cpu' and data.get('unit') == 'm')
    reason = _text(data.get('reason'))
    if valid:
        note = 'Stereo depth · accuracy unverified'
    elif not live:
        note = 'Depth unavailable · waiting for fresh data'
    elif 'calibrat' in reason:
        note = 'Depth unavailable · calibration needed'
    elif 'source' in reason or 'stereo' in reason or 'frame' in reason:
        note = 'Depth unavailable · waiting for stereo frames'
    elif 'texture' in reason or 'disparity' in reason or 'valid' in reason:
        note = 'Depth unavailable · insufficient matching'
    else:
        note = 'Depth unavailable · waiting for an estimate'
    fraction = data.get('valid_fraction')
    limits = data.get('visualization_range_m')
    limits_ok = isinstance(limits, list) and len(limits) == 2 and all(_finite(v) for v in limits) and 0 < limits[0] < limits[1]
    return dict(valid=valid, image_valid=valid, left_image_valid=valid,
                fps=_number(data.get('observed_fps')) if valid else None,
                valid_fraction=float(fraction) if valid and _finite(fraction) and 0 <= fraction <= 1 else None,
                visualization_range_m=list(limits) if limits_ok else [.3, 8.],
                image_palette=_text(data.get('image_palette'), 'turbo'), unit='m',
                method='opencv_sgbm_cpu', depth_accuracy_verified=False, note=note)


def build_display_state(snapshot, odometry, task_view=None, proposal=None,
                        social_state=None, social_input=None):
    """Build bounded graphics data. Null values mean unavailable, never zero."""
    snapshot, odometry = _dict(snapshot), _dict(odometry)
    camera, camera_data, camera_ok = _source(snapshot, 'zed')
    refs = _dict(snapshot.get('image_refs'))
    eyes = {eye: camera_ok and _dict(refs.get(eye)).get('valid') is True for eye in ('left', 'right')}
    camera_result = dict(valid=camera_ok, eyes=eyes,
                         fps=_number(camera_data.get('observed_fps')) if camera_ok else None,
                         note='Left RGB · unrectified' if camera_ok else 'Waiting for a fresh camera frame')
    wheel, wheel_data, wheel_ok = _source(snapshot, 'wheel_odometry')
    feedback = _dict(wheel_data.get('feedback'))
    rpm, steering = feedback.get('wheel_rpm'), feedback.get('steering_rad')
    wheel_ok = (wheel_ok and wheel.get('hardware_feedback_valid') is True
                and isinstance(rpm, list) and len(rpm) == 4
                and isinstance(steering, list) and len(steering) == 4)
    wheels = []
    for i, (name, title) in enumerate((('front_left', 'Front left'), ('front_right', 'Front right'), ('rear_left', 'Rear left'), ('rear_right', 'Rear right'))):
        valid = bool(wheel_ok and _finite(rpm[i]) and _finite(steering[i]))
        wheels.append(dict(name=name, label=title, valid=valid,
                           rpm=_number(rpm[i]) if valid else None,
                           steering_rad=_number(steering[i]) if valid else None))
    all_wheels_valid = all(w['valid'] for w in wheels)
    chassis = dict(valid=all_wheels_valid, wheels=wheels,
                   moving=any(abs(w['rpm']) > .1 for w in wheels) if all_wheels_valid else None)
    imu, imu_data, imu_ok = _source(snapshot, 'zed_imu')
    yaw_ok = imu_ok and imu.get('yaw_valid') is True and imu_data.get('bias_ready') is True and _finite(imu_data.get('yaw_rad'))
    gravity = imu_data.get('gravity_unit_sensor')
    gravity = list(gravity) if imu_ok and isinstance(gravity, list) and len(gravity) == 3 and all(_finite(v) for v in gravity) else None
    imu_result = dict(valid=imu_ok, yaw_valid=bool(yaw_ok),
                      yaw_rad=_number(imu_data.get('yaw_rad')) if yaw_ok else None,
                      wz_rad_s=_number(imu_data.get('vertical_wz_rad_s')) if imu_ok else None,
                      gravity_unit_sensor=gravity, orientation_available=False,
                      note='Relative gyro heading · mount calibration pending' if imu_ok else 'IMU feedback unavailable')
    ranges, range_data, range_ok = _source(snapshot, 'distance')
    channels = []
    for name, title in (('front', 'FRONT'), ('right', 'RIGHT'), ('rear', 'REAR'), ('left', 'LEFT')):
        item = _dict(_dict(ranges.get('channels')).get(name)); distance = item.get('distance_m')
        valid = bool(range_ok and item.get('valid') is True and _finite(distance) and 0 <= distance <= 4.)
        channels.append(dict(name=name, label=title, valid=valid, distance_m=_number(distance) if valid else None,
                             direction_verified=item.get('direction_verified') is True))
    verified = (range_data.get('direction_mapping_verified') is True and all(c['direction_verified'] for c in channels))
    distance_result = dict(channels=channels, valid_count=sum(c['valid'] for c in channels), direction_verified=verified,
                           note='Four-direction ranging' if verified else 'Directions unverified · not an obstacle map')
    source_name = odometry.get('source', 'wheel_odometry')
    _, _, odom_source_ok = _source(snapshot, source_name)
    current = _dict(odometry.get('current'))
    odom_ok = odometry.get('valid') is True and odom_source_ok and all(_finite(current.get(k)) for k in ('x_m', 'y_m', 'yaw_rad'))
    current = {k: _number(current.get(k)) for k in ('x_m', 'y_m', 'yaw_rad', 'vx_m_s', 'vy_m_s', 'wz_rad_s')} if odom_ok else None
    segments = []
    raw_segments = odometry.get('segments')
    raw_segments = raw_segments if isinstance(raw_segments, list) else []
    remaining_points = 2000
    for segment in raw_segments[-1200:]:
        raw_points = _dict(segment).get('points')
        raw_points = raw_points if isinstance(raw_points, list) else []
        points = [dict(x_m=float(p['x_m']), y_m=float(p['y_m'])) for p in raw_points[-remaining_points:] if remaining_points
                  if isinstance(p, dict) and _finite(p.get('x_m')) and _finite(p.get('y_m'))]
        if points: segments.append(dict(points=points))
        remaining_points -= len(points)
        if not remaining_points: break
    speed = math.hypot(current['vx_m_s'], current['vy_m_s']) if current and all(current[k] is not None for k in ('vx_m_s', 'vy_m_s')) else None
    odom_result = dict(valid=bool(odom_ok), current=current, segments=segments,
                       x_m=current['x_m'] if current else None, y_m=current['y_m'] if current else None,
                       yaw_rad=current['yaw_rad'] if current else None, speed_m_s=speed,
                       path_m=_number(odometry.get('path_m')) if odom_ok else None,
                       coverage_complete=odometry.get('coverage_complete') is True,
                       note='Local odometry estimate'+(' · history has gaps' if odometry.get('coverage_complete') is not True else ''))
    upper, upper_data, upper_ok = _source(snapshot, 'upper_body')
    motors = [m for arm in _dict(upper_data.get('arms')).values() for m in _dict(arm).values() if isinstance(m, dict)]
    fresh_motors = [m for m in motors if upper_ok and m.get('valid') is True]
    mapped = sum(_finite(v) for v in _dict(snapshot.get('joint_positions_rad_m')).values())
    robot = dict(mapped_count=mapped, feedback_count=len(fresh_motors),
                 enabled_count=sum(m.get('status_nibble') == 1 for m in fresh_motors),
                 disabled_count=sum(m.get('status_nibble') == 0 for m in fresh_motors),
                 note='Live pose · mapping refinement pending' if upper_ok and wheel_ok else 'Some feedback unavailable · last pose is reference only')
    return dict(camera=camera_result, depth=depth_summary(snapshot), thermal=thermal_summary(snapshot), odometry=odom_result, imu=imu_result, chassis=chassis,
                distance=distance_result, robot=robot,
                task=_task(snapshot, task_view, proposal, social_state, social_input))
