#!/usr/bin/env python3
"""Offline planar-motion candidates and analytic/kinematic comparison reports.

No ROS, CAN, robot command, service operation or online execution entry exists.
The only input files are static configuration; output is a JSON report. Simulated
wheel feedback assumes prealigned steering, instantaneous RPM response and no
slip. This validates mathematics, not the physical accuracy of an actual robot.
"""
import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import yaml
from wheel_odometry_core import WHEEL_ORDER, WheelOdometry


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PARAMS = ROOT/'src/svtrobo_swerve/config/params.yaml'
DEFAULT_ODOMETRY_CONFIG = ROOT/'src/svtrobo_swerve/config/wheel_odometry.json'
DEFAULT_MANUAL_PROFILE = ROOT/'src/svtrobo_swerve/config/manual_base.yaml'


def finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(name+' must be finite numeric data')
    return float(value)


def positive(value, name, maximum):
    value = finite(value, name)
    if not 0 < value <= maximum:
        raise ValueError(name+f' must be in (0,{maximum}]')
    return value


def geometry_xy(values):
    if not isinstance(values, (tuple, list)) or len(values) != 4:
        raise ValueError('Four wheel XY pairs are required')
    result = []
    for row in values:
        if not isinstance(row, (tuple, list)) or len(row) != 2:
            raise ValueError('Each wheel needs one XY pair')
        pair = tuple(finite(v, 'wheel coordinate') for v in row)
        if math.hypot(*pair) > 5:
            raise ValueError('Wheel geometry exceeds this offline model range')
        result.append(pair)
    if min(math.dist(a, b) for i, a in enumerate(result) for b in result[i+1:]) < .001:
        raise ValueError('Wheel locations overlap or are degenerate')
    return tuple(result)


@dataclass(frozen=True)
class MotionPlan:
    name: str
    kind: str
    duration_s: float
    distance_m: float = 0.
    heading_rad: float = 0.
    yaw_delta_rad: float = 0.
    arc_radius_m: float = 0.
    travel_sign: int = 1

    def __post_init__(self):
        if self.kind not in ('diagonal', 'rotation', 'arc') or not isinstance(self.name, str) or not self.name:
            raise ValueError('Unsupported offline motion kind or missing name')
        positive(self.duration_s, 'duration_s', 60.)
        for field in ('distance_m', 'heading_rad', 'yaw_delta_rad', 'arc_radius_m'):
            finite(getattr(self, field), field)
        if self.travel_sign not in (-1, 1) or isinstance(self.travel_sign, bool):
            raise ValueError('travel_sign must be +1 or -1')
        if self.kind == 'diagonal':
            positive(self.distance_m, 'distance_m', 1.)
            if self.yaw_delta_rad != 0 or self.arc_radius_m != 0:
                raise ValueError('Diagonal translation cannot request yaw or an arc radius')
        else:
            positive(abs(self.yaw_delta_rad), 'absolute yaw_delta_rad', math.pi/2)
            if self.distance_m != 0 or self.heading_rad != 0:
                raise ValueError('Rotation/arc uses signed yaw and radius instead of straight distance/heading')
            if self.kind == 'arc':
                positive(self.arc_radius_m, 'arc_radius_m', 2.)
            elif self.arc_radius_m != 0:
                raise ValueError('In-place rotation cannot request an arc radius')
        if self.peak_linear_m_s > .12+1e-12 or self.peak_angular_rad_s > .25+1e-12:
            raise ValueError('Offline candidate exceeds .12 m/s or .25 rad/s planning envelope')

    @property
    def path_m(self):
        return self.distance_m if self.kind == 'diagonal' else self.arc_radius_m*abs(self.yaw_delta_rad)

    @property
    def peak_linear_m_s(self):
        return 1.875*self.path_m/self.duration_s

    @property
    def peak_angular_rad_s(self):
        return 1.875*abs(self.yaw_delta_rad)/self.duration_s


def _duration(requested, path, yaw):
    requested = positive(requested, 'minimum_duration_s', 60.)
    return max(requested, 1.875*path/.12, 1.875*abs(yaw)/.25)


def make_plans(distance_m=.30, rotation_degrees=(15., 30.), arc_radius_m=.40,
               arc_degrees=30., minimum_duration_s=5.):
    """Four diagonals, signed in-place rotations, and four forward/reverse arcs.

    Arc left/right means endpoint lateral displacement (+y/-y). Reversing a
    left arc produces negative yaw; direction is explicit in every report.
    """
    distance = positive(distance_m, 'distance_m', 1.)
    radius = positive(arc_radius_m, 'arc_radius_m', 2.)
    arc_angle = math.radians(positive(arc_degrees, 'arc_degrees', 90.))
    plans = []
    for name, degrees in (('forward_left', 45.), ('forward_right', -45.),
                          ('reverse_left', 135.), ('reverse_right', -135.)):
        plans.append(MotionPlan('diagonal_'+name, 'diagonal', _duration(minimum_duration_s, distance, 0.),
                                distance_m=distance, heading_rad=math.radians(degrees)))
    if not isinstance(rotation_degrees, (tuple, list)) or not rotation_degrees:
        raise ValueError('rotation_degrees must be a nonempty angle sequence')
    seen = set()
    for degrees in rotation_degrees:
        degrees = positive(degrees, 'rotation_degrees', 90.)
        if degrees in seen:
            raise ValueError('Duplicate rotation angle')
        seen.add(degrees)
        for sign, name in ((1, 'left'), (-1, 'right')):
            angle = sign*math.radians(degrees)
            plans.append(MotionPlan(f'rotation_{name}_{degrees:g}deg', 'rotation',
                                    _duration(minimum_duration_s, 0., angle), yaw_delta_rad=angle))
    for travel, longitudinal in ((1, 'forward'), (-1, 'reverse')):
        for turn, lateral in ((1, 'left'), (-1, 'right')):
            angle = travel*turn*arc_angle
            plans.append(MotionPlan('arc_'+longitudinal+'_'+lateral, 'arc',
                                    _duration(minimum_duration_s, radius*arc_angle, angle),
                                    yaw_delta_rad=angle, arc_radius_m=radius, travel_sign=travel))
    return plans


def progress(plan, t_s):
    t = finite(t_s, 't_s')
    u = min(1., max(0., t/plan.duration_s))
    return u**3*(10.-15.*u+6.*u*u), 30.*u*u*(1.-u)**2/plan.duration_s


def sample_twist(plan, t_s):
    """Body vx,vy,wz of a parameterized candidate, never sent to hardware."""
    unused, rate = progress(plan, t_s)
    if plan.kind == 'diagonal':
        return (plan.distance_m*math.cos(plan.heading_rad)*rate,
                plan.distance_m*math.sin(plan.heading_rad)*rate, 0.)
    vx = plan.travel_sign*plan.path_m*rate if plan.kind == 'arc' else 0.
    return vx, 0., plan.yaw_delta_rad*rate


def analytic_reference(plan, t_s=None):
    """Closed-form geometry; does not use wheel IK, twist fitting or integration."""
    q, unused = progress(plan, plan.duration_s if t_s is None else t_s)
    yaw, path = q*plan.yaw_delta_rad, q*plan.path_m
    if plan.kind == 'diagonal':
        x, y = path*math.cos(plan.heading_rad), path*math.sin(plan.heading_rad)
    elif plan.kind == 'rotation':
        x, y = 0., 0.
    else:
        signed_radius = plan.travel_sign*plan.path_m/plan.yaw_delta_rad
        x, y = signed_radius*math.sin(yaw), signed_radius*(1-math.cos(yaw))
    return dict(dx_m=x, dy_m=y, yaw_rad=yaw, path_m=path, net_displacement_m=math.hypot(x, y))


def _static_ros_parameters(path):
    """Flatten equivalent ROS dotted/nested keys without inventing aliases."""
    document = yaml.safe_load(Path(path).read_text())
    if not isinstance(document, dict) or not isinstance(document.get('/**'), dict):
        raise ValueError('Static parameter file needs a /** node selector: '+str(path))
    values = document['/**'].get('ros__parameters')
    if not isinstance(values, dict):
        raise ValueError('Static parameter file needs ros__parameters: '+str(path))
    result = {}
    def flatten(rows, prefix=''):
        for key, value in rows.items():
            if not isinstance(key, str) or not key:
                raise ValueError('ROS parameter keys must be nonempty strings')
            name = prefix+key
            if isinstance(value, dict):
                flatten(value, name+'.')
            else:
                if name in result and result[name] != value:
                    raise ValueError('Conflicting dotted/nested ROS parameter: '+name)
                result[name] = value
    flatten(values)
    return result


def load_geometry(params_path=DEFAULT_PARAMS, odometry_config_path=DEFAULT_ODOMETRY_CONFIG,
                  manual_profile_path=DEFAULT_MANUAL_PROFILE):
    """Read static launch order params→manual profile; None explicitly omits it.

    This follows manual_base.launch.py's parameter file precedence, not a live
    ROS parameter query. A supplied/missing profile fails rather than silently
    restoring the faster base-file limits. Nested robot/control keys and dotted
    equivalents are treated the same, including geometry overrides.
    """
    params_path, odometry_config_path = Path(params_path), Path(odometry_config_path)
    params = _static_ros_parameters(params_path)
    sources = {name: str(params_path.resolve()) for name in params}
    overrides = {}
    if manual_profile_path is not None:
        manual_profile_path = Path(manual_profile_path)
        overlay = _static_ros_parameters(manual_profile_path)
        for name, value in overlay.items():
            if name in params and params[name] != value:
                overrides[name] = dict(base_value=params[name], effective_value=value)
            params[name] = value
            sources[name] = str(manual_profile_path.resolve())
    odom = json.loads(odometry_config_path.read_text())
    radius = positive(params['robot.chassis_radius'], 'control chassis_radius', 5.)
    perimeter = positive(params['robot.wheel_perimeter'], 'wheel_perimeter', 2.)
    selected = ('robot.chassis_radius', 'robot.wheel_perimeter', 'robot.max_wheel_rpm', 'control.max_steer_rate')
    # Exact construction in make_square_geometry(), not a corrected radius.
    a = radius*.707107
    control = ((a, a), (a, -a), (-a, a), (-a, -a))
    actual_model = geometry_xy(odom['wheel_xy_m'])
    denominator = sum(x*x+y*y for x, y in actual_model)
    ratio = sum(x*u+y*v for (x, y), (u, v) in zip(actual_model, control))/denominator
    difference = max(math.dist(a, b) for a, b in zip(actual_model, control))
    return dict(params_path=str(params_path.resolve()), odometry_config_path=str(odometry_config_path.resolve()),
                manual_profile_path=str(manual_profile_path.resolve()) if manual_profile_path is not None else None,
                manual_profile_applied=manual_profile_path is not None,
                configuration_source=('Static manual_base.launch.py parameter overlay; not queried from running ROS nodes.'
                    if manual_profile_path is not None else
                    'Static params.yaml only; manual profile explicitly omitted; not queried from running ROS nodes.'),
                runtime_parameters_queried=False,
                effective_parameter_sources={key: sources[key] for key in selected},
                overridden_parameters={key: overrides[key] for key in selected if key in overrides},
                wheel_order=list(WHEEL_ORDER), control_wheel_xy_m=control, odometry_wheel_xy_m=actual_model,
                wheel_perimeter_m=perimeter, control_chassis_radius_m=radius,
                max_wheel_rpm=positive(params['robot.max_wheel_rpm'], 'max_wheel_rpm', 1000.),
                max_steering_rate_rad_s=positive(params['control.max_steer_rate'], 'max_steer_rate', 100.),
                maximum_module_geometry_difference_m=difference, geometry_matches=difference <= 1e-6,
                predicted_pure_rotation_geometry_ratio=ratio,
                configured_translation_scale=finite(odom['translation_scale'], 'translation_scale'),
                configured_scale_applied_in_simulation=False,
                geometry_ground_verified=odom.get('geometry_ground_verified') is True,
                note='The geometry ratio is a no-slip mathematical prediction, not a measured yaw calibration.')


def _wheel_targets(twist, xy, previous, perimeter):
    """Rigid-body wheel vectors; nearest equivalent signed rolling branch."""
    vx, vy, wz = twist
    angles, rpm = [], []
    for (x, y), old in zip(xy, previous):
        u, v = vx-wz*y, vy+wz*x
        speed = math.hypot(u, v)
        if speed < 1e-14:
            angles.append(old)
            rpm.append(0.)
            continue
        angle = math.atan2(v, u)
        candidates = [(old+math.remainder(angle-old, 2*math.pi), 1.),
                      (old+math.remainder(angle+math.pi-old, 2*math.pi), -1.)]
        selected, sign = min(candidates, key=lambda row: abs(row[0]-old))
        angles.append(selected)
        rpm.append(sign*speed*60./perimeter)
    return angles, rpm


def _lateral_error(plan, x, y):
    if plan.kind == 'rotation':
        return None
    if plan.kind == 'diagonal':
        return -math.sin(plan.heading_rad)*x+math.cos(plan.heading_rad)*y
    center_y = plan.travel_sign*plan.path_m/plan.yaw_delta_rad
    return math.hypot(x, y-center_y)-abs(center_y)


def simulate(plan, geometry, *, command_geometry='odometry', quantize_rpm=False, dt_s=.02):
    """Synthetic feedback experiment; not a complete emulator of the live driver.

    Steering is prealigned before t=0. Motor signs are normalized to rolling
    directions. Deadzones, command filters, real steering lag, tyre scrub/slip,
    servo dynamics, motor faults and floor contact are deliberately unmodelled.
    """
    step = positive(dt_s, 'dt_s', .1)
    if step < .001:
        raise ValueError('dt_s must be at least .001 s')
    if command_geometry not in ('odometry', 'control') or not isinstance(quantize_rpm, bool):
        raise ValueError('Invalid simulation mode')
    measured_xy = geometry_xy(geometry['odometry_wheel_xy_m'])
    command_xy = geometry_xy(geometry[command_geometry+'_wheel_xy_m'])
    perimeter = positive(geometry['wheel_perimeter_m'], 'wheel_perimeter_m', 2.)
    rpm_limit = positive(geometry['max_wheel_rpm'], 'max_wheel_rpm', 1000.)
    angles, unused = _wheel_targets(sample_twist(plan, plan.duration_s/2), command_xy, [0.]*4, perimeter)
    prealigned_angles = list(angles)
    count = math.ceil(plan.duration_s/step)
    step = plan.duration_s/count
    odom = WheelOdometry(wheel_xy_m=measured_xy)
    peak_rpm, peak_quant_error, peak_angle_step, peak_angle_rate = [0.]*4, 0., 0., 0.
    max_residual, max_lateral, peak_drift, saturated_samples = 0., 0., 0., 0
    bounds = [float('inf'), float('inf'), -float('inf'), -float('inf')]
    nonzero_samples = 0
    for i in range(count+1):
        t = i*step
        old_angles = angles
        angles, requested = _wheel_targets(sample_twist(plan, t), command_xy, angles, perimeter)
        factor = min(1., rpm_limit/max(1e-15, max(abs(r) for r in requested)))
        saturated_samples += factor < 1.
        requested = [r*factor for r in requested]
        rpm = [float(math.trunc(r)) for r in requested] if quantize_rpm else requested
        nonzero_samples += any(r != 0 for r in rpm)
        peak_quant_error = max(peak_quant_error, max(abs(a-b) for a, b in zip(requested, rpm))*perimeter/60.)
        for k in range(4):
            peak_rpm[k] = max(peak_rpm[k], abs(rpm[k]))
        angle_step = max(abs(a-b) for a, b in zip(angles, old_angles))
        peak_angle_step, peak_angle_rate = max(peak_angle_step, angle_step), max(peak_angle_rate, angle_step/step)
        stamp = 1.+t
        state = odom.update(stamp, [r*perimeter/60. for r in rpm], angles, [stamp]*8, stamp)
        if not state['valid']:
            raise ValueError('Synthetic feedback rejected: '+state['reason'])
        max_residual = max(max_residual, state['residual_rms_m_s'])
        lateral = _lateral_error(plan, state['x_m'], state['y_m'])
        max_lateral = max(max_lateral, abs(lateral)) if lateral is not None else max_lateral
        peak_drift = max(peak_drift, math.hypot(state['x_m'], state['y_m']))
        c, s = math.cos(state['yaw_rad']), math.sin(state['yaw_rad'])
        for x, y in measured_xy:
            wx, wy = state['x_m']+c*x-s*y, state['y_m']+s*x+c*y
            bounds = [min(bounds[0], wx), min(bounds[1], wy), max(bounds[2], wx), max(bounds[3], wy)]
    terminal = dict(dx_m=state['x_m'], dy_m=state['y_m'], yaw_rad=state['yaw_rad'],
                    path_m=state['path_m'], net_displacement_m=math.hypot(state['x_m'], state['y_m']))
    reference = analytic_reference(plan)
    dx, dy = terminal['dx_m']-reference['dx_m'], terminal['dy_m']-reference['dy_m']
    errors = dict(dx_m=dx, dy_m=dy, endpoint_position_m=math.hypot(dx, dy),
                  yaw_rad=terminal['yaw_rad']-reference['yaw_rad'],
                  path_m=terminal['path_m']-reference['path_m'],
                  net_displacement_m=terminal['net_displacement_m']-reference['net_displacement_m'],
                  endpoint_lateral_m=_lateral_error(plan, terminal['dx_m'], terminal['dy_m']),
                  maximum_lateral_m=max_lateral if plan.kind != 'rotation' else None,
                  rotation_translation_drift_m=peak_drift if plan.kind == 'rotation' else None)
    return dict(command_geometry=command_geometry, rpm_quantized=quantize_rpm, sample_count=count+1, dt_s=step,
                reference=reference, simulated_terminal=terminal, errors=errors,
                wheel_metrics=dict(peak_absolute_rpm=peak_rpm, rpm_saturated_samples=saturated_samples,
                    nonzero_rpm_samples=nonzero_samples, maximum_quantization_speed_error_m_s=peak_quant_error,
                    maximum_rigid_body_residual_m_s=max_residual),
                steering=dict(prealigned_angles_rad=prealigned_angles,
                    maximum_prealign_from_forward_rad=max(abs(a) for a in prealigned_angles),
                    theoretical_prealign_rate_limit_lower_bound_s=max(abs(a) for a in prealigned_angles)/geometry['max_steering_rate_rad_s'],
                    maximum_in_motion_step_rad=peak_angle_step, maximum_in_motion_rate_rad_s=peak_angle_rate,
                    prealignment_is_assumed=True, actual_actuator_settling_is_modelled=False),
                wheel_center_swept_aabb_m=dict(min_x=bounds[0], min_y=bounds[1], max_x=bounds[2], max_y=bounds[3]),
                collision_clearance_verified=False, physical_accuracy_verified=False)


def validate_plans(plans, geometry, dt_s=.02):
    reports = []
    for plan in plans:
        variants = {name: simulate(plan, geometry, command_geometry=source, quantize_rpm=quantized, dt_s=dt_s)
                    for name, source, quantized in (
                        ('ideal_kinematics', 'odometry', False), ('integer_rpm_only', 'odometry', True),
                        ('control_geometry_only', 'control', False), ('control_geometry_and_integer_rpm', 'control', True))}
        error = variants['ideal_kinematics']['errors']
        reports.append(dict(plan=asdict(plan), planned_peak_linear_m_s=plan.peak_linear_m_s,
                            planned_peak_angular_rad_s=plan.peak_angular_rad_s,
                            ideal_algorithm_pass=error['endpoint_position_m'] < 1e-5 and abs(error['yaw_rad']) < 1e-5
                                                 and abs(error['path_m']) < 1e-5,
                            variants=variants))
    if not reports:
        raise ValueError('At least one offline plan is required')
    return dict(schema_version=1, kind='offline_planar_motion_validation', offline_only=True,
                physical_execution_performed=False, physical_accuracy_verified=False,
                reference_frame='trajectory_start_body', geometry=geometry,
                all_ideal_algorithm_checks_passed=all(r['ideal_algorithm_pass'] for r in reports), motions=reports,
                conventions=dict(body_axes='x forward, y left, positive yaw counterclockwise',
                    arc_left_right='Endpoint lateral side; reverse-left yaw is negative.',
                    lateral_error='Straight: signed cross-track; arc: signed radial error from reference circle; rotation: undefined.',
                    path='Accumulated body-center translation, separate from net displacement and wheel travel.'),
                limitations=[
                    'Algorithm agreement is not a ground measurement or physical accuracy guarantee.',
                    'All variants assume prealigned wheels and instantaneous RPM response without slip.',
                    'Integer RPM truncation and geometry changes are isolated effects, not a complete live-driver emulator.',
                    'Driver deadzones, filters, flip hysteresis, steering delays, tyre scrub, load and faults are not simulated.',
                    'Wheel-center swept bounds do not check full-body, arm, human or obstacle collisions.',
                    'Current configuration is read unchanged; translation calibration is reported but not applied to ideal geometry.',
                    'These candidates do not change social actions and provide no online execution interface.'])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--params', type=Path, default=DEFAULT_PARAMS)
    parser.add_argument('--odometry-config', type=Path, default=DEFAULT_ODOMETRY_CONFIG)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument('--manual-profile', type=Path, default=DEFAULT_MANUAL_PROFILE,
                         help='Static parameter overlay used by manual_base.launch.py; missing file is an error')
    profile.add_argument('--no-manual-profile', action='store_true',
                         help='Explicitly analyse params.yaml alone, without claiming manual-launch limits')
    parser.add_argument('--distance-m', type=float, default=.30)
    parser.add_argument('--arc-radius-m', type=float, default=.40)
    parser.add_argument('--arc-degrees', type=float, default=30.)
    parser.add_argument('--duration-s', type=float, default=5., help='Minimum duration; increased to respect planning speed bounds')
    parser.add_argument('--dt-s', type=float, default=.02)
    args = parser.parse_args(argv)
    try:
        plans = make_plans(distance_m=args.distance_m, arc_radius_m=args.arc_radius_m,
                           arc_degrees=args.arc_degrees, minimum_duration_s=args.duration_s)
        report = validate_plans(plans, load_geometry(args.params, args.odometry_config,
                                 None if args.no_manual_profile else args.manual_profile), args.dt_s)
    except (OSError, ValueError, TypeError, KeyError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 0 if report['all_ideal_algorithm_checks_passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
