#!/usr/bin/env python3
"""Offline distance-controller model; no hardware, ROS, sockets or subprocesses.

This is a sensitivity model, not a validated robot simulator. It models the
existing 0.02 m/s raw-command deadzone, per-driver-loop alpha=0.35 filter,
integer RPM target truncation, observed ~10.866 ms driver loop, delayed wheel
feedback, and a first-order motor response. Default motor tau=50 ms is near
the observed low-speed positive stop-tail / initial-speed ratio (~53 ms).
It cannot model traction, chassis flex, steering slip or ground-scale errors.
"""
import argparse
from collections import deque
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path

from social_distance_control import DistanceControlError, DistanceController


@dataclass(frozen=True)
class PlantParameters:
    step_s: float = .001
    control_period_s: float = .02
    teleop_period_s: float = .04
    driver_period_s: float = .010866
    source_period_s: float = .06
    feedback_delay_s: float = .06
    motor_tau_s: float = .05
    wheel_perimeter_m: float = .647
    filter_alpha: float = .35
    deadzone_m_s: float = .02
    rpm_slew_per_s: float = 400.
    actuation_gain: float = 1.
    odometry_scale: float = 1.
    anchor_yaw_rad: float = .63
    after_stop_s: float = .8

    def checked(self):
        values = asdict(self)
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in values.values()):
            raise ValueError('Finite plant parameters required')
        for name in ('step_s', 'control_period_s', 'teleop_period_s', 'driver_period_s',
                     'source_period_s', 'motor_tau_s', 'wheel_perimeter_m', 'deadzone_m_s',
                     'rpm_slew_per_s', 'actuation_gain', 'odometry_scale', 'after_stop_s'):
            if values[name] <= 0:
                raise ValueError(name+' must be positive')
        if not 0 < self.filter_alpha <= 1 or not 0 <= self.feedback_delay_s <= 1:
            raise ValueError('Invalid filter alpha or feedback delay')
        if self.step_s > min(self.control_period_s, self.teleop_period_s,
                             self.driver_period_s, self.source_period_s):
            raise ValueError('Integration step cannot exceed event periods')
        return self


class DrivePlant:
    """One longitudinal wheel-equivalent axis after successful pre-alignment."""
    def __init__(self, parameters):
        self.p = parameters.checked()
        self.filtered = self.slewed_rpm = self.target_rpm = self.velocity = 0.
        self.position = self.path = 0.
        self.target_integral = self.input_integral = 0.
        self.peak_velocity = 0.

    def driver(self, raw_speed, elapsed_s):
        p = self.p
        self.filtered += p.filter_alpha*(raw_speed-self.filtered)
        if abs(raw_speed) < p.deadzone_m_s:
            self.filtered = 0.
        if abs(self.filtered) <= p.deadzone_m_s:
            self.slewed_rpm = self.target_rpm = 0.
            return
        requested = self.filtered*60./p.wheel_perimeter_m
        delta = max(-p.rpm_slew_per_s*elapsed_s,
                    min(p.rpm_slew_per_s*elapsed_s, requested-self.slewed_rpm))
        self.slewed_rpm += delta
        self.target_rpm = math.trunc(self.slewed_rpm)

    def advance(self, elapsed_s, raw_speed=0., stalled=False):
        p = self.p
        desired = self.target_rpm*p.wheel_perimeter_m/60.
        self.target_integral += desired*elapsed_s
        self.input_integral += raw_speed*elapsed_s
        if stalled:
            self.velocity = 0.
            return
        desired *= p.actuation_gain
        decay = math.exp(-elapsed_s/p.motor_tau_s)
        increment = desired*elapsed_s+(self.velocity-desired)*p.motor_tau_s*(1.-decay)
        self.velocity = desired+(self.velocity-desired)*decay
        self.position += increment
        self.path += abs(increment)
        self.peak_velocity = max(self.peak_velocity, abs(self.velocity))


def simulate(direction, *, scenario='nominal', parameters=None, controller_config=None,
             include_trace=False):
    """Run one isolated model action and its final zero-command coast.

    Fault scenarios are injected after motion starts: ``stall`` prevents all
    rolling, ``stale`` freezes source timestamps, ``session_jump`` changes the
    source identity. Controller failures become zero input immediately in this
    model, as required of the real coordinator; no failure retries occur.
    """
    if scenario not in ('nominal', 'stall', 'stale', 'session_jump'):
        raise ValueError('Unknown simulation scenario')
    p = (parameters or PlantParameters()).checked()
    controller = DistanceController(direction, config=controller_config, boot_id='offline-boot')
    plant = DrivePlant(p)
    unit = controller.unit
    source_history = deque()
    clock_origin = 100.
    fault_at = controller.start_s+1.
    frozen = None

    def source(t):
        # Coordinates start away from the origin and with a nonzero heading;
        # this tests projection into the action's starting body frame.
        body_x, body_y = unit[0]*plant.position, unit[1]*plant.position
        c, s = math.cos(p.anchor_yaw_rad), math.sin(p.anchor_yaw_rad)
        return dict(boot_id='offline-boot', session_id='offline-wheel', calibration_id='offline-cal',
                    config={'wheel_perimeter_m': p.wheel_perimeter_m, 'simulation': True},
                    online=True, valid=True, sample_time_s=clock_origin+t,
                    monotonic_s=clock_origin+t+p.feedback_delay_s,
                    x_m=1.+p.odometry_scale*(c*body_x-s*body_y),
                    y_m=-.3+p.odometry_scale*(s*body_x+c*body_y),
                    yaw_rad=p.anchor_yaw_rad, path_m=.6+p.odometry_scale*plant.path,
                    vx_m_s=p.odometry_scale*unit[0]*plant.velocity,
                    vy_m_s=p.odometry_scale*unit[1]*plant.velocity,
                    wz_rad_s=0., gap_count=0,
                    wheel_speed_m_s=[p.odometry_scale*plant.velocity]*4)

    # Seed actual stationary history, so delayed feedback at t=0 is available.
    count = math.ceil((p.feedback_delay_s+p.source_period_s)/p.source_period_s)+2
    for i in range(-count, 1):
        source_history.append((i*p.source_period_s, source(i*p.source_period_s)))

    def feedback(t):
        nonlocal frozen
        cutoff = t-p.feedback_delay_s
        while len(source_history) > 1 and source_history[1][0] <= cutoff+1e-9:
            source_history.popleft()
        record = dict(source_history[0][1])
        if t >= fault_at and scenario == 'stale':
            if frozen is None:
                frozen = record
            record = dict(frozen)
        if t >= fault_at and scenario == 'session_jump':
            record['session_id'] = 'unexpected-restart'
        return record

    controller.anchor(feedback(0.), clock_origin)
    next_control = next_teleop = next_driver = 0.
    next_source = p.source_period_s
    last_driver = -p.driver_period_s
    pending_speed = raw_speed = 0.
    terminal = terminal_time = stop_latch_time = None
    final_state = None
    commands, trace = [], []
    max_source_age = 0.
    motion_started = None
    maximum_time = controller.deadline_s+3.
    steps = math.ceil(maximum_time/p.step_s)
    for step in range(steps+1):
        t = round(step*p.step_s, 12)
        if t+1e-9 >= next_source:
            source_history.append((t, source(t)))
            next_source += p.source_period_s
        if terminal is None and t+1e-9 >= next_control:
            record = feedback(t)
            max_source_age = max(max_source_age, clock_origin+t-record['sample_time_s'])
            try:
                state = controller.update(record, clock_origin+t, t)
                pending_speed = sum(v*u for v, u in zip(state['base_velocity'][:2], unit))
                if state['stop_latched'] and stop_latch_time is None:
                    stop_latch_time = t
                if state['reached']:
                    terminal, terminal_time = 'reached', t
                final_state = state
            except DistanceControlError as exc:
                pending_speed = 0.
                final_state = exc.state
                terminal, terminal_time = exc.reason, t
            commands.append(pending_speed)
            if pending_speed and motion_started is None:
                motion_started = t
            if include_trace:
                trace.append(dict(t_s=t, source_sample_time_s=record['sample_time_s']-clock_origin,
                                  source_age_s=clock_origin+t-record['sample_time_s'],
                                  true_progress_m=plant.position, true_speed_m_s=plant.velocity,
                                  pending_speed_m_s=pending_speed, driver_target_rpm=plant.target_rpm,
                                  state=dict(final_state)))
            next_control += p.control_period_s
        if t+1e-9 >= next_teleop:
            raw_speed = pending_speed
            next_teleop += p.teleop_period_s
        if t+1e-9 >= next_driver:
            plant.driver(raw_speed, t-last_driver)
            last_driver = t
            next_driver += p.driver_period_s
        if terminal_time is not None and t >= terminal_time+p.after_stop_s:
            break
        plant.advance(p.step_s, raw_speed, stalled=scenario == 'stall')
    target = controller.target_m
    result = dict(direction=direction, scenario=scenario, controller_reached=terminal == 'reached',
                  terminal_reason=terminal or 'model_horizon_exceeded', completion_profile_t_s=terminal_time,
                  deadline_s=controller.deadline_s, motion_started_profile_t_s=motion_started,
                  stop_latched_profile_t_s=stop_latch_time,
                  target_m=target, final_model_progress_m=plant.position,
                  final_model_error_m=plant.position-target,
                  final_odometry_progress_m=p.odometry_scale*plant.position,
                  final_odometry_error_m=p.odometry_scale*plant.position-target,
                  model_error_within_5mm=abs(plant.position-target) <= .005,
                  reported_completion_error_m=None if final_state is None else -final_state.get('remaining_m', 0.),
                  peak_command_m_s=max(commands, default=0.),
                  minimum_nonzero_command_m_s=min((v for v in commands if v > 0), default=None),
                  peak_actual_model_m_s=plant.peak_velocity,
                  peak_profile_limit_m_s=controller.peak_m_s,
                  any_reverse_command=any(v < 0 for v in commands),
                  final_model_velocity_m_s=plant.velocity,
                  max_seen_source_age_s=max_source_age,
                  input_integral_m=plant.input_integral,
                  actual_integer_rpm_target_integral_m=plant.target_integral,
                  controller_config=dict(controller.config), plant=asdict(p),
                  model_only=True, ground_distance_verified=False,
                  assumptions=['Four wheels pre-aligned; no lateral slip or yaw disturbance.',
                               'First-order motor lag is a sensitivity model, not identified dynamics.',
                               'Feedback is delayed source history, not ideal instantaneous state.',
                               'Physical distance equals wheel estimate only when odometry_scale=1.'])
    if include_trace:
        result['trace'] = trace
    return result


def suite():
    nominal = [simulate(direction) for direction in ('up', 'down', 'left', 'right')]
    sensitivity = []
    for delay in (.02, .04, .06):
        for tau in (.025, .05, .10):
            parameters = replace(PlantParameters(), feedback_delay_s=delay, motor_tau_s=tau)
            sensitivity.append(simulate('up', parameters=parameters))
    faults = [simulate('up', scenario=name) for name in ('stall', 'stale', 'session_jump')]
    age_fault = simulate('up', parameters=replace(PlantParameters(), feedback_delay_s=.12))
    age_fault['case'] = 'held_source_age_exceeds_150ms'
    faults.append(age_fault)
    return dict(schema_version=1, offline_only=True, nominal=nominal,
                sensitivity_up=sensitivity, injected_faults=faults)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='Write standalone offline model report')
    args = parser.parse_args(argv)
    result = suite()
    text = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    else:
        print(text, end='')
    return 0 if all(r['controller_reached'] and r['model_error_within_5mm']
                    for r in result['nominal']) else 1


if __name__ == '__main__':
    raise SystemExit(main())
