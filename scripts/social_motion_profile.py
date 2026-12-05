#!/usr/bin/env python3
"""Shared offline social-motion trajectories; no ROS, CAN or hardware access.

Times exclude the controller's independent enable/gain preparation.
Angles are native encoder increments; base positions are ideal planned values,
not odometry. A hardware adapter must qualify the profile and check fresh starts.
"""
import argparse
import json
import math

ELBOWS = ('can0:4', 'can1:4')
HANDS = ('can0', 'can1')
HAND_DELTA = 32.
HAND_RATE = 32.
HAND_RAMP = HAND_DELTA/HAND_RATE
HAND_HOLD = .2
HAND_CYCLE_S = 2*HAND_RAMP+HAND_HOLD
ARM_GAIN_RAMP_S = 1.2
ARM_GAIN_SETTLE_S = .15
PREPARE_S = 1.6

# Each elbow pulse: start, outward-end, return-start, return-end, native degrees.
# Each finger pulse is linear, with32raw codes/second and fixed thumbs.
PROFILES = {
    'up': {'name_zh': '邀请跟随', 'duration': 8.,
           'active_joints': ELBOWS, 'base_target_m': (.30, 0., 0.), 'base_interval': (1.5, 6.5),
           'arm_pulses': {'can0:4': ((0., 2., 5., 7., 25.),),
                          'can1:4': ((0., 2., 5., 7., 25.),)},
           'hand_starts': {'can0': (.4, 2.9), 'can1': (.4, 2.9)},
           'cue_zh': '双臂抬起时开始邀请，前行中双手再次招引并收臂。'},
    'down': {'name_zh': '退让留空间', 'duration': 7.,
             'active_joints': ELBOWS, 'base_target_m': (-.25, 0., 0.), 'base_interval': (1., 5.5),
             'arm_pulses': {'can0:4': ((0., 2., 3.5, 5.5, 25.),),
                            'can1:4': ((0., 2., 3.5, 5.5, 25.),)},
             'hand_starts': {'can0': (.25,), 'can1': (.25,)},
             'cue_zh': '双臂与双手回应的同时后退让出空间，退让中收臂。'},
    'left': {'name_zh': '左侧引导', 'duration': 7.,
             'active_joints': ('can0:4',), 'base_target_m': (0., .25, 0.), 'base_interval': (1., 5.5),
             'arm_pulses': {'can0:4': ((0., 2., 4., 6., 25.),), 'can1:4': ()},
             'hand_starts': {'can0': (.5,), 'can1': ()},
             'cue_zh': '左臂和左手招引时向左平移，引导后自然收臂。'},
    'right': {'name_zh': '右侧意图', 'duration': 8.,
              'active_joints': ('can1:4',), 'base_target_m': (0., -.25, 0.), 'base_interval': (1.5, 6.),
              'arm_pulses': {'can0:4': (), 'can1:4': ((0., 2., 5., 7., 25.),)},
              'hand_starts': {'can0': (), 'can1': (.5, 3.)},
              'cue_zh': '右手先示意再右移，移动中再次回应并收回右臂。'},
}


def _profile(direction):
    if not isinstance(direction, str) or direction not in PROFILES:
        raise ValueError('Unknown direction; choose up/down/left/right')
    return PROFILES[direction]


def duration(direction):
    return _profile(direction)['duration']


def active_joints(direction):
    return tuple(_profile(direction)['active_joints'])


def smooth(u):
    u = min(1., max(0., u))
    return min(1., max(0., u**3*(10.+u*(-15.+6.*u)))), 30.*u*u*(1.-u)**2


def _arm_pulse(t, spec):
    start, outward, release, end, degrees = spec
    amplitude = math.radians(degrees)
    if t <= start or t >= end:
        return 0., 0.
    if t < outward:
        p, v = smooth((t-start)/(outward-start))
        return amplitude*p, amplitude*v/(outward-start)
    if t <= release:
        return amplitude, 0.
    p, v = smooth((end-t)/(end-release))
    return amplitude*p, -amplitude*v/(end-release)


def _hand_pulse(t, start):
    outward, release, end = start+HAND_RAMP, start+HAND_RAMP+HAND_HOLD, start+HAND_CYCLE_S
    if t <= start or t >= end:
        return 0.
    if t < outward:
        return -HAND_RATE*(t-start)
    if t <= release:
        return -HAND_DELTA
    return -HAND_RATE*(end-t)


def sample(direction, t):
    """Fresh independent sample; base_velocity is [vx, vy, yaw-rate], SI.

    hand_delta_raw is continuous signed raw delta, not a radian angle. Apply it
    to a validated captured origin, then quantize without exceeding the existing
    session-specific per-step and feedback-lead hardware guards. No clipping.
    Negative time holds the start; completed actions keep the base destination
    while every elbow/finger returns to its captured start. No automatic repeat.
    """
    profile = _profile(direction)
    if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t):
        raise ValueError('Time must be finite numeric seconds')
    start, end = profile['base_interval']
    p, v = smooth((t-start)/(end-start))
    base = [x*p for x in profile['base_target_m']]
    velocity = [x*v/(end-start) for x in profile['base_target_m']]
    arms, arm_velocity = {}, {}
    for key in ELBOWS:
        values = [_arm_pulse(t, pulse) for pulse in profile['arm_pulses'][key]]
        arms[key] = sum(value[0] for value in values)
        arm_velocity[key] = sum(value[1] for value in values)
    hands = {bus: [0., 0.] + [sum(_hand_pulse(t, first) for first in profile['hand_starts'][bus])]*4
             for bus in HANDS}
    return {'arm_delta_rad': arms, 'arm_velocity_rad_s': arm_velocity,
            'hand_delta_raw': hands, 'base_velocity': velocity,
            'base_displacement_m': base, 'done': t >= profile['duration'],
            'phase': ('done' if t >= profile['duration'] else 'start' if t <= 0.
                      else 'cue' if t < start else 'base_translation' if t < end else 'settle')}


def summary(direction):
    p = _profile(direction)
    start, end = p['base_interval']
    return {'direction': direction, 'name_zh': p['name_zh'], 'cue_zh': p['cue_zh'],
            'duration_s': duration(direction), 'independent_prepare_s': PREPARE_S,
            'active_joints': list(active_joints(direction)),
            'arm_pulses_native_deg': p['arm_pulses'], 'hand_cycle_starts_s': p['hand_starts'],
            'arm_planned_peak_rad_s': {key: max((math.radians(s[4])*1.875/(s[1]-s[0])
                                                for s in p['arm_pulses'][key]), default=0.)
                                       for key in ELBOWS},
            'hand_peak_raw_s': HAND_RATE, 'hand_delta_raw': -HAND_DELTA,
            'thumbs_fixed': True, 'base_target_m': p['base_target_m'],
            'base_interval_s': p['base_interval'],
            'base_planned_peak_m_s': math.dist(p['base_target_m'], (0., 0., 0.))*1.875/(end-start),
            'base_yaw_rate_rad_s': 0., 'base_distance_is_measured': False,
            'physical_start_and_new_amplitude_qualification_required': True,
            'hardware_io_available': False, 'repeats_automatically': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--direction', choices=tuple(PROFILES))
    args = parser.parse_args()
    directions = (args.direction,) if args.direction else tuple(PROFILES)
    print(json.dumps({d: summary(d) for d in directions}, ensure_ascii=False, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
