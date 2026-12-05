#!/usr/bin/env python3
"""四种空间交互候选动作的纯离线轨迹；不导入 ROS/CAN，不代表真机许可。"""
import argparse
import json
import math


# Times are seconds; elbow deltas use native encoders, never CAD coordinates.
# Each pulse is (start, peak, release, end, amplitude). Every limb returns to
# its captured start; the base deliberately stays at its one-way destination.
ACTIONS = {
    'up': {
        'name_zh': '邀请跟随', 'name_en': 'Invite and lead', 'duration_s': 10.7,
        'base_target_m': [0.55, 0., 0.], 'base_interval_s': [3.2, 8.9],
        'arm_pulses_deg': {'can0:4': [(0.5, 2.9, 8.0, 10.4, 45.)],
                           'can1:4': [(0.5, 2.9, 8.0, 10.4, 45.)]},
        'hand_pulses_raw': {'can0': [(3., 3.6, 3.8, 4.4, -32.), (4.8, 5.4, 5.6, 6.2, -32.)],
                            'can1': [(3., 3.6, 3.8, 4.4, -32.), (4.8, 5.4, 5.6, 6.2, -32.)]},
        'cue_zh': '双前臂先抬，双手四指两次邀请，再向前引领。',
    },
    'down': {
        'name_zh': '退让留空间', 'name_en': 'Yield and retreat', 'duration_s': 9.5,
        'base_target_m': [-0.4, 0., 0.], 'base_interval_s': [2.8, 7.5],
        'arm_pulses_deg': {'can0:4': [(0.3, 2.3, 6.7, 9.0, 40.)],
                           'can1:4': [(0.3, 2.3, 6.7, 9.0, 40.)]},
        'hand_pulses_raw': {'can0': [(0.4, 1.2, 1.7, 2.5, -32.)],
                            'can1': [(0.4, 1.2, 1.7, 2.5, -32.)]},
        'cue_zh': '双前臂对称收起，四指轻收后展开，随后后退让出空间。',
    },
    'left': {
        'name_zh': '左侧引导通行', 'name_en': 'Guide to the left', 'duration_s': 10.6,
        'base_target_m': [0., 0.5, 0.], 'base_interval_s': [3.2, 8.5],
        'arm_pulses_deg': {'can0:4': [(0.4, 2.9, 7.8, 10.3, 50.)], 'can1:4': []},
        'hand_pulses_raw': {'can0': [(3., 3.7, 4.0, 4.7, -32.)], 'can1': []},
        'cue_zh': '左前臂先抬、左手一次邀请，再向左侧移引导通行。',
    },
    'right': {
        'name_zh': '右侧示意并入', 'name_en': 'Signal and merge right', 'duration_s': 10.5,
        'base_target_m': [0., -0.45, 0.], 'base_interval_s': [4.1, 8.9],
        'arm_pulses_deg': {'can0:4': [], 'can1:4': [(0.4, 2.6, 8.0, 10.2, 45.)]},
        'hand_pulses_raw': {'can0': [], 'can1': [(2.7, 3.3, 3.5, 4.1, -32.)]},
        'cue_zh': '右前臂先抬、右手示意，停顿给出反应时间后向右并入。',
    },
}


def smooth(u):
    """Minimum-jerk position and derivative with zero endpoint speed/accel."""
    u = min(1., max(0., u))
    # Clamp floating-point roundoff at 0/1, not physical joint targets.
    return min(1., max(0., u**3 * (10. + u * (-15. + 6. * u)))), 30. * u**2 * (1. - u)**2


def _pulse(t, spec):
    start, peak, release, end, amplitude = spec
    if t <= start or t >= end:
        return 0.
    if t < peak:
        return amplitude * smooth((t - start) / (peak - start))[0]
    if t <= release:
        return amplitude
    return amplitude * smooth((end - t) / (end - release))[0]


def sample_action(direction, t):
    """Return a new sample. Negative time holds start; nonfinite time is rejected.

    Hand deltas are continuous floats for offline interpolation; a hardware
    adapter must validate captured raw origins before explicitly quantizing.
    No clipping of native arm limits or raw hand limits is performed here.
    """
    if not isinstance(direction, str) or direction not in ACTIONS:
        raise ValueError('Unknown direction; choose up/down/left/right')
    if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t):
        raise ValueError('Time must be a finite number')
    action = ACTIONS[direction]
    start, end = action['base_interval_s']
    position, derivative = smooth((t - start) / (end - start))
    base = [value * position for value in action['base_target_m']]
    speed = [value * derivative / (end - start) for value in action['base_target_m']]
    arms = {key: math.radians(sum(_pulse(t, pulse) for pulse in pulses))
            for key, pulses in action['arm_pulses_deg'].items()}
    hands = {bus: [0., 0.] + [sum(_pulse(t, pulse) for pulse in pulses)] * 4
             for bus, pulses in action['hand_pulses_raw'].items()}
    done = t >= action['duration_s']
    phase = ('done' if done else 'prepare' if t <= 0. else 'social_cue' if t < start
             else 'base_motion' if t < end else 'return_to_start_pose')
    return {'base_xyz_m': base, 'base_velocity_m_s': speed,
            'arm_delta_rad': arms, 'hand_delta_raw': hands, 'phase': phase, 'done': done}


def plan_summary(direction):
    action = ACTIONS[direction]
    start, end = action['base_interval_s']
    peaks = {key: max((abs(math.radians(p[4])) * 1.875 / min(p[1]-p[0], p[3]-p[2])
                      for p in pulses), default=0.)
             for key, pulses in action['arm_pulses_deg'].items()}
    return {**action, 'arm_planned_peak_rad_s': peaks,
            'base_planned_peak_m_s': math.dist(action['base_target_m'], [0., 0., 0.]) * 1.875 / (end-start),
            'hardware_execution_eligible': False,
            'distance_scope': 'planned displacement only; no measured base odometry'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--direction', choices=tuple(ACTIONS))
    args = parser.parse_args()
    print(json.dumps({d: plan_summary(d) for d in ([args.direction] if args.direction else ACTIONS)},
                     indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
