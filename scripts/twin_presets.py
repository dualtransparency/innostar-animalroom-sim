#!/usr/bin/env python3
"""Semantic FK presets and bounded local-route previews. No physical control.

Routes move a virtual body pose only; they do not inspect obstacles or implement
collision avoidance. Robot observations are copied once at construction and are
never modified. This module imports no device, ROS, process or network API.
"""
import copy
import math

from twin_motion_plan import finite, validate_plan

SPEED_MIN_M_S = .02
SPEED_MAX_M_S = .5
MAX_DT_S = .1
MAX_WAYPOINTS = 256
MAX_PREVIEW_S = 3600.
MAX_COORDINATE_M = 1e6
YAW_RATE_RAD_S = .5


def _step(dx=0., dy=0., yaw=0., arm='none', elbow=0., hand='none', fingers=0., duration=6.):
    return dict(duration_s=duration, dx_m=dx, dy_m=dy, yaw_deg=yaw,
                arm_cue=arm, elbow_delta_deg=elbow, hand_cue=hand, finger_raw_delta=fingers)


def _preset(identifier, title, subtitle, category, steps):
    return dict(id=identifier, title=title, subtitle=subtitle, category=category,
                plan=validate_plan(dict(schema_version=1, intent_zh=title+'：'+subtitle, steps=steps)))


PRESETS = (
    _preset('forward_20cm', '前进 20 厘米', '基础底盘动作，保持双臂和双手姿态。', '基础动作',
            [_step(dx=.20, duration=5.)]),
    _preset('invite_follow', '邀请同行', '双臂与四指招引，向前移动25厘米。', '协同表达',
            [_step(dx=.25, arm='both', elbow=22., hand='both', fingers=-24.)]),
    _preset('yield_left', '向左让行', '左臂示意，向自身左侧平移25厘米。', '协同表达',
            [_step(dy=.25, arm='left', elbow=22., hand='left', fingers=-20.)]),
    _preset('yield_right', '向右让行', '右臂示意，向自身右侧平移25厘米。', '协同表达',
            [_step(dy=-.25, arm='right', elbow=22., hand='right', fingers=-20.)]),
    _preset('pause_signal', '停步示意', '底座保持不动，抬起双前臂后放回。', '社交表达',
            [_step(arm='both', elbow=25., duration=5.)]),
    _preset('keep_distance', '后退保持距离', '双臂简短示意，同时后退25厘米。', '协同表达',
            [_step(dx=-.25, arm='both', elbow=15., hand='both', fingers=-12.)]),
    _preset('diagonal_left', '左前方引导', '左手指示方向，沿左前方斜行约25厘米。', '空间导航',
            [_step(dx=.18, dy=.18, arm='left', elbow=20., hand='left', fingers=-20.)]),
    _preset('diagonal_right', '右前方引导', '右手指示方向，沿右前方斜行约25厘米。', '空间导航',
            [_step(dx=.18, dy=-.18, arm='right', elbow=20., hand='right', fingers=-20.)]),
    _preset('observe_left', '向左转向观察', '底座左转15度，左前臂轻抬。', '空间导航',
            [_step(yaw=15., arm='left', elbow=12., hand='left', fingers=-8.)]),
    _preset('observe_right', '向右转向观察', '底座右转15度，右前臂轻抬。', '空间导航',
            [_step(yaw=-15., arm='right', elbow=12., hand='right', fingers=-8.)]),
    _preset('greet', '双手问候', '原地抬起双前臂，两次四指屈伸示意。', '社交表达',
            [_step(arm='both', elbow=18., hand='both', fingers=-28., duration=4.),
             _step(arm='both', elbow=18., hand='both', fingers=-28., duration=4.)]),
    _preset('greet_right', '右手招呼', '原地抬右前臂，四指屈伸后返回。', '社交表达',
            [_step(arm='right', elbow=25., hand='right', fingers=-32., duration=5.)]),
    _preset('guide_left_then_forward', '左侧绕行引导', '先左移20厘米，再向前25厘米，左手配合示意。', '协同表达',
            [_step(dy=.2, arm='left', elbow=20., hand='left', fingers=-16.),
             _step(dx=.25, arm='left', elbow=20., hand='left', fingers=-24.)]),
    _preset('guide_right_then_forward', '右侧绕行引导', '先右移20厘米，再向前25厘米，右手配合示意。', '协同表达',
            [_step(dy=-.2, arm='right', elbow=20., hand='right', fingers=-16.),
             _step(dx=.25, arm='right', elbow=20., hand='right', fingers=-24.)]),
    _preset('look_both_sides', '左右确认', '先左转12度，再回到起始朝向，两臂依次示意。', '空间导航',
            [_step(yaw=12., arm='left', elbow=15., hand='left', fingers=-12.),
             _step(yaw=-12., arm='right', elbow=15., hand='right', fingers=-12.)]),
)

ROUTES = (
    dict(id='closed_patrol', title='小范围闭合巡游', subtitle='边长25厘米的闭合方形，每圈1米。'),
    dict(id='yield_left', title='左侧礼让巡游', subtitle='先左移，再前进，沿闭合路线返回。'),
    dict(id='yield_right', title='右侧礼让巡游', subtitle='先右移，再前进，沿闭合路线返回。'),
    dict(id='forward_back', title='前进与返回', subtitle='向前30厘米，再沿原路返回。'),
)


def get_preset(identifier):
    for preset in PRESETS:
        if preset['id'] == identifier:
            result = copy.deepcopy(preset)
            result['plan'] = validate_plan(result['plan'])
            return result
    raise ValueError('Unknown motion preset: '+str(identifier))


def _reference(snapshot):
    if not isinstance(snapshot, dict) or not isinstance(snapshot.get('boot_id'), str) or not snapshot['boot_id']:
        raise ValueError('A frozen snapshot with boot identity is required')
    joints = snapshot.get('joint_positions_rad_m', {})
    if (not isinstance(joints, dict) or any(not isinstance(k, str) or not finite(v) or abs(v) > 10000
                                           for k, v in joints.items())):
        raise ValueError('Invalid reference joints')
    base = snapshot.get('base_pose')
    if base is None:
        base = {}
    if not isinstance(base, dict):
        raise ValueError('Reference body pose must be an object or unknown')
    if base.get('valid') is not True:
        xyz, quat, observed = [0., 0., 0.], [1., 0., 0., 0.], False
    else:
        xyz, quat = base.get('xyz'), base.get('quaternion_wxyz')
        if (not isinstance(xyz, (list, tuple)) or len(xyz) != 3
                or not isinstance(quat, (list, tuple)) or len(quat) != 4
                or not all(finite(v) for v in list(xyz)+list(quat))
                or any(abs(v) > 10000 for v in xyz)):
            raise ValueError('Invalid reference body pose')
        norm = math.hypot(*quat)
        if not 1e-12 < norm < 1e6:
            raise ValueError('Invalid reference quaternion')
        xyz, quat, observed = list(xyz), [v/norm for v in quat], True
    return copy.deepcopy(joints), xyz, quat, observed


def _yaw(q):
    w, x, y, z = q
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def make_route_waypoints(identifier, start_snapshot, cycles=1):
    """Rotate local template points by the frozen heading; no world-map claim."""
    if type(cycles) is not int or not 1 <= cycles <= 3:
        raise ValueError('Preview cycles must be an integer from 1 to 3')
    templates = {
        'closed_patrol': [(.25, 0.), (.25, .25), (0., .25), (0., 0.)],
        'yield_left': [(0., .25), (.25, .25), (.25, 0.), (0., 0.)],
        'yield_right': [(0., -.25), (.25, -.25), (.25, 0.), (0., 0.)],
        'forward_back': [(.3, 0.), (0., 0.)],
    }
    if identifier not in templates:
        raise ValueError('Unknown route template: '+str(identifier))
    unused, xyz, quat, unused_observed = _reference(start_snapshot)
    heading = _yaw(quat)
    c, s = math.cos(heading), math.sin(heading)
    return [[xyz[0]+c*x-s*y, xyz[1]+s*x+c*y] for x, y in templates[identifier]*cycles]


class RoutePreview:
    """Bounded virtual waypoint follower; turning and motion both take time.

    Waypoints use absolute XY in the local preview frame. Resource limits are
    256 points and one hour of simulated time; no 3 m path or origin-radius cap.
    A preview alone never grants authorization for physical movement.
    """
    def __init__(self, start_snapshot, waypoints_xy_m, speed_m_s=.12, *, max_duration_s=MAX_PREVIEW_S):
        if not finite(speed_m_s) or not SPEED_MIN_M_S <= speed_m_s <= SPEED_MAX_M_S:
            raise ValueError('Preview speed must be 0.02–0.50 m/s')
        if not finite(max_duration_s) or not 1 <= max_duration_s <= MAX_PREVIEW_S:
            raise ValueError('Preview time limit must be 1–3600 seconds')
        self._joints, self._xyz, self._quat, self._observed = _reference(start_snapshot)
        self._origin = self._xyz[:2]
        if not isinstance(waypoints_xy_m, (list, tuple)) or not 1 <= len(waypoints_xy_m) <= MAX_WAYPOINTS:
            raise ValueError('One to 256 waypoints are required')
        self._points = []
        previous, distance = self._origin, 0.
        for point in waypoints_xy_m:
            if not isinstance(point, (list, tuple)) or len(point) != 2 or not all(finite(v) for v in point):
                raise ValueError('Waypoints need two finite coordinates')
            if any(abs(v) > MAX_COORDINATE_M for v in point):
                raise ValueError('Waypoint exceeds numerical coordinate range')
            leg = math.hypot(point[0]-previous[0], point[1]-previous[1])
            distance += leg
            if not math.isfinite(distance):
                raise ValueError('Nonfinite preview route length')
            if leg > 1e-12:
                self._points.append([float(point[0]), float(point[1])])
                previous = point
        self._total_path = distance
        self._speed, self._limit_s = float(speed_m_s), float(max_duration_s)
        self._elapsed = self._travelled = 0.
        self._index, self._yaw = 0, _yaw(self._quat)
        self._state = 'running' if self._points else 'completed'
        self._reason = 'following_virtual_route' if self._points else 'already_at_goal'
        self._reference = dict(boot_id=start_snapshot['boot_id'],
            captured_monotonic_ns=start_snapshot.get('captured_monotonic_ns'),
            mapping_sha256=start_snapshot.get('mapping_sha256'),
            base_identity=copy.deepcopy((start_snapshot.get('base_pose') or {}).get('identity')))

    def _turn(self, delta):
        w, x, y, z = self._quat
        c, s = math.cos(delta/2), math.sin(delta/2)
        q = [c*w-s*z, c*x-s*y, c*y+s*x, c*z+s*w]
        norm = math.hypot(*q)
        self._quat = [v/norm for v in q]
        self._yaw = math.remainder(self._yaw+delta, 2*math.pi)

    def advance(self, dt_s):
        if not finite(dt_s) or not 0 <= dt_s <= MAX_DT_S:
            raise ValueError('Preview dt must be 0–0.1 seconds; large jumps are rejected')
        if self._state != 'running' or dt_s == 0:
            return self.frame()
        dt = min(dt_s, self._limit_s-self._elapsed)
        self._elapsed += dt
        # A frame may cross a waypoint only with its remaining time budget.
        while dt > 1e-12 and self._index < len(self._points):
            target = self._points[self._index]
            dx, dy = target[0]-self._xyz[0], target[1]-self._xyz[1]
            remaining = math.hypot(dx, dy)
            if remaining < 1e-10:
                self._xyz[:2] = target
                self._index += 1
                continue
            error = math.remainder(math.atan2(dy, dx)-self._yaw, 2*math.pi)
            if abs(error) > 1e-10:
                turn = math.copysign(min(abs(error), YAW_RATE_RAD_S*dt), error)
                self._turn(turn)
                dt = max(0., dt-abs(turn)/YAW_RATE_RAD_S)
                if dt <= 1e-12:
                    break
            step = min(remaining, self._speed*dt)
            self._xyz[0] += dx/remaining*step
            self._xyz[1] += dy/remaining*step
            self._travelled += step
            dt = max(0., dt-step/self._speed)
            if remaining-step < 1e-10:
                self._xyz[:2] = target
                self._index += 1
        if self._index >= len(self._points):
            self._state, self._reason = 'completed', 'all_virtual_waypoints_reached'
        elif self._elapsed >= self._limit_s-1e-10:
            self._state, self._reason = 'stopped', 'preview_time_limit'
        return self.frame()

    def pause(self):
        if self._state == 'running':
            self._state, self._reason = 'paused', 'user_pause'
        return self.status()

    def resume(self):
        if self._state == 'paused':
            self._state, self._reason = 'running', 'following_virtual_route'
        return self.status()

    def stop(self):
        if self._state in ('running', 'paused'):
            self._state, self._reason = 'stopped', 'user_stop'
        return self.status()

    def frame(self):
        return dict(joints=copy.deepcopy(self._joints),
            base_pose=dict(xyz=list(self._xyz), quaternion_wxyz=list(self._quat)),
            preview_only=True, hardware_execution_eligible=False, collision_checked=False)

    def status(self):
        return dict(state=self._state, reason=self._reason,
            progress=min(1., self._travelled/self._total_path) if self._total_path > 1e-12 else 1.,
            path_m=self._travelled, total_path_m=self._total_path,
            remaining_m=max(0., self._total_path-self._travelled), elapsed_s=self._elapsed,
            waypoint_index=self._index, waypoint_count=len(self._points),
            waypoints_xy_m=copy.deepcopy(self._points), origin_xy_m=list(self._origin),
            current_goal_xy_m=list(self._points[self._index]) if self._index < len(self._points) else None,
            speed_m_s=self._speed, max_yaw_rate_rad_s=YAW_RATE_RAD_S,
            max_duration_s=self._limit_s, reference=copy.deepcopy(self._reference),
            reference_base_observed=self._observed,
            reference_base_scope='frozen_local_estimate' if self._observed else 'unobserved_CAD_preview_origin',
            collision_checked=False, obstacle_avoidance_available=False,
            hardware_execution_eligible=False, physical_execution_performed=False,
            mode='local_kinematic_route_preview')
