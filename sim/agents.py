"""Semantic task, global path, localization, navigation, safety and inspection agents.

These agents are deterministic software roles, not language-model agents. Coordinates
are metres in the same world frame used by scene.json and the MuJoCo model.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.ndimage import distance_transform_edt


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Pose:
    x: float
    y: float
    yaw: float

    @property
    def xy(self) -> np.ndarray:
        return np.array([self.x, self.y])


class MapAgent:
    """Project static geometry into an inflated 2-D configuration-space map."""

    def __init__(self, scene: dict[str, Any], resolution: float = .08,
                 robot_radius: float = .43, clearance: float = .06):
        self.scene, self.resolution = scene, resolution
        self.bounds = np.asarray(scene['bounds'], float)
        xmin, ymin, xmax, ymax = self.bounds
        self.shape = (int(math.ceil((ymax-ymin)/resolution))+1,
                      int(math.ceil((xmax-xmin)/resolution))+1)
        self.occupied = np.zeros(self.shape, dtype=bool)
        self.rectangles = []
        for box in scene['boxes']:
            if box.get('dynamic_door'):continue
            if not box.get('collision', True):
                continue
            x, y, z = box['center']
            dx, dy, dz = box['size']
            if z + dz/2 < .15 or z - dz/2 > scene.get('robot_navigation_height', 1.6):
                continue
            rect = (x-dx/2, y-dy/2, x+dx/2, y+dy/2)
            self.rectangles.append(rect)
            c0, r0 = self.cell(rect[:2])
            c1, r1 = self.cell(rect[2:])
            self.occupied[max(r0, 0):min(r1+1, self.shape[0]),
                          max(c0, 0):min(c1+1, self.shape[1])] = True
        self.rectangles = np.asarray(self.rectangles, float).reshape(-1, 4)
        self.distance = distance_transform_edt(~self.occupied)*resolution
        self.blocked = self.distance <= robot_radius + clearance
        self.blocked[[0, -1], :] = True
        self.blocked[:, [0, -1]] = True

    def cell(self, xy) -> tuple[int, int]:
        p = np.rint((np.asarray(xy)-self.bounds[:2])/self.resolution).astype(int)
        return int(p[0]), int(p[1])

    def world(self, cell) -> np.ndarray:
        return self.bounds[:2] + np.asarray(cell)*self.resolution

    def free(self, cell) -> bool:
        x, y = cell
        return (0 <= x < self.shape[1] and 0 <= y < self.shape[0]
                and not self.blocked[y, x])

    def line_free(self, start, end) -> bool:
        start, end = np.asarray(start), np.asarray(end)
        count = max(2, int(np.linalg.norm(end-start)/(self.resolution*.4))+1)
        return all(self.free(self.cell(p)) for p in np.linspace(start, end, count))

    def lidar(self, pose: Pose, angles: np.ndarray, maximum: float = 8.) -> np.ndarray:
        """Ideal planar range sensor; truth enters here only as sensor simulation.

        Static semantic collision proxies supply range returns. This is deliberately
        an idealized sensor: no meshes, glass effects, beam noise or dynamic obstacles.
        """
        if not len(self.rectangles):
            return np.full(len(angles), maximum)
        directions = np.stack((np.cos(angles+pose.yaw), np.sin(angles+pose.yaw)), axis=-1)
        directions = np.where(np.abs(directions) < 1e-9, 1e-9, directions)
        t1 = (self.rectangles[None, :, :2]-pose.xy)/directions[:, None, :]
        t2 = (self.rectangles[None, :, 2:]-pose.xy)/directions[:, None, :]
        near = np.minimum(t1, t2).max(axis=-1)
        far = np.maximum(t1, t2).min(axis=-1)
        valid = (far >= np.maximum(near, 0))
        ranges = np.where(valid, np.maximum(near, 0), maximum).min(axis=1)
        return np.minimum(ranges, maximum)


class PathAgent:
    """8-connected A*, rejecting diagonal corner cutting, then line-of-sight smoothing."""

    def __init__(self, world: MapAgent):
        self.world = world

    def plan(self, start, goal) -> list[np.ndarray]:
        m = self.world
        source, target = m.cell(start), m.cell(goal)
        if not m.free(source) or not m.free(target):
            raise ValueError(f'Navigation endpoint is blocked: start={start}, goal={goal}')
        frontier = [(0., source)]
        cost = {source: 0.}
        parent = {source: None}
        moves = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
        while frontier:
            _, node = heapq.heappop(frontier)
            if node == target:
                break
            for dx, dy in moves:
                nxt = (node[0]+dx, node[1]+dy)
                if not m.free(nxt):
                    continue
                if dx and dy and (not m.free((node[0]+dx, node[1])) or
                                  not m.free((node[0], node[1]+dy))):
                    continue
                edge = math.hypot(dx, dy)
                # Prefer the centre of corridors without changing traversability.
                edge *= 1 + .04/max(m.distance[nxt[1], nxt[0]], .01)
                new = cost[node]+edge
                if new < cost.get(nxt, math.inf):
                    cost[nxt], parent[nxt] = new, node
                    heuristic = math.hypot(nxt[0]-target[0], nxt[1]-target[1])
                    heapq.heappush(frontier, (new+heuristic, nxt))
        if target not in parent:
            raise ValueError(f'No collision-free route from {start} to {goal}')
        chain, node = [], target
        while node is not None:
            chain.append(m.world(node))
            node = parent[node]
        chain.reverse()
        chain[0], chain[-1] = np.asarray(start), np.asarray(goal)
        smooth, i = [chain[0]], 0
        while i < len(chain)-1:
            j = len(chain)-1
            while j > i+1 and not m.line_free(chain[i], chain[j]):
                j -= 1
            smooth.append(chain[j])
            i = j
        return smooth


class TaskAgent:
    """Nearest cage first; visit the tier nearest the CURRENT elevator height first."""

    def __init__(self, scene: dict[str, Any], start, first_room=None):
        grouped={}
        for t in scene['inspection_targets']:grouped.setdefault(t['cage_id'],[]).append(t)
        remaining=list(grouped.values())
        if first_room and first_room not in {g[0]['room_id'] for g in remaining}:
            raise ValueError(f'First room {first_room} is not in the selected task scope')
        self.targets = []
        current = np.asarray(start[:2])
        current_height=.7
        active_room=None
        while remaining:
            available={g[0]['room_id'] for g in remaining}
            if active_room not in available:
                room_doors={r['id']:np.asarray(r['door']) for r in scene.get('rooms',[])}
                for g in remaining:room_doors.setdefault(g[0]['room_id'],np.asarray(g[0]['approach'][:2]))
                active_room=first_room if not self.targets and first_room else min(sorted(available),key=lambda rid:np.linalg.norm(room_doors[rid]-current))
                candidates=[i for i,g in enumerate(remaining) if g[0]['room_id']==active_room]
                def bay(i):
                    suffix=remaining[i][0]['cage_id'].rsplit('-',1)[-1]
                    return int(suffix) if suffix.isdigit() else 0
                first_bay=min(map(bay,candidates))
                candidates=[i for i in candidates if bay(i)==first_bay]
            else:candidates=[i for i,g in enumerate(remaining) if g[0]['room_id']==active_room]
            index = min(candidates, key=lambda i:
                        np.linalg.norm(np.asarray(remaining[i][0]['approach'][:2])-current))
            group=remaining.pop(index)
            group.sort(key=lambda t:abs(t.get('position',[0,0,current_height])[2]-current_height))
            for target in group:
                self.targets.append(target)
                current=np.asarray(target['approach'][:2])
                current_height=target.get('position',[0,0,current_height])[2]


class LocalizationAgent:
    """Differential wheel odometry corrected by likelihood-field scan matching.

    No world pose is accepted by update_odometry/correct_scan. Initial pose is a
    configured spawn prior (not global localization or kidnapped-robot recovery).
    """

    def __init__(self, spawn, wheel_radius=.1, track=.55):
        self.pose = Pose(*map(float, spawn))
        self.wheel_radius, self.track = wheel_radius, track
        self.previous = None

    def update_odometry(self, wheel_positions):
        positions = np.asarray(wheel_positions)
        if self.previous is not None:
            left, right = (positions-self.previous)*self.wheel_radius
            advance, turn = (left+right)/2, (right-left)/self.track
            self.pose.x += advance*math.cos(self.pose.yaw+turn/2)
            self.pose.y += advance*math.sin(self.pose.yaw+turn/2)
            self.pose.yaw = wrap(self.pose.yaw+turn)
        self.previous = positions.copy()

    def correct_scan(self, world: MapAgent, angles, ranges, maximum=8.):
        valid = ranges < maximum-.05
        if np.count_nonzero(valid) < 6:
            return
        angles, ranges = angles[valid], ranges[valid]
        origin = self.pose
        best, best_score = origin, math.inf
        for dx in (-.04, 0., .04):
            for dy in (-.04, 0., .04):
                for da in (-.018, 0., .018):
                    x, y, yaw = origin.x+dx, origin.y+dy, origin.yaw+da
                    points = np.stack((x+ranges*np.cos(angles+yaw),
                                       y+ranges*np.sin(angles+yaw)), axis=-1)
                    cells = np.rint((points-world.bounds[:2])/world.resolution).astype(int)
                    inside = ((cells[:, 0] >= 0) & (cells[:, 0] < world.shape[1]) &
                              (cells[:, 1] >= 0) & (cells[:, 1] < world.shape[0]))
                    residual = np.full(len(points), .5)
                    residual[inside] = world.distance[cells[inside, 1], cells[inside, 0]]
                    score = np.mean(np.minimum(residual, .5)**2) + .02*(dx*dx+dy*dy+da*da)
                    if score < best_score:
                        best, best_score = Pose(x, y, wrap(yaw)), score
        self.pose = best


class NavigationAgent:
    """Waypoint pursuit with heading alignment and a bounded differential twist."""

    def __init__(self, path, goal_yaw, speed=.35):
        self.path = list(path)
        self.index = 1 if len(path) > 1 else 0
        self.goal_yaw, self.speed = goal_yaw, speed
        self.position_acquired = False

    def command(self, pose: Pose) -> tuple[float, float, bool]:
        while self.index < len(self.path)-1 and np.linalg.norm(self.path[self.index]-pose.xy) < .08:
            self.index += 1
        target = self.path[self.index]
        delta = target-pose.xy
        distance = np.linalg.norm(delta)
        # Arrival/release hysteresis prevents millimetre odometry corrections or
        # wheel compliance during gimbal motion from restarting a 30s dwell.
        if self.index == len(self.path)-1:
            if distance < .10:self.position_acquired=True
            elif distance > .18:self.position_acquired=False
        at_position = self.index == len(self.path)-1 and self.position_acquired
        if at_position:
            if self.goal_yaw is None:
                return 0., 0., True
            error = wrap(self.goal_yaw-pose.yaw)
            return 0., float(np.clip(1.8*error, -.7, .7)), abs(error) < .075
        error = wrap(math.atan2(delta[1], delta[0])-pose.yaw)
        omega = float(np.clip(2.3*error, -.9, .9))
        velocity = min(self.speed, .9*distance)*max(0., math.cos(error))
        if abs(error) > .50:
            velocity = 0.
        return velocity, omega, False


class SafetyAgent:
    """Independent forward range stop and speed limit; never clears blocked paths."""

    def __init__(self, stop_distance=.48):
        self.stop_distance = stop_distance
        self.stops = 0

    def filter(self, velocity, omega, angles, ranges):
        forward = ranges[np.abs(angles) < .30]
        if velocity > 0 and len(forward) and min(forward) < self.stop_distance:
            self.stops += 1
            return 0., 0.
        return velocity, omega


class InspectionAgent:
    """Record one visit per semantic compartment, with explicit sensing limitations."""

    def __init__(self):
        self.records = []

    def record(self, target, time, estimated_pose, position_error, yaw_error):
        self.records.append({
            'target_id': target['id'], 'room_id': target['room_id'],
            'cage_id': target['cage_id'], 'compartment_id': target['compartment_id'],
            'status': 'viewpoint_reached', 'simulation_time_s': round(float(time), 3),
            'estimated_pose': [estimated_pose.x, estimated_pose.y, estimated_pose.yaw],
            'evaluation_position_error_m': float(position_error),
            'evaluation_yaw_error_rad': float(yaw_error),
            'animal_health_assessed': False,
            'note': 'Navigation viewpoint visit only; no animal image or health classifier.'})
