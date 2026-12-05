"""Offline Dengo animal-room missions. No robot, ROS, IPC or device interface.

The same semantic plan can later be adapted to a physical executor, but these
plans and their results explicitly remain simulation-only. Door movement is a
synthetic kinematic animation. Dwell is a simulated observation, never evidence
of real sensing, animal health, calibrated visibility or dynamic feasibility.
"""
from __future__ import annotations

import copy
from bisect import bisect_right
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
UPSTREAM = ROOT / 'external/innostar-animalroom-sim'
UPSTREAM_REVISION = '10c19679c8c9ff21efa1e45ae65de66c75efb38b'
SCENARIOS = ('monkey', 'dog', 'lab')
MAX_DT_S = .1
MAX_SPEED_M_S = .25
YAW_RATE_RAD_S = .5
STEER_RATE_RAD_S = 1.2  # Visual CAD kinematics, not a measured steering servo limit.
CAMERA_HEIGHT_M = 1.7483
CAMERA_FOV_DEG = 70.
RADIUS_M, CLEARANCE_M = .45, .06
_AGENTS = None
_SCENE_CACHE = {}


def _cad_wheel_geometry():
    """Read the four visual module origins/radii; do not use native motor IDs."""
    path = ROOT/'URDF/mobile_robot_original/mujoco/scene_floating.xml'
    raw = path.read_bytes()
    xml = ET.fromstring(raw)
    bodies = {b.get('name'):b for b in xml.iter('body') if b.get('name')}
    modules = {}
    for name in ('front_left', 'front_right', 'rear_left', 'rear_right'):
        steer, wheel = bodies[name+'_steer_link'], bodies[name+'_wheel_link']
        steering_joint, rolling_joint = steer.find('joint'), wheel.find('joint')
        if (steering_joint.get('name') != name+'_steer_joint'
                or rolling_joint.get('name') != name+'_wheel_joint'
                or list(map(float, steering_joint.get('axis', '').split())) != [0.,0.,1.]
                or list(map(float, rolling_joint.get('axis', '').split())) != [0.,1.,0.]):
            raise ValueError('Unsupported CAD wheel axes; review visual 4WS mapping')
        for body in (steer, wheel):
            if list(map(float, body.get('quat', '1 0 0 0').split())) != [1.,0.,0.,0.]:
                raise ValueError('Rotated CAD wheel frame requires explicit 4WS mapping')
        xy = list(map(float, steer.get('pos').split()))[:2]
        proxy = next(g for g in wheel.findall('geom') if g.get('name') == name+'_wheel_link_proxy')
        radius = float(proxy.get('size').split()[0])
        if len(xy) != 2 or radius <= 0 or not all(_finite(v) for v in xy+[radius]):
            raise ValueError('Invalid visual CAD wheel geometry')
        modules[name] = dict(xy_m=xy, radius_m=radius,
                             steer_joint=name+'_steer_joint', wheel_joint=name+'_wheel_joint')
    return dict(source='CAD_display_kinematics', physically_calibrated=False,
                model_sha256=hashlib.sha256(raw).hexdigest(), modules=modules,
                steering_rate_rad_s=STEER_RATE_RAD_S)


def _visual_wheel_targets(geometry, steering, vx, wz):
    """Orient each wheel along local v + omega cross r, choosing short steering."""
    targets = {}
    for module in geometry['modules'].values():
        x, y = module['xy_m']
        vx_wheel, vy_wheel = vx-wz*y, wz*x
        heading = math.atan2(vy_wheel, vx_wheel)
        key = module['steer_joint']
        previous = steering[key]
        options = [previous+_wrap(heading-previous), previous+_wrap(heading+math.pi-previous)]
        targets[key] = min(options, key=lambda angle: abs(angle-previous))
    return targets


def _visual_wheel_travel(geometry, steering, dx, yaw_delta):
    travel = {}
    for module in geometry['modules'].values():
        x, y = module['xy_m']
        angle = steering[module['steer_joint']]
        # Signed arc/translation travel along the selected rolling direction.
        travel[module['wheel_joint']] = ((dx-yaw_delta*y)*math.cos(angle)
                                         + yaw_delta*x*math.sin(angle))
    return travel


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def _hash(value):
    return hashlib.sha256(_canonical(value).encode()).hexdigest()


def _vector(value, count, label):
    if not isinstance(value, (list, tuple)) or len(value) != count or not all(_finite(x) and abs(x) < 1e5 for x in value):
        raise ValueError('Invalid '+label)
    return [float(x) for x in value]


def _wrap(value):
    return (value+math.pi) % (2*math.pi)-math.pi


def _agents():
    global _AGENTS
    if _AGENTS is None:
        path = UPSTREAM / 'sim/agents.py'
        spec = importlib.util.spec_from_file_location('_dengo_animalroom_planning_agents', path)
        if spec is None or spec.loader is None:
            raise ValueError('Animal-room planning source is unavailable')
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        _AGENTS = module
    return _AGENTS


def _load_scene(scenario):
    """Cache parsing, while hashing source bytes on every validation/planning read."""
    if scenario not in SCENARIOS:
        raise ValueError('Choose lab, monkey or dog')
    if scenario == 'lab':
        from facility_lab_scene import lab_resources
        path = lab_resources()['scene']
        return _read_scene_projection(scenario, path)
    from animalroom_provenance import read_revision
    head = read_revision(UPSTREAM)
    if head != UPSTREAM_REVISION:
        raise ValueError('Animal-room revision changed; review the integration before planning')
    path = UPSTREAM / ('assets/scene.json' if scenario == 'monkey' else 'assets/dogroom/scene.json')
    return _read_scene_projection(scenario, path)


def _read_scene_projection(scenario, path):
    """Hash and compact a local semantic file without model or device access."""
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    signature = (str(path), digest)
    cached = _SCENE_CACHE.get(scenario)
    if cached is not None and cached[0] == signature:
        return cached[1], cached[2]
    full = json.loads(raw)
    # The tens of thousands of decorative mesh parts do not enter any planner.
    # Keep a small internal read-only-by-convention projection, not a second CAD scene.
    scene = {key:full[key] for key in ('bounds', 'robot_spawn', 'robot_navigation_height',
             'boxes', 'doors', 'rooms', 'inspection_targets', 'config', 'task_targets') if key in full}
    _SCENE_CACHE[scenario] = (signature, scene, digest)
    return scene, digest


def candidate_view(target):
    """Estimated vertical visibility at the CAD camera, NOT calibrated reachability."""
    position = _vector(target.get('position'), 3, 'target position')
    approach = _vector(target.get('approach'), 3, 'target approach')
    distance = math.hypot(position[0]-approach[0], position[1]-approach[1])
    elevation = math.degrees(math.atan2(position[2]-CAMERA_HEIGHT_M, distance))
    return dict(candidate_visible=distance > .05 and abs(elevation) <= CAMERA_FOV_DEG/2-2.,
                proxy_elevation_deg=elevation, horizontal_distance_m=distance,
                camera_height_m=CAMERA_HEIGHT_M, vertical_fov_deg=CAMERA_FOV_DEG,
                source='CAD_fixed_camera_proxy', calibrated=False, occlusion_verified=False)


def list_targets(scenario):
    scene, _ = _load_scene(scenario)
    targets = _agents().TaskAgent(scene, scene['robot_spawn']).targets
    rows = []
    for target in targets:
        row = copy.deepcopy(target)
        row.update(candidate_view(target))
        row['tier'] = 'upper' if '-U-' in target.get('compartment_id', '') else 'lower'
        row['title'] = f"{target['room_id']} · {target['compartment_id']}"
        rows.append(row)
    return rows


def _door_local(door, xy):
    yaw = float(door.get('inward_yaw_rad', 0.))
    dx, dy = xy[0]-door['center'][0], xy[1]-door['center'][1]
    return math.cos(yaw)*dx+math.sin(yaw)*dy, -math.sin(yaw)*dx+math.cos(yaw)*dy


def _sweep_clear(door, xy):
    x, y = _door_local(door, xy)
    # Upstream simulated swept zone. Physical Dengo clearances are unverified.
    return not (-.60 <= x <= 2.00 and -1.225 <= y <= 1.225)


def _crossed_doors(scene, path):
    crossed = []
    for a, b in zip(path, path[1:]):
        hits = []
        for door in scene.get('doors', []):
            aa, bb = _door_local(door, a), _door_local(door, b)
            if abs(bb[0]-aa[0]) < 1e-9:
                continue
            fraction = -aa[0]/(bb[0]-aa[0])
            if 0 <= fraction <= 1 and abs(aa[1]+fraction*(bb[1]-aa[1])) < .9:
                hits.append((fraction, door))
        for _, door in sorted(hits, key=lambda item: item[0]):
            if not any(old['id'] == door['id'] for old in crossed):
                crossed.append(door)
    return crossed


def normalize_obstacles(obstacles):
    """Explicit simulated circular obstacles; never substitutes for measured data."""
    if obstacles is None:
        return []
    if not isinstance(obstacles, (list, tuple)) or len(obstacles)>64:
        raise ValueError('Expected at most 64 simulated circle obstacles')
    result=[];seen=set()
    for obstacle in obstacles:
        if not isinstance(obstacle,dict) or set(obstacle)!={'id','x','y','radius_m'}:
            raise ValueError('Obstacle needs id, x, y and radius_m')
        name=obstacle['id']
        if (not isinstance(name,str) or not 1<=len(name)<=80 or name in seen
                or any(ord(c)<32 for c in name)):
            raise ValueError('Invalid or duplicate simulated obstacle ID')
        if (not all(_finite(obstacle[k]) for k in ('x','y','radius_m'))
                or max(abs(obstacle['x']),abs(obstacle['y']))>1e5
                or not .01<=obstacle['radius_m']<=5):
            raise ValueError('Invalid simulated obstacle geometry')
        seen.add(name)
        result.append(dict(id=name,x=float(obstacle['x']),y=float(obstacle['y']),radius_m=float(obstacle['radius_m'])))
    return sorted(result,key=lambda row:row['id'])


def obstacle_blocks_segment(a,b,obstacle,*,margin=RADIUS_M+CLEARANCE_M):
    dx,dy=b[0]-a[0],b[1]-a[1]
    length2=dx*dx+dy*dy
    u=0. if length2<1e-12 else max(0.,min(1.,((obstacle['x']-a[0])*dx+(obstacle['y']-a[1])*dy)/length2))
    return math.hypot(a[0]+u*dx-obstacle['x'],a[1]+u*dy-obstacle['y'])<=obstacle['radius_m']+margin


def _apply_obstacles(world,obstacles):
    if not obstacles:return
    import numpy as np
    rows,cols=np.indices(world.shape)
    xs=world.bounds[0]+cols*world.resolution;ys=world.bounds[1]+rows*world.resolution
    # Half a grid diagonal covers cell-rounding uncertainty in line_free().
    padding=RADIUS_M+CLEARANCE_M+world.resolution/math.sqrt(2)
    for obstacle in obstacles:
        world.blocked |= (xs-obstacle['x'])**2+(ys-obstacle['y'])**2 <= (obstacle['radius_m']+padding)**2


def plan_inspection(scenario, target_id, *, start_pose=None, speed=.2, dwell_s=10.,
                    gesture=True, initial_door_fractions=None, obstacles=None,
                    initial_steering_rad=None):
    """Plan one map-fixed cage visit. Does not compile any physical commands."""
    if not _finite(speed) or not .02 <= speed <= MAX_SPEED_M_S:
        raise ValueError('Simulation speed must be 0.02–0.25 m/s')
    if not _finite(dwell_s) or not 1 <= dwell_s <= 60:
        raise ValueError('Observation duration must be 1–60 seconds')
    if type(gesture) is not bool:
        raise ValueError('Gesture must be boolean')
    scene, scene_sha = _load_scene(scenario)
    target = next((copy.deepcopy(t) for t in scene['inspection_targets'] if t['id'] == target_id), None)
    if target is None:
        raise ValueError('Unknown cage observation target')
    view = candidate_view(target)
    if not view['candidate_visible']:
        raise ValueError('Target is outside the fixed-camera proxy view; choose an upper tier. Lift/gimbal are not enabled.')
    start = _vector(scene['robot_spawn'] if start_pose is None else start_pose, 3, 'start pose')
    start[2] = _wrap(start[2])
    goal = _vector(target['approach'], 3, 'approach pose')
    goal[2] = math.atan2(target['position'][1]-goal[1], target['position'][0]-goal[0])
    world = _agents().MapAgent(scene, robot_radius=RADIUS_M, clearance=CLEARANCE_M)
    obstacles=normalize_obstacles(obstacles)
    _apply_obstacles(world,obstacles)
    path = [list(map(float, p)) for p in _agents().PathAgent(world).plan(start[:2], goal[:2])]
    if not all(world.line_free(a, b) for a, b in zip(path, path[1:])):
        raise ValueError('Smoothed path intersects the static inflated map')
    if len(path) > 512:
        raise ValueError('Route exceeds this single-target preview budget')
    all_doors = {d['id']: d for d in scene.get('doors', [])}
    initial = {} if initial_door_fractions is None else dict(initial_door_fractions)
    if any(k not in all_doors or not _finite(v) or not 0 <= v <= 1 for k, v in initial.items()):
        raise ValueError('Invalid simulated door state')
    crossed = _crossed_doors(scene, path)
    for door in crossed:
        initial.setdefault(door['id'], 0.)
    stages, current = [], list(start)
    wheel_geometry = _cad_wheel_geometry()
    steering = {module['steer_joint']:0. for module in wheel_geometry['modules'].values()}
    supplied={} if initial_steering_rad is None else dict(initial_steering_rad)
    if any(k not in steering or not _finite(v) or abs(v)>math.pi*4 for k,v in supplied.items()):
        raise ValueError('Invalid initial visual steering angles')
    steering.update(supplied)
    initial_steering=dict(steering)

    def stage(kind, duration, **extra):
        stages.append(dict(kind=kind, duration_s=float(duration), start_pose_xyyaw=list(current),
                           target_pose_xyyaw=list(current), **extra))

    def presteer(vx, wz):
        targets = _visual_wheel_targets(wheel_geometry, steering, vx, wz)
        change = max(abs(targets[k]-steering[k]) for k in targets)
        if change > 1e-9:
            stage('presteer', change*math.pi/(2*STEER_RATE_RAD_S),
                  steering_start_rad=dict(steering), steering_target_rad=targets)
        steering.update(targets)

    for door in crossed:
        before = initial[door['id']]
        if before < 1:
            if not _sweep_clear(door, start[:2]):
                raise ValueError('Simulated start lies in '+door['id']+' swing zone; choose a clear start')
            stage('door_open', 3.5*(1-before), door_id=door['id'], from_fraction=before, to_fraction=1.)

    distance = 0.
    for a, b in zip(path, path[1:]):
        length = math.dist(a, b)
        if length < 1e-9:
            continue
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
        turn = _wrap(heading-current[2])
        if abs(turn) > 1e-8:
            presteer(0., math.copysign(1.,turn))
            stage('turn', abs(turn)*math.pi/(2*YAW_RATE_RAD_S), yaw_delta_rad=turn,
                  wheel_travel_m=_visual_wheel_travel(wheel_geometry,steering,0.,turn))
            current[2] += turn
            stages[-1]['target_pose_xyyaw'] = list(current)
        presteer(1.,0.)
        stage('navigate', length*math.pi/(2*speed), distance_m=length,
              wheel_travel_m=_visual_wheel_travel(wheel_geometry,steering,length,0.))
        current[:2] = b
        stages[-1]['target_pose_xyyaw'] = list(current)
        distance += length
    turn = _wrap(goal[2]-current[2])
    if abs(turn) > 1e-8:
        presteer(0.,math.copysign(1.,turn))
        stage('aim', abs(turn)*math.pi/(2*YAW_RATE_RAD_S), yaw_delta_rad=turn,
              wheel_travel_m=_visual_wheel_travel(wheel_geometry,steering,0.,turn))
        current[2] += turn
        stages[-1]['target_pose_xyyaw'] = list(current)
    presteer(1.,0.)
    for door in crossed:
        if _sweep_clear(door, goal[:2]):
            stage('door_close', 3.5, door_id=door['id'], from_fraction=1., to_fraction=0.)
        else:
            stage('door_held_open', .1, door_id=door['id'], reason='target_inside_simulated_swing_zone')
    stage('settle', 1.)
    if gesture:
        stage('gesture', 4., cue='right_elbow_four_fingers', elbow_deg=20., finger_rad=.22)
    stage('observe', dwell_s)
    plan = dict(schema_version=1, kind='dengo_inspection_mission', source='simulation',
                hardware_execution_eligible=False, scenario=scenario, source_revision=UPSTREAM_REVISION,
                scene_sha256=scene_sha, planner_sha256=hashlib.sha256((UPSTREAM/'sim/agents.py').read_bytes()).hexdigest(),
                map_frame='animalroom/'+scenario, target=target, start_pose_xyyaw=start,
                goal_pose_xyyaw=goal, speed_m_s=float(speed), dwell_s=float(dwell_s), gesture=gesture,
                initial_door_fractions=initial, crossed_door_ids=[d['id'] for d in crossed],
                dynamic_obstacles=obstacles, initial_steering_rad=initial_steering,
                visual_4ws_geometry=wheel_geometry,
                door_policy='synthetic_open_before_depart_close_when_clear',
                waypoints_xy_m=path, stages=stages, distance_m=distance,
                duration_s=sum(s['duration_s'] for s in stages), observation_view=view,
                validation=dict(static_inflated_path_checked=True, radius_m=RADIUS_M, clearance_m=CLEARANCE_M,
                    robot_collision_checked=False, swept_arm_collision_checked=False, dynamics_checked=False,
                    real_map_alignment_verified=False, physical_sensor_visibility_verified=False),
                limitations=['Kinematic simulation only; no physical commands',
                    'Static design map and synthetic doors, not surveyed live obstacles',
                    'CAD camera view is uncalibrated; occlusion and real sensing unverified',
                    'Optional gesture is visual only; no lift or gimbal movement'])
    if plan['duration_s'] > 3600:
        raise ValueError('Single-target mission exceeds one simulated hour')
    plan['plan_hash'] = _hash(plan)
    return plan


def validate_plan(plan):
    if not isinstance(plan, dict) or plan.get('kind') != 'dengo_inspection_mission' or plan.get('schema_version') != 1:
        raise ValueError('Expected versioned offline inspection mission')
    clean = copy.deepcopy(plan)
    digest = clean.pop('plan_hash', None)
    if digest != _hash(clean):
        raise ValueError('Mission content hash mismatch')
    try:
        expected = plan_inspection(plan['scenario'], plan['target']['id'], start_pose=plan['start_pose_xyyaw'],
                                   speed=plan['speed_m_s'], dwell_s=plan['dwell_s'], gesture=plan['gesture'],
                                   initial_door_fractions=plan['initial_door_fractions'],
                                   obstacles=plan['dynamic_obstacles'],initial_steering_rad=plan['initial_steering_rad'])
    except (KeyError, TypeError) as exc:
        raise ValueError('Incomplete offline mission') from exc
    if _canonical(plan) != _canonical(expected):
        raise ValueError('Mission differs from current scene/planner; replan before simulation')
    return copy.deepcopy(expected)


def summary(plan):
    return dict(title=f"{plan['target']['room_id']} · {plan['target']['compartment_id']}",
                target_id=plan['target']['id'], room_id=plan['target']['room_id'],
                distance_m=plan['distance_m'], duration_s=plan['duration_s'], stage_count=len(plan['stages']),
                view_assumption=copy.deepcopy(plan['observation_view']), source='simulation',
                hardware_execution_eligible=False)


def _storage_path(path):
    path = Path(path).expanduser().resolve()
    if any(path == blocked or blocked in path.parents for blocked in map(Path, ('/run', '/dev', '/proc', '/sys'))):
        raise ValueError('Simulation artifacts must not be written to runtime/device directories')
    return path


def _write_json(path, value, *, compact=False):
    path = _storage_path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name+'.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=None if compact else 2,
                                   separators=(',', ':') if compact else None, allow_nan=False)+'\n')
    temporary.replace(path)
    return path


def save_plan(path, plan):
    return _write_json(path, validate_plan(plan))


def load_plan(path):
    path = _storage_path(path)
    if path.stat().st_size > 1024*1024:
        raise ValueError('Mission artifact exceeds 1 MiB')
    return validate_plan(json.loads(path.read_text()))


def cad_reference_joints():
    """Only CAD reference values; never reads live telemetry."""
    path = ROOT/'URDF/mobile_robot_original'
    slaves = {m['joint'] for m in json.loads((path/'config/hand_mimic.json').read_text())}
    return {j.get('name'): float(j.get('ref', 0.))
            for j in ET.parse(path/'mujoco/scene_floating.xml').iter('joint')
            if j.get('name') and j.get('type') != 'free' and j.get('name') not in slaves}


class InspectionRun:
    """Deterministic, pausable kinematic replay with separate simulated results."""
    def __init__(self, plan, initial_joints=None, result_dir=None):
        self._initialize(validate_plan(plan), initial_joints, result_dir)

    @classmethod
    def _from_validated_plan(cls, plan, initial_joints=None, result_dir=None):
        """Internal reuse only: caller has just generated/validated this owned plan."""
        obj = cls.__new__(cls)
        obj._initialize(copy.deepcopy(plan), initial_joints, result_dir)
        return obj

    def _initialize(self, plan, initial_joints, result_dir):
        self.plan = plan
        cad = cad_reference_joints()
        self.initial_joints = cad if initial_joints is None else dict(initial_joints)
        if any(not isinstance(k, str) or k not in cad or not _finite(v) for k, v in self.initial_joints.items()):
            raise ValueError('Invalid CAD reference joints')
        self.state, self.elapsed_s = 'running', 0.
        self.run_id = 'sim-'+uuid.uuid4().hex[:16]
        self.run_dir = None if result_dir is None else _storage_path(result_dir)/self.run_id
        self.result_path = None if self.run_dir is None else self.run_dir/'result.json'
        self._last_checkpoint_stage = None
        self._compile_timeline()
        self._checkpoint()

    def _compile_timeline(self):
        """Precompute immutable stage prefixes; each frame samples one stage only."""
        self._stage_ends, self._stage_prefixes = [], []
        self._sample_time, self._sample_value = None, None
        joints = dict(self.initial_joints)
        joints.update(self.plan['initial_steering_rad'])
        doors = dict(self.plan['initial_door_fractions'])
        modules = self.plan['visual_4ws_geometry']['modules'].values()
        wheel_radii = {m['wheel_joint']:m['radius_m'] for m in modules}
        for name in wheel_radii:joints.setdefault(name, 0.)
        elapsed = 0.
        for stage in self.plan['stages']:
            self._stage_prefixes.append((elapsed, dict(joints), dict(doors)))
            elapsed += stage['duration_s']
            self._stage_ends.append(elapsed)
            if stage['kind'] in ('door_open', 'door_close'):
                doors[stage['door_id']] = stage['to_fraction']
            if stage['kind'] == 'presteer':joints.update(stage['steering_target_rad'])
            for name, travel in stage.get('wheel_travel_m', {}).items():
                joints[name] += travel/wheel_radii[name]
        self._wheel_radii = wheel_radii

    @property
    def door_fractions(self):
        return dict(self._sample()[2])

    def _sample(self):
        if self._sample_time == self.elapsed_s:return self._sample_value
        index = min(bisect_right(self._stage_ends, self.elapsed_s), len(self._stage_ends)-1)
        start, initial_joints, initial_doors = self._stage_prefixes[index]
        stage = self.plan['stages'][index]
        elapsed = self.elapsed_s-start
        fraction = min(1., max(0., elapsed/stage['duration_s']))
        blend = .5-.5*math.cos(math.pi*fraction)
        a, b = stage['start_pose_xyyaw'], stage['target_pose_xyyaw']
        pose = [a[i]+(b[i]-a[i])*blend for i in range(3)]
        joints, doors = dict(initial_joints), dict(initial_doors)
        if stage['kind'] in ('door_open', 'door_close'):
            doors[stage['door_id']] = stage['from_fraction']+(stage['to_fraction']-stage['from_fraction'])*blend
        if stage['kind'] == 'presteer':
            for key, target in stage['steering_target_rad'].items():
                begin = stage['steering_start_rad'][key]
                joints[key] = begin+(target-begin)*blend
        for key, travel in stage.get('wheel_travel_m', {}).items():
            joints[key] += travel*blend/self._wheel_radii[key]
        if stage['kind'] == 'gesture' and 0 < fraction < 1:
            lift = math.sin(math.pi*fraction)**2
            joints['openarm_right_joint4'] = joints.get('openarm_right_joint4', 0.)-math.radians(stage['elbow_deg'])*lift
            for finger in ('index', 'middle', 'ring', 'pinky'):
                key = 'rh_'+finger+'_mcp_pitch'
                joints[key] = joints.get(key, 0.)+stage['finger_rad']*lift
        frame = dict(joints=joints, base_pose=dict(xyz=[pose[0], pose[1], 0.],
                     quaternion_wxyz=[math.cos(pose[2]/2), 0., 0., math.sin(pose[2]/2)]))
        self._sample_time = self.elapsed_s
        self._sample_value = frame, (index, fraction, elapsed), doors
        return self._sample_value

    def frame(self):
        frame = self._sample()[0]
        return dict(joints=dict(frame['joints']), base_pose={k:list(v) for k,v in frame['base_pose'].items()})

    def status(self):
        _, (index, fraction, local_elapsed), doors = self._sample()
        stage = self.plan['stages'][index]
        observed = min(self.plan['dwell_s'], local_elapsed) if stage['kind'] == 'observe' else 0.
        if self.state == 'completed':
            observed = self.plan['dwell_s']
        return dict(state=self.state, stage=stage['kind'], stage_index=index,
                    stage_progress=fraction, elapsed_s=self.elapsed_s, duration_s=self.plan['duration_s'],
                    progress=min(1., self.elapsed_s/self.plan['duration_s']),
                    observation_elapsed_s=observed, target_id=self.plan['target']['id'],
                    room_id=self.plan['target']['room_id'], door_fractions=dict(doors),
                    result_path=str(self.result_path) if self.result_path else None,
                    source='simulation', hardware_execution_eligible=False)

    def advance(self, dt):
        if not _finite(dt) or dt < 0:
            raise ValueError('Simulation time step must be finite and nonnegative')
        if self.state != 'running':
            return self.frame()
        self.elapsed_s = min(self.plan['duration_s'], self.elapsed_s+min(dt, MAX_DT_S))
        if self.elapsed_s >= self.plan['duration_s']-1e-9:
            self.elapsed_s, self.state = self.plan['duration_s'], 'completed'
        stage = self.status()['stage_index']
        if stage != self._last_checkpoint_stage or self.state == 'completed':
            self._checkpoint()
        return self.frame()

    def pause(self):
        if self.state == 'running':
            self.state = 'paused'
            self._checkpoint()

    def resume(self):
        if self.state == 'paused':
            self.state = 'running'
            self._checkpoint()

    def stop(self):
        if self.state in ('running', 'paused'):
            self.state = 'stopped'
            self._checkpoint()

    def result(self):
        return dict(schema_version=1, kind='dengo_simulated_inspection_result', source='simulation',
                    run_id=self.run_id, plan_hash=self.plan['plan_hash'], scenario=self.plan['scenario'],
                    target=copy.deepcopy(self.plan['target']), status=self.status(),
                    final_frame=self.frame(), simulated_dwell_completed=self.state == 'completed',
                    measured_sensor_data=False, physical_inspection_verified=False,
                    image_capture_available=False, animal_health_assessed=False,
                    hardware_execution_eligible=False, validation=copy.deepcopy(self.plan['validation']),
                    observation_view=copy.deepcopy(self.plan['observation_view']),
                    limitations=list(self.plan['limitations']))

    def _checkpoint(self):
        self._last_checkpoint_stage = self.status()['stage_index']
        if self.run_dir is None:
            return
        if not (self.run_dir/'mission.json').exists():
            _write_json(self.run_dir/'mission.json', self.plan)
        result = self.result()
        _write_json(self.run_dir/'checkpoint.json', result, compact=True)
        if self.state in ('completed', 'stopped'):
            _write_json(self.result_path, result)


def sample_preview(plan, elapsed_s, initial_joints=None):
    """Seek a separate local replay. No running mission or hardware state changes."""
    if not _finite(elapsed_s) or elapsed_s < 0:
        raise ValueError('Invalid preview time')
    run = InspectionRun(plan, initial_joints=initial_joints)
    run.elapsed_s = min(float(elapsed_s), run.plan['duration_s'])
    return run.frame()
