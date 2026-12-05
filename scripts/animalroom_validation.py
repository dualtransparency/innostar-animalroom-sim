"""Bounded offline kinematic geometry screening for animal-room missions.

No dynamics stepping, physical commands, live telemetry, or IPC. A private
MjData shares the already loaded model; the displayed pose and animals are not
mutated. CAD AABBs and sampled swept envelopes can overestimate collisions.
Passing is a sampled geometry result, never a physical execution permit.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math

import numpy as np


def _hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                    ensure_ascii=False, allow_nan=False).encode()).hexdigest()


def _finite(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


def _private_pose(pose):
    """Share immutable model arrays, not data or AnimalMotion mutable state."""
    private = copy.copy(pose)
    private.data = pose.mj.MjData(pose.model)
    for key in ('qpos', 'qvel', 'act', 'ctrl', 'mocap_pos', 'mocap_quat', 'qacc_warmstart'):
        getattr(private.data, key)[:] = getattr(pose.data, key)
    private.data.time = pose.data.time
    private._animals = None
    private._animal_factory = None
    return private


def _static_boxes(scene, obstacles):
    boxes = []
    for row in scene.get('boxes', []):
        if row.get('dynamic_door') or not row.get('collision', True): continue
        center = np.asarray(row['center'], dtype=float); half = np.asarray(row['size'], dtype=float)/2
        if (center.shape != (3,) or half.shape != (3,) or not np.isfinite(center).all()
                or not np.isfinite(half).all() or np.any(half <= 0)):
            raise ValueError('Invalid semantic map collision box')
        if center[2]+half[2] <= .1: continue  # Ground supports are intentional contacts.
        boxes.append((str(row.get('id', 'map_box')), center-half, center+half))
    for row in obstacles:
        # Circular obstacle enclosed in a box; deliberate conservative screening.
        c = np.array([row['x'], row['y'], 1.]); h = np.array([row['radius_m'],row['radius_m'],1.])
        boxes.append(('obstacle/'+row['id'], c-h, c+h))
    if not boxes: return [], np.empty((0,3)), np.empty((0,3))
    return [b[0] for b in boxes], np.array([b[1] for b in boxes]), np.array([b[2] for b in boxes])


def _robot_bounds(pose, geom_ids):
    model, data = pose.model, pose.data
    rotation = data.geom_xmat[geom_ids].reshape(-1,3,3)
    local = model.geom_aabb[geom_ids]
    centers = data.geom_xpos[geom_ids] + np.einsum('nij,nj->ni', rotation, local[:,:3])
    halves = np.einsum('nij,nj->ni', np.abs(rotation), local[:,3:])
    # Physical exterior previously measured by the user is <=0.59m square.
    # The CAD base proxy is only 0.45m, so keep an explicit 0.60m rotating box.
    base = data.qpos[pose.base_adr:pose.base_adr+7]
    w, x, y, z = base[3:]; yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    extent = .30*(abs(math.cos(yaw))+abs(math.sin(yaw)))
    centers = np.vstack((centers, [base[0],base[1],base[2]+.25]))
    halves = np.vstack((halves, [extent,extent,.20]))
    return centers-halves, centers+halves


def _sample_schedule(legs, maximum):
    """Include endpoints and gesture peaks, then evenly cap candidate samples."""
    candidates = []
    for index, leg in enumerate(legs):
        duration = leg.get('duration_s')
        if not _finite(duration) or not 0 < duration <= 86400:
            raise ValueError('Invalid mission duration')
        times = {0., float(duration)}; start = 0.
        for stage in leg.get('stages', []):
            dt = stage.get('duration_s')
            if not _finite(dt) or dt <= 0: raise ValueError('Invalid stage duration')
            times.update((start, start+dt/2, start+dt))
            if stage.get('kind') == 'gesture': times.update((start+dt/4,start+3*dt/4))
            start += dt
        if abs(start-duration) > 1e-5: raise ValueError('Stage durations differ from mission duration')
        # Spatial sampling supplements phase boundaries for longer translations.
        count = min(4*maximum, max(2, int(math.ceil(leg.get('distance_m', 0.)/.08))+1))
        times.update(np.linspace(0., duration, count).tolist())
        candidates.extend((index,t) for t in sorted(times))
    if len(candidates) <= maximum: return candidates, False
    mandatory = {(i, 0.) for i in range(len(legs))} | {(i,float(l['duration_s'])) for i,l in enumerate(legs)}
    for i, leg in enumerate(legs):
        elapsed = 0.
        for stage in leg['stages']:
            if stage['kind'] == 'gesture': mandatory.add((i, elapsed+stage['duration_s']/2))
            elapsed += stage['duration_s']
            mandatory.add((i,elapsed))
    if len(mandatory) > maximum:
        raise ValueError('Sample budget cannot cover stage boundaries and gesture peaks; validate fewer legs or increase max_samples')
    remaining = [p for p in candidates if p not in mandatory]
    count = maximum-len(mandatory)
    chosen = {remaining[i] for i in np.linspace(0,len(remaining)-1,count,dtype=int)} if count else set()
    return sorted(mandatory | chosen), True


def _camera_view(pose, target):
    info = pose.camera_info(); info.update(physical_visibility_verified=False,
        image_capture_validated=False, aspect_ratio_assumption=16/9)
    if not info.get('available'): return info
    destination = target.get('position')
    if not isinstance(destination, (list,tuple)) or len(destination)!=3 or not all(_finite(v) for v in destination):
        return dict(info, target_available=False)
    ray = np.asarray(destination)-np.asarray(info['position_m']); distance = float(np.linalg.norm(ray))
    if distance <= 1e-8: return dict(info, target_available=True, in_estimated_fov=False)
    local = np.asarray(info['rotation_world_from_camera']).T@ray
    half_y = math.tan(math.radians(info['vertical_fov_deg'])/2)
    forward = -local[2]
    inside = bool(forward>0 and abs(local[1]) <= forward*half_y and abs(local[0]) <= forward*half_y*16/9)
    hit = np.array([-1],dtype=np.int32)
    # Hide group3 CAD collision/display proxies; keep actual visible cage bars.
    groups = np.array([1,1,1,0,1,1],dtype=np.uint8)
    # The CAD optical origin lies behind its own lens cover. Exclude only the
    # known sensor assembly, not the arm, other robot bodies, cage bars or walls.
    assembly=pose.mj.mj_name2id(pose.model,pose.mj.mjtObj.mjOBJ_BODY,
                               pose.prefix+'zed2i_mount_link')
    hit_distance = pose.mj.mj_ray(pose.model, pose.data, np.asarray(info['position_m'],dtype=float),
                                 ray/distance, groups, True, assembly, hit)
    hit_name = pose.model.geom(int(hit[0])).name if hit[0]>=0 else None
    return dict(info,target_available=True,target_id=target.get('id'),distance_m=distance,
        in_estimated_fov=inside, center_ray_hit_geom=hit_name,
        center_ray_hit_distance_m=float(hit_distance) if hit_distance>=0 else None,
        center_ray_interrupted=bool(hit_distance>=0 and hit_distance<distance-.03),
        excluded_sensor_assembly=pose.model.body(assembly).name if assembly>=0 else None,
        method='CAD FOV and one visible-geometry ray; bars/animal surfaces may intercept the ray')


def _sweep_padding(low,high,frame,prev_low,prev_high,prev_frame,arm_dependencies):
    """Per-geom yaw arc enclosure; arm motion pads only its descendants.

    World AABB corner radius overestimates the actual horizontal reach, so it
    remains conservative without treating every base geom as a 2.2m arm.
    Stage boundaries in the sample schedule prevent bridging path corners.
    """
    q0=prev_frame['base_pose']['quaternion_wxyz'];q1=frame['base_pose']['quaternion_wxyz']
    da=2*math.acos(min(1.,abs(sum(a*b for a,b in zip(q0,q1)))))
    radius=[]
    for lo,hi,state in ((low,high,frame),(prev_low,prev_high,prev_frame)):
        base=np.asarray(state['base_pose']['xyz'][:2])
        radius.append(np.linalg.norm(np.maximum(np.abs(lo[:,:2]-base),np.abs(hi[:,:2]-base)),axis=1))
    pad=.01+np.maximum(*radius)*(1-math.cos(min(math.pi,da)/2))
    for index,dependencies in enumerate(arm_dependencies):
        angles=[abs(frame['joints'].get(name,0.)-prev_frame['joints'].get(name,0.)) for name in dependencies]
        pad[index]+=sum(2.2*(1-math.cos(min(math.pi,a)/2)) for a in angles)
    return pad


def validate_plan(pose, plan, max_samples=96):
    """Return a bounded, JSON-safe report, keeping the live display unchanged."""
    if type(max_samples) is not int or not 8 <= max_samples <= 256:
        raise ValueError('Geometry sample budget must be 8..256')
    report = dict(schema_version=1, kind='dengo_geometry_validation', passed=False,
        plan_hash=plan.get('plan_hash') if isinstance(plan,dict) else None,
        model_sha256=pose.model_sha256, map_sha256=None,
        model_path=str(pose.model_path), blockers=[], warnings=[], evidence={},
        dynamics_validated=False, physical_calibration_validated=False,
        hardware_execution_eligible=False, continuous_collision_validated=False)
    try:
        if not isinstance(plan,dict) or plan.get('kind') not in ('dengo_inspection_mission','dengo_patrol_mission','dengo_lab_mission'):
            raise ValueError('Expected an offline inspection or patrol mission')
        if plan.get('plan_hash') != _hash({k:v for k,v in plan.items() if k!='plan_hash'}):
            raise ValueError('Mission content hash mismatch')
        lab = plan.get('kind') == 'dengo_lab_mission'
        if lab:
            from facility_execution_preview import _preview_plan
            preview, _ = _preview_plan(plan)
            if (pose.scene.get('config',{}).get('profile') != plan['profile'] or
                    pose.scene.get('robot_spawn') != plan['start_pose_xyyaw']):
                raise ValueError('Laboratory dimensions or reference differ from the loaded scene')
            legs = [preview]
        else:
            legs = plan.get('legs',[plan])
        if not isinstance(legs,list) or not 1 <= len(legs) <= 64: raise ValueError('Invalid mission legs')
        report['map_sha256'] = (pose.metadata.get('scene_sha256') if lab else
                               plan.get('scene_sha256') or legs[0].get('scene_sha256'))
        if plan.get('scenario') is not None and plan['scenario'] != pose.scenario_id:
            raise ValueError('Mission scenario differs from the loaded scene')
        current_map_hash = pose.metadata.get('scene_sha256')
        if current_map_hash and report['map_sha256'] != current_map_hash:
            raise ValueError('Mission map differs from the loaded scene')
        if not current_map_hash:
            report['blockers'].append('Loaded model has no captured source-map hash; reload scene before validation')
        schedule,capped = _sample_schedule(legs,max_samples)
        if capped: report['warnings'].append('Sample budget capped; intermediate geometry is not exhaustively checked')
        scratch = _private_pose(pose)
        robot_bodies=set()
        for i in range(1,pose.model.nbody):
            if ((pose.model.body(i).name or '').startswith(pose.prefix)
                    or int(pose.model.body_parentid[i]) in robot_bodies): robot_bodies.add(i)
        geometry = [i for i in range(pose.model.ngeom) if int(pose.model.geom_bodyid[i]) in robot_bodies]
        if not geometry: raise ValueError('Robot geometry missing from composed model')
        names = [(pose.model.geom(i).name or 'robot_geom_'+str(i)) for i in geometry]+['measured_base_envelope']
        arm_by_body={int(pose.model.jnt_bodyid[i]):pose.model.joint(i).name[len(pose.prefix):]
                     for i in pose._robot_joint_ids
                     if pose.model.joint(i).name.startswith(pose.prefix+'openarm_')}
        dependencies=[]
        for geom in geometry:
            body=int(pose.model.geom_bodyid[geom]);ancestors=[]
            while body:
                if body in arm_by_body:ancestors.append(arm_by_body[body])
                body=int(pose.model.body_parentid[body])
            dependencies.append(ancestors)
        dependencies.append([])
        boxes, lower, upper = _static_boxes(pose.scene, pose.obstacles)
        initial = {name:float(pose.default_qpos[adr]) for name,adr in pose.joints.items() if name not in pose.slaves}
        from animalroom_mission import InspectionRun
        runs = {}; previous = {}; hits = []; ranges = set(); camera = []
        candidate_count=0;hit_boxes=set()
        sample_count = 0
        for leg_index,elapsed in schedule:
            if leg_index not in runs:
                runs[leg_index] = (InspectionRun._from_validated_plan(legs[leg_index], initial_joints=initial)
                                   if lab else InspectionRun(legs[leg_index], initial_joints=initial))
            run = runs[leg_index]; run.elapsed_s = elapsed
            frame = run.frame()
            ranges.update(scratch.apply_scene_frame(frame,elapsed,run.door_fractions))
            low,high = _robot_bounds(scratch,geometry)
            if not np.isfinite(low).all() or not np.isfinite(high).all(): raise ValueError('Nonfinite robot geometry')
            swept_low,swept_high = low.copy(),high.copy()
            pad=np.zeros(len(low))
            if leg_index in previous:
                prev_low,prev_high,prev_frame = previous[leg_index]
                pad=_sweep_padding(low,high,frame,prev_low,prev_high,prev_frame,dependencies)
                swept_low=np.minimum(low,prev_low)-pad[:,None];swept_high=np.maximum(high,prev_high)+pad[:,None]
            previous[leg_index]=(low,high,frame)
            if len(boxes):
                overlap=np.all(swept_high[:,None,:]>lower[None,:,:]+1e-5,axis=2)&np.all(swept_low[:,None,:]<upper[None,:,:]-1e-5,axis=2)
                for robot_id,box_id in np.argwhere(overlap):
                    candidate_count+=1;hit_boxes.add(boxes[int(box_id)])
                    instant=bool(np.all(high[robot_id]>lower[box_id]+1e-5) and np.all(low[robot_id]<upper[box_id]-1e-5))
                    if len(hits)<24: hits.append(dict(leg=leg_index,elapsed_s=round(elapsed,3),
                        robot_geom=names[int(robot_id)],map_box=boxes[int(box_id)],method='sampled_swept_AABB',
                        instantaneous_aabb_overlap=instant,sweep_padding_m=float(pad[robot_id]),
                        confirmed_mesh_contact=False))
            bounds=pose.scene.get('bounds')
            if bounds and (low[-1,0]<bounds[0] or low[-1,1]<bounds[1] or high[-1,0]>bounds[2] or high[-1,1]>bounds[3]):
                if len(hits)<24: hits.append(dict(leg=leg_index,elapsed_s=elapsed,map_box='map_bounds',robot_geom=names[-1]))
            if abs(elapsed-legs[leg_index]['duration_s'])<1e-8:
                camera.append(_camera_view(scratch,legs[leg_index]['target']))
            sample_count+=1
        if ranges: report['blockers'].append('CAD joint range exceeded: '+', '.join(sorted(ranges)))
        if hits: report['blockers'].append('Conservative robot/swept proxy intersects static geometry; inspect evidence')
        for view in camera:
            if not view.get('available') or not view.get('in_estimated_fov'):
                report['warnings'].append('Target '+str(view.get('target_id'))+' is outside the estimated fixed-camera view')
            elif view.get('center_ray_interrupted'):
                report['warnings'].append('Target '+str(view.get('target_id'))+' centre ray meets visible geometry; visibility remains unverified')
        report['evidence']=dict(sample_count=sample_count,max_samples=max_samples,sample_budget_capped=capped,
            robot_geom_count=len(geometry),static_box_count=len(boxes),collision_candidates=hits,
            collision_candidate_count=candidate_count,intersected_static_box_ids=sorted(hit_boxes),
            joint_range_violations=sorted(ranges),camera_views=camera,
            obstacle_overlay_count=len(pose.obstacles),obstacles_sha256=_hash(pose.obstacles),
            pose_mutated=False,collision_method='sampled CAD world AABBs + padded interval envelopes + 0.60m base',
            door_collision_validated=False,self_collision_validated=False)
    except (ValueError,KeyError,TypeError,OverflowError) as exc:
        report['blockers'].append(str(exc))
    report['warnings'] += ['Kinematic geometry screening only; dynamics and contact forces are not validated',
        'Static design map is not a surveyed live world; doors and robot self-collision need further validation',
        'Camera extrinsics/FOV and physical sensor visibility are uncalibrated',
        'Swept proxy overlaps can be conservative false positives; unsampled articulations are not certified']
    report['passed']=not report['blockers']
    report['report_hash']=_hash(report)
    return report
