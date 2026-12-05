"""Resumable simulated cage patrols over the Dengo inspection mission adapter.

No ROS, devices, physical execution IPC or live sensor access. Dynamic obstacles
are explicit simulated circles. Checkpoints never imply permission to run a
physical robot, and restoration always starts paused.
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import uuid

import animalroom_mission as single

MAX_REPLANS_PER_TARGET = 8
MAX_ATTEMPTS_PER_REVISION = 2


def _end_doors(plan):
    doors=dict(plan['initial_door_fractions'])
    for stage in plan['stages']:
        if stage['kind'] in ('door_open','door_close'):
            doors[stage['door_id']]=stage['to_fraction']
    return doors


def _pose(frame):
    base=frame['base_pose'];x,y,_=single._vector(base['xyz'],3,'simulated base position')
    w,qx,qy,z=single._vector(base['quaternion_wxyz'],4,'simulated base quaternion')
    norm=math.sqrt(w*w+qx*qx+qy*qy+z*z)
    if abs(norm-1)>1e-6:raise ValueError('Simulation quaternion must be normalized')
    return [x,y,math.atan2(2*(w*z+qx*qy),1-2*(qy*qy+z*z))]


def _validate_frame(frame):
    if not isinstance(frame,dict) or set(frame)!={'joints','base_pose'}:
        raise ValueError('Invalid simulated frame')
    _pose(frame);known=single.cad_reference_joints()
    if (not isinstance(frame['joints'],dict)
            or any(k not in known or not single._finite(v) for k,v in frame['joints'].items())):
        raise ValueError('Invalid simulated joint state')
    return copy.deepcopy(frame)


def _frames_close(a,b):
    """Permit roundoff from the old sequential sampler when restoring v1 logs."""
    if set(a['joints'])!=set(b['joints']):return False
    return (all(abs(a['joints'][k]-b['joints'][k])<=1e-9 for k in a['joints'])
            and all(abs(x-y)<=1e-9 for k in ('xyz','quaternion_wxyz')
                    for x,y in zip(a['base_pose'][k],b['base_pose'][k])))


def plan_patrol(scenario,target_ids,*,start_pose=None,speed=.2,dwell_s=10.,gesture=True,
                initial_door_fractions=None,optimize_order=True,obstacles=None):
    if (not isinstance(target_ids,(list,tuple)) or not 1<=len(target_ids)<=512
            or any(not isinstance(t,str) for t in target_ids) or len(set(target_ids))!=len(target_ids)):
        raise ValueError('Choose 1–512 distinct cage targets')
    if type(optimize_order) is not bool:raise ValueError('optimize_order must be boolean')
    scene,scene_sha=single._load_scene(scenario)
    available={t['id']:t for t in scene['inspection_targets']}
    if any(t not in available for t in target_ids):raise ValueError('Unknown patrol cage target')
    unsupported=[t for t in target_ids if not single.candidate_view(available[t])['candidate_visible']]
    if unsupported:raise ValueError('Targets outside the current fixed-camera proxy: '+', '.join(unsupported[:8]))
    start=single._vector(scene['robot_spawn'] if start_pose is None else start_pose,3,'patrol start pose')
    start[2]=single._wrap(start[2])
    requested=list(target_ids)
    ordered=list(requested)
    if optimize_order:
        selected=dict(scene,inspection_targets=[available[t] for t in requested])
        ordered=[t['id'] for t in single._agents().TaskAgent(selected,start).targets]
    obstacles=single.normalize_obstacles(obstacles)
    legs=[];points=[];current=list(start);doors={} if initial_door_fractions is None else dict(initial_door_fractions)
    for target_id in ordered:
        leg=single.plan_inspection(scenario,target_id,start_pose=current,speed=speed,dwell_s=dwell_s,
                                   gesture=gesture,initial_door_fractions=doors,obstacles=obstacles)
        legs.append(leg);current=list(leg['goal_pose_xyyaw']);doors=_end_doors(leg)
        for point in leg['waypoints_xy_m']:
            if not points or math.dist(points[-1],point)>1e-9:points.append(list(point))
    plan=dict(schema_version=1,kind='dengo_patrol_mission',source='simulation',
              hardware_execution_eligible=False,scenario=scenario,source_revision=single.UPSTREAM_REVISION,
              scene_sha256=scene_sha,requested_target_ids=requested,target_ids=ordered,
              optimize_order=optimize_order,start_pose_xyyaw=start,goal_pose_xyyaw=current,
              speed_m_s=float(speed),dwell_s=float(dwell_s),gesture=gesture,
              initial_door_fractions=legs[0]['initial_door_fractions'],dynamic_obstacles=obstacles,
              legs=legs,waypoints_xy_m=points,duration_s=sum(p['duration_s'] for p in legs),
              distance_m=sum(p['distance_m'] for p in legs),
              validation=dict(static_inflated_paths_checked=True,dynamics_checked=False,
                  real_map_alignment_verified=False,physical_sensor_visibility_verified=False),
              limitations=['Simulation-only semantic patrol; no hardware command interface',
                  'Synthetic circles drive static-map replanning, not real dynamic perception',
                  'CAD camera proxy and geometric checks are not physical inspection validation'])
    if plan['duration_s']>86400:raise ValueError('Patrol exceeds one simulated day')
    plan['plan_hash']=single._hash(plan)
    return plan


def validate_plan(plan):
    if (not isinstance(plan,dict) or plan.get('schema_version')!=1
            or plan.get('kind')!='dengo_patrol_mission'):
        raise ValueError('Expected versioned simulated patrol mission')
    body=copy.deepcopy(plan);digest=body.pop('plan_hash',None)
    if digest!=single._hash(body):raise ValueError('Patrol content hash mismatch')
    try:
        expected=plan_patrol(plan['scenario'],plan['requested_target_ids'],
            start_pose=plan['start_pose_xyyaw'],speed=plan['speed_m_s'],dwell_s=plan['dwell_s'],
            gesture=plan['gesture'],initial_door_fractions=plan['initial_door_fractions'],
            optimize_order=plan['optimize_order'],obstacles=plan['dynamic_obstacles'])
    except (KeyError,TypeError) as exc:raise ValueError('Incomplete simulated patrol') from exc
    if single._canonical(plan)!=single._canonical(expected):
        raise ValueError('Patrol differs from current scene/planner; replan')
    return expected


def summary(plan):
    return dict(title=f"{len(plan['target_ids'])} cages · {plan['scenario']} facility",
                target_count=len(plan['target_ids']),room_count=len({leg['target']['room_id'] for leg in plan['legs']}),
                target_id=plan['target_ids'][0],room_id=plan['legs'][0]['target']['room_id'],
                distance_m=plan['distance_m'],duration_s=plan['duration_s'],
                stage_count=sum(len(leg['stages']) for leg in plan['legs']),
                view_assumption=copy.deepcopy(plan['legs'][0]['observation_view']),
                source='simulation',hardware_execution_eligible=False)


def save_plan(path,plan):return single._write_json(path,validate_plan(plan))


def load_plan(path):
    path=single._storage_path(path)
    if path.stat().st_size>16*1024*1024:raise ValueError('Patrol artifact exceeds 16 MiB')
    return validate_plan(json.loads(path.read_text()))


class PatrolRun:
    """One parent mission, sequential child inspections, no real command output."""
    def __init__(self,plan,initial_joints=None,result_dir=None):
        self._initialize(validate_plan(plan),initial_joints,result_dir)
        self._activate()
        self._checkpoint()

    def _initialize(self,plan,initial_joints,result_dir):
        self.plan=copy.deepcopy(plan)
        joints=single.cad_reference_joints() if initial_joints is None else dict(initial_joints)
        x,y,yaw=plan['start_pose_xyyaw']
        self._last_frame=_validate_frame(dict(joints=joints,base_pose=dict(xyz=[x,y,0.],
            quaternion_wxyz=[math.cos(yaw/2),0.,0.,math.sin(yaw/2)])))
        self.run_id='patrol-'+uuid.uuid4().hex[:16]
        self.run_dir=None if result_dir is None else single._storage_path(result_dir)/self.run_id
        self.result_path=None if self.run_dir is None else self.run_dir/'result.json'
        self.checkpoint_path=None if self.run_dir is None else self.run_dir/'checkpoint.json'
        self.state='running';self.elapsed_s=0.;self.distance_m=0.;self.index=0;self.current_run=None
        self._doors=dict(plan['initial_door_fractions']);self.obstacles=copy.deepcopy(plan['dynamic_obstacles'])
        self.records=[];self._capture_pending=[];self.recovery_events=[]
        self.blocked_reason=None;self.obstacle_revision=0;self._attempts={};self._replans=0
        self._replan_requested=False;self._last_checkpoint_elapsed=-1.;self._last_stage=None
        self._remaining_key=None;self._remaining_tail=[]

    @property
    def capture_pending(self):return copy.deepcopy(self._capture_pending)

    @property
    def door_fractions(self):
        return self.current_run.door_fractions if self.current_run is not None else dict(self._doors)

    def frame(self):
        return self.current_run.frame() if self.current_run is not None else copy.deepcopy(self._last_frame)

    def _remember_current(self):
        if self.current_run is not None:
            self._last_frame=self.current_run.frame();self._doors=self.current_run.door_fractions

    def _activate(self):
        if self.index>=len(self.plan['target_ids']):
            self.current_run=None;self.state='completed';self.blocked_reason=None
            return True
        key=f'{self.index}:{self.obstacle_revision}'
        if self._attempts.get(key,0)>=MAX_ATTEMPTS_PER_REVISION or self._replans>=MAX_REPLANS_PER_TARGET:
            self.current_run=None;self.state='blocked'
            self.blocked_reason='Replan budget reached; change/clear the obstacle or skip this cage'
            return False
        self._attempts[key]=self._attempts.get(key,0)+1
        target_id=self.plan['target_ids'][self.index]
        joints=self._last_frame['joints']
        steering={k:v for k,v in joints.items() if k.endswith('_steer_joint')}
        try:
            # These legs were already regenerated by public validate_plan(). Reuse
            # only when actual simulation state still matches that exact route start.
            leg=self.plan['legs'][self.index]
            pose=_pose(self._last_frame)
            reusable=(all(abs(x-y)<1e-10 for x,y in zip(pose,leg['start_pose_xyyaw']))
                      and self._doors==leg['initial_door_fractions']
                      and self.obstacles==leg['dynamic_obstacles']
                      and all(abs(steering.get(k,0.)-v)<1e-10 for k,v in leg['initial_steering_rad'].items()))
            if not reusable:
                leg=single.plan_inspection(self.plan['scenario'],target_id,start_pose=pose,
                    speed=self.plan['speed_m_s'],dwell_s=self.plan['dwell_s'],gesture=self.plan['gesture'],
                    initial_door_fractions=self._doors,obstacles=self.obstacles,initial_steering_rad=steering)
            self.current_run=single.InspectionRun._from_validated_plan(leg,initial_joints=joints,
                result_dir=None if self.run_dir is None else self.run_dir/'cages')
            if self.state=='paused':self.current_run.pause()
            self.blocked_reason=None;self._replan_requested=False
            return True
        except ValueError as exc:
            self.current_run=None;self.state='blocked';self.blocked_reason=str(exc)
            return False

    def _remaining_path(self):
        if self.current_run is None:return [self._last_frame['base_pose']['xyz'][:2]]
        index=self.current_run.status()['stage_index']
        points=[self.current_run.frame()['base_pose']['xyz'][:2]]
        key=(self.current_run.run_id,index)
        if key!=self._remaining_key:
            self._remaining_key=key
            self._remaining_tail=[tuple(stage['target_pose_xyyaw'][:2])
                                  for stage in self.current_run.plan['stages'][index:] if stage['kind']=='navigate']
        for point in self._remaining_tail:
            if math.dist(points[-1],point)>1e-9:points.append(list(point))
        return points

    def _path_blocked(self):
        if not self.obstacles:return False
        points=self._remaining_path()
        pairs=list(zip(points,points[1:])) or [(points[0],points[0])]
        return any(single.obstacle_blocks_segment(a,b,obstacle) for a,b in pairs for obstacle in self.obstacles)

    def _replan(self):
        self._remember_current()
        previous_hash=self.current_run.plan['plan_hash'] if self.current_run else None
        if self.current_run is not None:self.current_run.stop()
        self.current_run=None;self._replans=min(MAX_REPLANS_PER_TARGET,self._replans+1)
        success=self._activate()
        self.recovery_events.append(dict(event='simulated_obstacle_replan',target_id=self.plan['target_ids'][self.index],
            elapsed_s=self.elapsed_s,obstacle_revision=self.obstacle_revision,success=success,
            previous_plan_hash=previous_hash,new_plan_hash=self.current_run.plan['plan_hash'] if self.current_run else None,
            reason=self.blocked_reason))
        self._checkpoint()

    def status(self):
        child=self.current_run.status() if self.current_run else None
        completed=sum(r['outcome']=='completed' for r in self.records)
        skipped=sum(r['outcome']=='skipped' for r in self.records)
        total=len(self.plan['target_ids'])
        target_id=self.plan['target_ids'][self.index] if self.index<total else None
        current_leg=self.current_run.plan if self.current_run else (self.plan['legs'][self.index] if self.index<total else self.plan['legs'][-1])
        active_remaining=max(0.,child['duration_s']-child['elapsed_s']) if child else 0.
        future_remaining=sum(leg['duration_s'] for leg in self.plan['legs'][self.index+1:])
        stage=('blocked' if self.state=='blocked' else child['stage'] if child else 'completed' if self.index==total else 'waiting')
        return dict(state=self.state,stage=stage,stage_index=child['stage_index'] if child else 0,
            elapsed_s=self.elapsed_s,duration_s=max(self.elapsed_s,self.elapsed_s+active_remaining+future_remaining),
            distance_m=self.distance_m,
            progress=min(1.,(self.index+(child['progress'] if child else 0.))/total),
            target_id=target_id,current_target_id=target_id,room_id=current_leg['target']['room_id'],
            completed=completed,total=total,completed_count=completed,total_targets=total,
            completed_target_ids=[r['target_id'] for r in self.records if r['outcome']=='completed'],
            skipped_target_ids=[r['target_id'] for r in self.records if r['outcome']=='skipped'],
            skipped_count=skipped,current_index=self.index,observation_elapsed_s=child['observation_elapsed_s'] if child else 0.,
            current_result_path=child['result_path'] if child else None,
            result_path=str(self.result_path) if self.result_path else None,
            checkpoint_path=str(self.checkpoint_path) if self.checkpoint_path else None,
            door_fractions=self.door_fractions,waypoints_xy_m=self._remaining_path(),
            obstacles=copy.deepcopy(self.obstacles),obstacle_revision=self.obstacle_revision,
            blocked_reason=self.blocked_reason,replan_count=len(self.recovery_events),
            pending_captures=len(self._capture_pending),source='simulation',hardware_execution_eligible=False)

    def advance(self,dt):
        if not single._finite(dt) or dt<0:raise ValueError('Invalid patrol time step')
        if self.state!='running':return self.frame()
        if self.index>=len(self.plan['target_ids']):
            self.state='completed';self._checkpoint();return self.frame()
        if self.current_run is None or self._replan_requested or self._path_blocked():
            self._replan();return self.frame()
        old_elapsed=self.current_run.elapsed_s
        old_xy=self.current_run.frame()['base_pose']['xyz'][:2]
        self.current_run.advance(min(dt,single.MAX_DT_S))
        self.elapsed_s+=self.current_run.elapsed_s-old_elapsed
        self.distance_m+=math.dist(old_xy,self.current_run.frame()['base_pose']['xyz'][:2])
        self._remember_current()
        if self.current_run.state=='completed':
            target_id=self.plan['target_ids'][self.index]
            capture_id='capture-'+self.current_run.run_id
            result_path=str(self.current_run.result_path) if self.current_run.result_path else None
            self.records.append(dict(target_id=target_id,outcome='completed',plan_hash=self.current_run.plan['plan_hash'],
                result_path=result_path,capture_id=capture_id,capture_acknowledged=False,elapsed_s=self.elapsed_s))
            self._capture_pending.append(dict(id=capture_id,target_id=target_id,result_path=result_path,
                frame=copy.deepcopy(self._last_frame),door_fractions=dict(self._doors),elapsed_s=self.elapsed_s,
                source='simulation'))
            self.index+=1;self.current_run=None;self._replans=0;self._replan_requested=False
            self._activate();self._checkpoint()
        else:
            stage=(self.index,self.current_run.status()['stage_index'])
            if stage!=self._last_stage or self.elapsed_s-self._last_checkpoint_elapsed>=2.:
                self._checkpoint()
        return self.frame()

    def pause(self):
        if self.state=='running':
            self.state='paused'
            if self.current_run:self.current_run.pause()
            self._checkpoint()

    def resume(self):
        if self.state not in ('paused','blocked'):return
        if self.index>=len(self.plan['target_ids']):
            self.state='completed';self._checkpoint();return
        self.state='running'
        if self.current_run:self.current_run.resume()
        else:self._replan_requested=True
        self._checkpoint()

    def stop(self):
        if self.state not in ('completed','stopped'):
            self._remember_current()
            if self.current_run:self.current_run.stop()
            self.state='stopped';self._checkpoint()

    def skip_current(self):
        if self.state not in ('running','paused','blocked') or self.index>=len(self.plan['target_ids']):return False
        was_paused=self.state=='paused';self._remember_current()
        if self.current_run:self.current_run.stop()
        self.records.append(dict(target_id=self.plan['target_ids'][self.index],outcome='skipped',
            result_path=str(self.current_run.result_path) if self.current_run and self.current_run.result_path else None,
            reason='operator_skip',elapsed_s=self.elapsed_s))
        self.index+=1;self.current_run=None;self._replans=0;self._replan_requested=False
        self.state='paused' if was_paused else 'running'
        self._activate();self._checkpoint();return True

    def add_obstacle(self,obstacle):
        checked=single.normalize_obstacles([obstacle])[0]
        updated=single.normalize_obstacles([o for o in self.obstacles if o['id']!=checked['id']]+[checked])
        if updated==self.obstacles:return False
        self.obstacles=updated;self.obstacle_revision+=1
        self._replan_requested=self._path_blocked() or self.state=='blocked'
        if self.state=='blocked':self.state='running'
        self._checkpoint();return True

    def clear_obstacles(self):
        if not self.obstacles:return False
        self.obstacles=[];self.obstacle_revision+=1;self._replans=0;self._replan_requested=True
        if self.state=='blocked':self.state='running'
        self._checkpoint();return True

    def acknowledge_capture(self,capture_id):
        if not any(c['id']==capture_id for c in self._capture_pending):return False
        self._capture_pending=[c for c in self._capture_pending if c['id']!=capture_id]
        for record in self.records:
            if record.get('capture_id')==capture_id:record['capture_acknowledged']=True
        self._checkpoint();return True

    def result(self):
        return dict(schema_version=1,kind='dengo_simulated_patrol_result',source='simulation',
            run_id=self.run_id,plan_hash=self.plan['plan_hash'],scenario=self.plan['scenario'],
            status=self.status(),targets=copy.deepcopy(self.records),final_frame=self.frame(),
            capture_pending=self.capture_pending,recovery_events=copy.deepcopy(self.recovery_events),
            measured_sensor_data=False,physical_inspection_verified=False,hardware_execution_eligible=False,
            automatic_real_resume_allowed=False,limitations=list(self.plan['limitations']))

    def _checkpoint(self):
        self._last_checkpoint_elapsed=self.elapsed_s
        self._last_stage=(self.index,self.current_run.status()['stage_index']) if self.current_run else None
        if self.run_dir is None:return
        active=None
        if self.current_run is not None:
            active=dict(plan_ref=str((self.current_run.run_dir/'mission.json').relative_to(self.run_dir)),
                        plan_hash=self.current_run.plan['plan_hash'],initial_joints=self.current_run.initial_joints,
                        elapsed_s=self.current_run.elapsed_s,state=self.current_run.state)
        value=dict(schema_version=2,kind='dengo_patrol_checkpoint',source='simulation',
            hardware_execution_eligible=False,plan_ref='mission.json',plan_hash=self.plan['plan_hash'],run_id=self.run_id,state=self.state,
            index=self.index,elapsed_s=self.elapsed_s,distance_m=self.distance_m,last_frame=self.frame(),door_fractions=self.door_fractions,
            records=copy.deepcopy(self.records),capture_pending=self.capture_pending,active=active,
            obstacles=copy.deepcopy(self.obstacles),obstacle_revision=self.obstacle_revision,
            attempts=dict(self._attempts),replans=self._replans,blocked_reason=self.blocked_reason,
            recovery_events=copy.deepcopy(self.recovery_events))
        value['checkpoint_hash']=single._hash(value)
        if not (self.run_dir/'mission.json').exists():single._write_json(self.run_dir/'mission.json',self.plan)
        single._write_json(self.checkpoint_path,value,compact=True)
        if self.state in ('completed','stopped'):single._write_json(self.result_path,self.result())

    @classmethod
    def restore(cls,checkpoint_path):
        """Reconstruct a PAUSED simulation; do not repeat completed cage visits."""
        path=single._storage_path(checkpoint_path)
        if path.stat().st_size>32*1024*1024:raise ValueError('Checkpoint exceeds 32 MiB')
        data=json.loads(path.read_text())
        if not isinstance(data,dict):raise ValueError('Checkpoint must be a JSON object')
        body=copy.deepcopy(data);digest=body.pop('checkpoint_hash',None)
        if (data.get('kind')!='dengo_patrol_checkpoint' or data.get('schema_version') not in (1,2)
                or data.get('source')!='simulation' or data.get('hardware_execution_eligible') is not False
                or digest!=single._hash(body)):
            raise ValueError('Invalid or modified simulated patrol checkpoint')
        def referenced_plan(row,limit):
            ref=row.get('plan_ref')
            if not isinstance(ref,str) or Path(ref).is_absolute():raise ValueError('Invalid checkpoint plan reference')
            resolved=single._storage_path(path.parent/ref)
            if path.parent.resolve() not in resolved.parents:raise ValueError('Plan reference leaves its checkpoint folder')
            if not resolved.is_file() or resolved.stat().st_size>limit:raise ValueError('Referenced plan missing or oversized')
            value=json.loads(resolved.read_text())
            if not isinstance(value,dict) or value.get('plan_hash')!=row.get('plan_hash'):
                raise ValueError('Referenced plan hash does not match checkpoint')
            return value
        raw_plan=data['plan'] if data['schema_version']==1 else referenced_plan(data,16*1024*1024)
        plan=validate_plan(raw_plan);total=len(plan['target_ids']);index=data.get('index')
        if type(index) is not int or not 0<=index<=total:raise ValueError('Invalid checkpoint target index')
        records=data.get('records')
        if (not isinstance(records,list) or len(records)!=index or any(not isinstance(r,dict) for r in records)
                or [r.get('target_id') for r in records]!=plan['target_ids'][:index]
                or any(r.get('outcome') not in ('completed','skipped') for r in records)):
            raise ValueError('Checkpoint completed/skipped target order is inconsistent')
        elapsed=data.get('elapsed_s')
        if not single._finite(elapsed) or not 0<=elapsed<=172800:raise ValueError('Invalid checkpoint time')
        distance=data.get('distance_m')
        if not single._finite(distance) or not 0<=distance<=single.MAX_SPEED_M_S*elapsed+1e-6:
            raise ValueError('Invalid checkpoint accumulated distance')
        revision=data.get('obstacle_revision');replans=data.get('replans');attempts=data.get('attempts')
        if (type(revision) is not int or not 0<=revision<=1_000_000
                or type(replans) is not int or not 0<=replans<=MAX_REPLANS_PER_TARGET
                or not isinstance(attempts,dict)):
            raise ValueError('Invalid checkpoint recovery counters')
        for key,value in attempts.items():
            parts=key.split(':') if isinstance(key,str) else []
            if (len(parts)!=2 or any(not p.isdigit() for p in parts)
                    or not 0<=int(parts[0])<total or not 0<=int(parts[1])<=revision
                    or type(value) is not int or not 1<=value<=MAX_ATTEMPTS_PER_REVISION):
                raise ValueError('Invalid checkpoint retry count')
        frame=_validate_frame(data['last_frame']);obstacles=single.normalize_obstacles(data['obstacles'])
        scene,_=single._load_scene(plan['scenario']);door_ids={d['id'] for d in scene.get('doors',[])}
        doors=data.get('door_fractions')
        if not isinstance(doors,dict) or any(k not in door_ids or not single._finite(v) or not 0<=v<=1 for k,v in doors.items()):
            raise ValueError('Invalid checkpoint door state')
        pending=data.get('capture_pending')
        if not isinstance(pending,list) or len(pending)>index:raise ValueError('Invalid capture queue')
        completed={r['target_id']:r for r in records if r['outcome']=='completed'};seen=set()
        storage_root=path.parent.parent.resolve()
        for record in records:
            if (not single._finite(record.get('elapsed_s')) or not 0<=record['elapsed_s']<=elapsed
                    or (record['outcome']=='completed' and type(record.get('capture_acknowledged')) is not bool)):
                raise ValueError('Invalid completed/skipped target metadata')
            if record.get('result_path') is not None:
                result_path=single._storage_path(record['result_path'])
                if storage_root not in result_path.parents:raise ValueError('Checkpoint child result is outside its artifact folder')
                if record['outcome']=='completed':
                    if not result_path.is_file() or result_path.stat().st_size>2*1024*1024:
                        raise ValueError('Completed cage result is missing or oversized')
                    child_result=json.loads(result_path.read_text())
                    if (child_result.get('kind')!='dengo_simulated_inspection_result'
                            or child_result.get('source')!='simulation'
                            or child_result.get('target',{}).get('id')!=record['target_id']
                            or child_result.get('plan_hash')!=record.get('plan_hash')
                            or child_result.get('simulated_dwell_completed') is not True
                            or child_result.get('hardware_execution_eligible') is not False):
                        raise ValueError('Completed cage evidence does not match its checkpoint')
            elif record['outcome']=='completed':
                raise ValueError('Completed cage checkpoint lacks its result reference')
        for capture in pending:
            if not isinstance(capture,dict):raise ValueError('Invalid pending capture object')
            target=capture.get('target_id')
            if (target not in completed or capture.get('id')!=completed[target].get('capture_id')
                    or capture.get('id') in seen or completed[target].get('capture_acknowledged')
                    or capture.get('result_path')!=completed[target].get('result_path')):
                raise ValueError('Invalid or duplicated pending capture')
            _validate_frame(capture['frame'])
            if (capture.get('source')!='simulation' or not single._finite(capture.get('elapsed_s'))
                    or not 0<=capture['elapsed_s']<=elapsed
                    or not isinstance(capture.get('door_fractions'),dict)
                    or any(k not in door_ids or not single._finite(v) or not 0<=v<=1 for k,v in capture['door_fractions'].items())):
                raise ValueError('Invalid pending capture metadata')
            seen.add(capture['id'])
        if seen!={r.get('capture_id') for r in completed.values() if not r['capture_acknowledged']}:
            raise ValueError('Checkpoint lost an unacknowledged capture')
        active=data.get('active')
        if active is not None:
            active_raw=active['plan'] if data['schema_version']==1 else referenced_plan(active,1024*1024)
            active_plan=single.validate_plan(active_raw)
            if index>=total or active_plan['target']['id']!=plan['target_ids'][index]:
                raise ValueError('Checkpoint active target mismatch')
            child_time=active.get('elapsed_s')
            if not single._finite(child_time) or not 0<=child_time<=active_plan['duration_s']:
                raise ValueError('Invalid active mission time')
            check=single.InspectionRun._from_validated_plan(active_plan,initial_joints=active['initial_joints'])
            check.elapsed_s=float(child_time)
            if not _frames_close(check.frame(),frame):raise ValueError('Checkpoint pose does not match its active mission')
        obj=cls.__new__(cls);obj._initialize(plan,frame['joints'],storage_root)
        obj.state='paused';obj.elapsed_s=float(elapsed);obj.distance_m=float(distance);obj.index=index;obj._last_frame=frame;obj._doors=dict(doors)
        obj.records=copy.deepcopy(records);obj._capture_pending=copy.deepcopy(pending);obj.obstacles=obstacles
        obj.obstacle_revision=revision;obj._attempts=dict(attempts);obj._replans=replans;obj.blocked_reason=data.get('blocked_reason')
        obj.recovery_events=copy.deepcopy(data.get('recovery_events',[]))
        if active is not None:
            obj.current_run=single.InspectionRun._from_validated_plan(active_plan,initial_joints=active['initial_joints'],
                result_dir=obj.run_dir/'cages')
            obj.current_run.elapsed_s=float(child_time);obj.current_run.pause()
        obj._checkpoint()
        return obj
