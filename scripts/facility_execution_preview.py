"""Native-view compatible laboratory rehearsal using the execution task contract.

No MuJoCo instance is constructed here. Existing CAD kinematic sampling is
reused for display only. The same operation IDs/targets used by the execution
runner drive this timeline; synthetic obstacle events preserve unfinished work.
"""
from __future__ import annotations
import copy
import json
import math
from pathlib import Path

import animalroom_mission as visual
from facility_execution import (build_execution_task,validate_profile,_validated_plan,
                                _finite,_vector,_require,_wrap,_hash)


def _preview_plan(plan):
    plan=_validated_plan(plan);profile=validate_profile(plan['profile']);task=build_execution_task(plan,profile)
    geometry=visual._cad_wheel_geometry();steering={m['steer_joint']:0. for m in geometry['modules'].values()}
    initial_steering=steering.copy();current=plan['start_pose_xyyaw'][:];stages=[]
    def stage(kind,duration,index,**kwargs):
        stages.append({'kind':kind,'duration_s':max(.1,float(duration)),
                       'start_pose_xyyaw':current[:],'target_pose_xyyaw':current[:],
                       'execution_operation_index':index,'execution_operation_id':task['operations'][index]['id'],**kwargs})
    def presteer(vx,wz,index):
        targets=visual._visual_wheel_targets(geometry,steering,vx,wz)
        change=max(abs(targets[k]-steering[k]) for k in targets)
        if change>1e-9:stage('presteer',change*math.pi/(2*visual.STEER_RATE_RAD_S),index,
                            steering_start_rad=steering.copy(),steering_target_rad=targets.copy())
        steering.update(targets)
    def turn(yaw,index,kind='aim'):
        delta=_wrap(yaw-current[2])
        if abs(delta)<1e-8:return
        presteer(0.,math.copysign(1.,delta),index)
        stage(kind,abs(delta)*math.pi/(2*visual.YAW_RATE_RAD_S),index,
              yaw_delta_rad=delta,wheel_travel_m=visual._visual_wheel_travel(geometry,steering,0.,delta))
        current[2]+=delta;stages[-1]['target_pose_xyyaw']=current[:]
    for index,op in enumerate(task['operations']):
        kind=op['kind'];target=op['target_pose_map_xyyaw']
        if kind=='navigate':
            length=math.dist(current[:2],target[:2]);heading=math.atan2(target[1]-current[1],target[0]-current[0])
            turn(heading,index,'turn');presteer(1.,0.,index)
            stage('navigate',length*math.pi/(2*op['speed_m_s']),index,distance_m=length,
                  wheel_travel_m=visual._visual_wheel_travel(geometry,steering,length,0.))
            current[:2]=target[:2];stages[-1]['target_pose_xyyaw']=current[:]
        elif kind=='aim':turn(target[2],index)
        elif kind=='gesture':stage('gesture',op['duration_s'],index,cue=op['cue'],elbow_deg=op['elbow_deg'],finger_rad=.22)
        elif kind=='dwell':stage('observe',op['duration_s'],index)
        elif kind=='capture':stage('capture',.1,index,sensor_data_verified=False)
        elif kind=='door_checkpoint':stage('door_checkpoint',.1,index,virtual=op.get('virtual') is True)
    result=copy.deepcopy(plan)
    result.update(stages=stages,initial_steering_rad=initial_steering,visual_4ws_geometry=geometry,
                  duration_s=sum(s['duration_s'] for s in stages),
                  validation={'task_contract_checked':True,'dynamics_checked':False,'physical_calibration_validated':False},
                  observation_view={'source':'lab_workflow_proxy','calibrated':False,'candidate_visible':None},
                  limitations=['Synthetic display only; not physical dynamics or measured sensing.',
                               'Lower shelf visit does not prove camera reachability.'])
    # Preserve original plan_hash externally; this private render timeline is
    # not an exported/newly authorized executable plan.
    return result,task


def summary(plan):
    preview,task=_preview_plan(plan)
    return {'title':'Laboratory · upper/lower shelf workflow','target_id':plan['target']['id'],
            'room_id':'LAB','distance_m':task['distance_m'],'duration_s':preview['duration_s'],
            'stage_count':len(preview['stages']),'source':'simulation','hardware_execution_eligible':False,
            'view_assumption':preview['observation_view']}


def save_plan(path,plan):
    plan=_validated_plan(plan);path=visual._storage_path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix(path.suffix+'.tmp');temp.write_text(json.dumps(plan,ensure_ascii=False,indent=2,allow_nan=False)+'\n');temp.replace(path)
    return path


def load_plan(path):
    path=visual._storage_path(path)
    _require(path.stat().st_size<=2*1024*1024,'Lab mission file exceeds 2 MiB')
    return _validated_plan(json.loads(path.read_text()))


def _point_segment_distance(point,start,end):
    dx,dy=end[0]-start[0],end[1]-start[1];length=dx*dx+dy*dy
    t=0. if length<1e-12 else max(0.,min(1.,((point[0]-start[0])*dx+(point[1]-start[1])*dy)/length))
    return math.hypot(point[0]-start[0]-t*dx,point[1]-start[1]-t*dy)


class LabExecutionRun:
    def __init__(self,plan,initial_joints=None,result_dir=None):
        self.plan=_validated_plan(plan);preview,self.task=_preview_plan(plan)
        self._engine=visual.InspectionRun._from_validated_plan(preview,initial_joints=initial_joints,result_dir=None)
        self.run_id=self._engine.run_id;self.obstacles=[];self._manual_paused=False;self._blocked=False;self._clear_count=0
        self.obstacle_revision=0;self.replan_count=0;self.capture_pending=[];self._capture_records=[];self._recorded=set()
        self._result_dir=None if result_dir is None else visual._storage_path(result_dir)/self.run_id
        self.result_path=None if self._result_dir is None else self._result_dir/'result.json'

    @property
    def elapsed_s(self):return self._engine.elapsed_s

    @property
    def state(self):return 'blocked' if self._blocked and not self._manual_paused else self._engine.state

    @property
    def door_fractions(self):return {}

    def frame(self):return self._engine.frame()

    def _active(self):
        index=self._engine.status()['stage_index'];stage=self._engine.plan['stages'][index]
        return stage,self.task['operations'][stage['execution_operation_index']]

    def _obstacle_blocks(self):
        stage,op=self._active()
        if op['kind'] not in ('navigate','aim','gesture'):return False
        current=self.frame()['base_pose']['xyz'][:2];goal=op['target_pose_map_xyyaw'][:2]
        radius=self.task['profile']['gesture_radius_m'] if op['kind']=='gesture' else self.task['geofence']['footprint_radius_m']
        radius+=self.task['geofence']['clearance_m']
        return any(_point_segment_distance((o['x'],o['y']),current,goal)<=radius+o['radius_m'] for o in self.obstacles)

    def advance(self,dt):
        _require(_finite(dt) and dt>=0,'Finite nonnegative preview step required')
        if self._engine.state in ('stopped','completed') or self._manual_paused:return self.frame()
        blocked=self._obstacle_blocks()
        if blocked:
            self._blocked=True;self._clear_count=0;self._engine.pause();return self.frame()
        if self._blocked:
            self._clear_count+=1
            if self._clear_count<5:return self.frame()
            self._blocked=False;self._engine.resume()
        frame=self._engine.advance(dt);stage,op=self._active()
        if op['kind']=='capture' and op['id'] not in self._recorded:
            self._recorded.add(op['id']);self._capture_records.append({'operation_id':op['id'],'target_id':op['target_id'],
                'status':'synthetic_checkpoint','measured_sensor_data':False,'animal_health_assessed':False})
        if self._engine.state=='completed':self._save_result()
        return frame

    def pause(self):
        self._manual_paused=True;self._engine.pause()

    def resume(self):
        if self._engine.state in ('completed','stopped'):return
        self._manual_paused=False
        if not self._blocked:self._engine.resume()

    def stop(self):
        self._blocked=False;self._manual_paused=False;self._engine.stop();self._save_result()

    def add_obstacle(self,obstacle):
        _require(isinstance(obstacle,dict) and all(_finite(obstacle.get(k)) for k in ('x','y','radius_m'))
                 and .02<=obstacle['radius_m']<=2.,'Invalid simulated obstacle')
        self.obstacles.append({'id':str(obstacle.get('id') or 'obstacle-'+str(len(self.obstacles)+1)),
                               **{k:float(obstacle[k]) for k in ('x','y','radius_m')}})
        _require(len(self.obstacles)<=32,'Too many simulated obstacles');self.obstacle_revision+=1

    def clear_obstacles(self):
        self.obstacles=[];self.obstacle_revision+=1

    def status(self):
        base=self._engine.status();stage,op=self._active();index=stage['execution_operation_index']
        done={r['target_id'] for r in self.task['operations'][:index]}
        if self.state!='completed':done.discard(op['target_id'])
        return dict(base,state=self.state,current_target_id=op['target_id'],target_id=op['target_id'],
                    current_index=index,operation_index=index,operation_id=op['id'],operation_kind=op['kind'],
                    room_id='LAB',waypoints_xy_m=copy.deepcopy(self.plan['waypoints_xy_m']),
                    completed_target_ids=sorted(done),completed_count=len(done),total_targets=len(self.task['target_ids']),
                    obstacle_revision=self.obstacle_revision,replan_count=self.replan_count,
                    blocked_reason='simulated pedestrian intersects current operation' if self._blocked else '',
                    result_path=str(self.result_path) if self.result_path and self.result_path.exists() else None,
                    measured_sensor_data=False,physical_execution_available=False)

    def _save_result(self):
        if self.result_path is None:return
        self.result_path.parent.mkdir(parents=True,exist_ok=True)
        result={'schema_version':1,'kind':'dengo_lab_rehearsal_result','source':'simulation','run_id':self.run_id,
                'plan_hash':self.plan['plan_hash'],'task_hash':self.task['task_hash'],'status':self.status(),
                'capture_checkpoints':self._capture_records,'measured_sensor_data':False,'physical_execution_performed':False,
                'animal_health_assessed':False,'dynamics_validated':False}
        self.result_path.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
