"""Pure environment policy, manual alignment and shared execution-task contract.

No device, IPC, service, subprocess, model or network operations. A task is a
proposal until a separate operator-started executor has obtained measured
feedback and backend validation. Manual one-pose alignment is never described
as a surveyed map or a drift-correcting localization system.
"""
from __future__ import annotations
import copy
import hashlib
import json
import math
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT/'simulation/config/facility_execution_profiles.json'
IDENTITY_KEYS = {'boot_id', 'session_id', 'calibration_id'}
OPERATION_KINDS = {'navigate','aim','gesture','dwell','capture','door_checkpoint'}


def _finite(value):
    return type(value) in (float,int) and math.isfinite(value)


def _vector(value,n):
    return isinstance(value,(list,tuple)) and len(value)==n and all(_finite(v) and abs(v)<1e6 for v in value)


def _canonical(value):
    return json.dumps(value,sort_keys=True,separators=(',',':'),ensure_ascii=False,allow_nan=False).encode()


def _hash(value):
    return hashlib.sha256(_canonical(value)).hexdigest()


def _identity(value):
    return isinstance(value,dict) and set(value)==IDENTITY_KEYS and all(isinstance(v,str) and 0<len(v)<=256 for v in value.values())


def _require(value,message):
    if not value:raise ValueError(message)


def _wrap(angle):
    return math.remainder(angle,2*math.pi)


def _transform(anchor,pose,inverse=False):
    _require(_vector(anchor,3) and _vector(pose,3),'Finite XY/yaw poses required')
    c,s=math.cos(anchor[2]),math.sin(anchor[2])
    if inverse:
        dx,dy=pose[0]-anchor[0],pose[1]-anchor[1]
        return [c*dx+s*dy,-s*dx+c*dy,_wrap(pose[2]-anchor[2])]
    return [anchor[0]+c*pose[0]-s*pose[1],anchor[1]+s*pose[0]+c*pose[1],_wrap(anchor[2]+pose[2])]


def load_profile(name='lab',overrides=None):
    """Load a bounded profile; dimensions are assumptions until operator confirmed."""
    data=json.loads(PROFILE_PATH.read_text())
    _require(name in data['profiles'],'Unknown execution environment')
    result=copy.deepcopy(data['profiles'][name])
    allowed={'width_m','length_m','shelf_side','shelf_depth_m','start_offset_m','clearance_m','speed_m_s','gesture_enabled'}
    changes=dict(overrides or {})
    _require(not set(changes)-allowed,'Unsupported environment setting')
    result.update(changes)
    return validate_profile(result)


def validate_profile(profile):
    _require(isinstance(profile,dict) and profile.get('profile_id') in ('lab','animalroom'),'Unknown execution profile')
    p=copy.deepcopy(profile)
    numeric={'width_m':(1.,20.),'length_m':(1.,100.),'shelf_depth_m':(0.,2.),
             'start_offset_m':(.45,2.),'clearance_m':(.05,.4),'speed_m_s':(.02,.25),'gesture_radius_m':(.7,1.5)}
    for name,(low,high) in numeric.items():
        _require(_finite(p.get(name)) and low<=p[name]<=high,'Invalid profile '+name)
    _require(_vector(p.get('footprint_m'),2) and all(.6<=v<=1.5 for v in p['footprint_m']),'Invalid robot footprint')
    _require(p.get('shelf_side') in ('left','right','none'),'Shelf side must be left, right or none')
    _require(type(p.get('gesture_enabled')) is bool,'Gesture policy must be explicit')
    _require(p['shelf_depth_m']<p['width_m']*.5 and p['start_offset_m']<p['length_m'],'Shelf/start does not fit room')
    # The modality policy is a closed declaration, not a user/model supplied
    # permission to promote semantic RGB or thermal into geometric evidence.
    lab=p['profile_id']=='lab'
    p['physical_execution_supported']=lab
    p['requires_surveyed_map']=not lab
    p['range_policy']='required'
    p['modality_roles']={
        'wheel_odometry':'required_motion_feedback',
        'four_way_range':'required_local_obstacle_feedback',
        'imu':'relative_heading_cross_check_when_valid',
        'rgb':'record_only_no_animal_or_map_matching' if lab else 'semantic_observation_pending_validation',
        'depth':'advisory_geometry_until_extrinsics_validated',
        'thermal':'record_only_no_animal_health_decisions' if lab else 'temperature_observation_pending_validation',
        'simulated_doors':'procedural_checkpoint_only' if lab else 'operator_verified_real_door_checkpoint',
    }
    p['dimensions_verified']=False
    p['profile_hash']=_hash({k:v for k,v in p.items() if k!='profile_hash'})
    return p


def observation_from_snapshot(snapshot,now_ns=None):
    """Normalize current measured base/range evidence without acquiring anything."""
    _require(isinstance(snapshot,dict),'Measured observation required')
    now_ns=time.monotonic_ns() if now_ns is None else now_ns
    _require(_finite(now_ns),'Finite current monotonic time required')
    if 'pose_xyyaw' in snapshot:
        result=copy.deepcopy(snapshot);stamp=result.get('captured_monotonic_s')
        _require(result.get('valid') is True and result.get('online',True) is True and _vector(result.get('pose_xyyaw'),3),'Measured pose unavailable')
        _require(_identity(result.get('odometry_identity')),'Measured odometry identity unavailable')
        _require(_finite(stamp) and 0<=now_ns/1e9-stamp<=.5,'Measured pose is stale or future dated')
        _require(type(result.get('stationary')) is bool,'Measured stationary status required')
        result['pose_xyyaw']=list(map(float,result['pose_xyyaw']))
        return result
    base=snapshot.get('base_pose') or {};stamp=base.get('source_stamp_ns');xyz=base.get('xyz');yaw=base.get('yaw_rad')
    if not _finite(yaw):
        q=base.get('quaternion_wxyz')
        if _vector(q,4) and abs(math.hypot(*q)-1)<1e-3:yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]))
    _require(base.get('valid') is True and _vector(xyz,3) and _finite(yaw),'Measured base pose unavailable')
    _require(_finite(stamp) and 0<=now_ns-stamp<=.5e9,'Measured base pose is stale or future dated')
    identity=base.get('identity');_require(_identity(identity),'Measured odometry identity unavailable')
    _require(snapshot.get('boot_id',identity['boot_id'])==identity['boot_id'],'Measured boot identity mismatch')
    wheel=(snapshot.get('modalities',{}).get('wheel_odometry') or {}).get('data') or {}
    velocity=[wheel.get(k) for k in ('vx_m_s','vy_m_s','wz_rad_s')]
    stationary=all(_finite(v) for v in velocity) and math.hypot(*velocity[:2])<=.005 and abs(velocity[2])<=.015
    channel_source=snapshot.get('modalities',{}).get('distance') or {};channels={}
    for name in ('front','right','rear','left'):
        item=(channel_source.get('channels') or {}).get(name) or {};value=item.get('distance_m');sample=item.get('source_stamp_ns')
        valid=(channel_source.get('valid') is True and channel_source.get('fresh') is True and item.get('valid') is True
               and item.get('direction_verified') is True and _finite(value) and 0<=value<=4
               and _finite(sample) and 0<=now_ns-sample<=.5e9)
        channels[name]={'available':bool(valid),'distance_m':value if valid else None,
                        'source_stamp_ns':sample if valid else None,'direction_verified':item.get('direction_verified') is True}
    return {'valid':True,'online':True,'pose_xyyaw':[float(xyz[0]),float(xyz[1]),float(yaw)],
            'odometry_identity':copy.deepcopy(identity),'captured_monotonic_s':stamp/1e9,
            'stationary':stationary,'ranges_available':all(c['available'] for c in channels.values()),
            'range_channels':channels,'source':'measured_wheel_odometry','global_localization_verified':False}


def make_alignment(profile,map_start_pose,snapshot,*,operator_confirmed,boundary_confirmed,now_ns=None):
    p=validate_profile(profile)
    _require(p['profile_id']=='lab','Animal-room mode requires surveyed map registration; one-pose lab alignment is insufficient')
    _require(_vector(map_start_pose,3),'Finite simulation doorway XY/yaw required')
    _require(operator_confirmed is True,'Confirm the physical robot center and forward direction match the selected simulated start')
    _require(boundary_confirmed is True,'Confirm measured lab boundaries, shelf side and shelf depth before alignment')
    obs=observation_from_snapshot(snapshot,now_ns)
    _require(obs['stationary'],'Robot must be stationary while recording the manual start alignment')
    result={'schema_version':1,'kind':'facility_manual_pose_alignment','profile_id':p['profile_id'],
            'profile_hash':p['profile_hash'],'map_anchor_xyyaw':list(map(float,map_start_pose)),
            'odom_anchor_xyyaw':obs['pose_xyyaw'],'odometry_identity':obs['odometry_identity'],
            'captured_monotonic_s':obs['captured_monotonic_s'],'operator_confirmed':True,
            'boundary_confirmed':True,'method':'manual_corresponding_pose','scale':1.,
            'survey_verified':False,'drift_correction_available':False,
            'requires_confirmation_after_reload':True}
    result['alignment_hash']=_hash(result)
    return result


def _check_alignment_document(alignment):
    _require(isinstance(alignment,dict) and alignment.get('kind')=='facility_manual_pose_alignment','A confirmed manual start alignment is required')
    _require(alignment.get('alignment_hash')==_hash({k:v for k,v in alignment.items() if k!='alignment_hash'}),'Alignment content changed')
    _require(alignment.get('operator_confirmed') is True and alignment.get('boundary_confirmed') is True
             and alignment.get('scale')==1. and alignment.get('survey_verified') is False,'Invalid manual alignment evidence')
    _require(_vector(alignment.get('map_anchor_xyyaw'),3) and _vector(alignment.get('odom_anchor_xyyaw'),3)
             and _identity(alignment.get('odometry_identity')),'Invalid alignment geometry or identity')
    return alignment


def validate_alignment(alignment,snapshot,*,now_ns=None,require_at_start=False):
    _check_alignment_document(alignment);obs=observation_from_snapshot(snapshot,now_ns)
    _require(obs['odometry_identity']==alignment['odometry_identity'],'Odometry boot/session/calibration changed; align the start again')
    if require_at_start:
        a,b=obs['pose_xyyaw'],alignment['odom_anchor_xyyaw']
        _require(obs['stationary'],'Robot is not stationary at the aligned start')
        _require(math.dist(a[:2],b[:2])<=.02 and abs(_wrap(a[2]-b[2]))<=math.radians(2),'Robot moved away from the confirmed starting pose')
    return copy.deepcopy(alignment)


def map_to_odom(alignment,pose):
    _check_alignment_document(alignment)
    return _transform(alignment['odom_anchor_xyyaw'],_transform(alignment['map_anchor_xyyaw'],pose,True))


def odom_to_map(alignment,pose):
    _check_alignment_document(alignment)
    return _transform(alignment['map_anchor_xyyaw'],_transform(alignment['odom_anchor_xyyaw'],pose,True))


def geofence_for_profile(profile,map_start_pose):
    p=validate_profile(profile);w,l,offset=p['width_m'],p['length_m'],p['start_offset_m']
    bounds=[-offset,-w/2,l-offset,w/2];exclusions=[]
    if p['shelf_side']=='left':exclusions=[[bounds[0],w/2-p['shelf_depth_m'],bounds[2],w/2]]
    elif p['shelf_side']=='right':exclusions=[[bounds[0],-w/2,bounds[2],-w/2+p['shelf_depth_m']]]
    return {'frame':'aligned_lab','map_anchor_xyyaw':list(map_start_pose),'boundary_xy_m':bounds,
            'exclusion_aabbs_xy_m':exclusions,'footprint_radius_m':math.hypot(*p['footprint_m'])/2,
            'clearance_m':p['clearance_m'],'dimensions_operator_confirmed':False}


def point_clear(geofence,pose_map,*,radius_m=None):
    local=_transform(geofence['map_anchor_xyyaw'],pose_map,True)
    r=(geofence['footprint_radius_m'] if radius_m is None else radius_m)+geofence['clearance_m']
    x,y=local[:2];x0,y0,x1,y1=geofence['boundary_xy_m']
    if not x0+r-1e-9<=x<=x1-r+1e-9 or not y0+r-1e-9<=y<=y1-r+1e-9:return False
    for a,b,c,d in geofence['exclusion_aabbs_xy_m']:
        nx,ny=min(max(x,a),c),min(max(y,b),d)
        if math.hypot(x-nx,y-ny)<r-1e-9:return False
    return True


def segment_clear(geofence,start_map,end_map,*,radius_m=None):
    """Conservative closed AABB sweep against shelf; convex room boundary exact."""
    if not point_clear(geofence,start_map,radius_m=radius_m) or not point_clear(geofence,end_map,radius_m=radius_m):return False
    a=_transform(geofence['map_anchor_xyyaw'],start_map,True);b=_transform(geofence['map_anchor_xyyaw'],end_map,True)
    r=(geofence['footprint_radius_m'] if radius_m is None else radius_m)+geofence['clearance_m']
    for x0,y0,x1,y1 in geofence['exclusion_aabbs_xy_m']:
        lo,hi=0.,1.
        for origin,delta,lower,upper in ((a[0],b[0]-a[0],x0-r,x1+r),(a[1],b[1]-a[1],y0-r,y1+r)):
            if abs(delta)<1e-12:
                if origin<lower or origin>upper:lo,hi=1.,0.;break
            else:
                entry,leave=sorted(((lower-origin)/delta,(upper-origin)/delta));lo,hi=max(lo,entry),min(hi,leave)
        if lo<=hi:return False
    return True


def make_lab_plan(profile=None,start_pose=None):
    """Same metered workflow at upper/lower shelf stations; never invent animals."""
    p=load_profile() if profile is None else validate_profile(profile)
    _require(p['profile_id']=='lab','Lab preset requires lab profile')
    anchor=[0.,0.,0.] if start_pose is None else list(start_pose)
    _require(_vector(anchor,3),'Finite lab starting pose required')
    fence=geofence_for_profile(p,anchor);forward=min(4.5,p['length_m']-p['start_offset_m']-1.)
    _require(forward>=1.5,'Lab is too short for the shelf inspection preset')
    side=1. if p['shelf_side']!='right' else -1.;yaw=side*math.pi/2
    current=anchor[:];legs=[]
    for index,(x,tier) in enumerate(((forward*.5,'upper'),(forward*.5,'lower'),(forward,'upper'),(forward,'lower'))):
        goal=_transform(anchor,[x,0.,yaw]);target_id=f'LAB-{index+1}-{tier.upper()}'
        shelf_y=side*(p['width_m']/2-p['shelf_depth_m']/2)
        position=_transform(anchor,[x,shelf_y,0.])[:2]+[1.5 if tier=='upper' else .65]
        legs.append({'target':{'id':target_id,'room_id':'LAB','tier':tier,'label':f'{tier} shelf workflow checkpoint',
                              'compartment_id':f'LAB-{index+1}-'+('U' if tier=='upper' else 'D'),
                              'approach':goal[:],'position':position},
                     'start_pose_xyyaw':current[:],'goal_pose_xyyaw':goal,'waypoints_xy_m':[current[:2],goal[:2]],
                     'speed_m_s':p['speed_m_s'],'dwell_s':3.,'gesture':p['gesture_enabled'],
                     'crossed_door_ids':[]})
        current=goal[:]
    legs.append({'target':{'id':'LAB-RETURN','room_id':'LAB','tier':'none','label':'Return to doorway anchor',
                          'compartment_id':'LAB-RETURN','approach':anchor[:],'position':[*anchor[:2],.8]},
                 'start_pose_xyyaw':current[:],'goal_pose_xyyaw':anchor[:],'waypoints_xy_m':[current[:2],anchor[:2]],
                 'speed_m_s':p['speed_m_s'],'dwell_s':1.,'gesture':False,'crossed_door_ids':[]})
    plan={'schema_version':1,'kind':'dengo_lab_mission','source':'simulation','scenario':'lab',
          'hardware_execution_eligible':False,'start_pose_xyyaw':anchor,'profile_hash':p['profile_hash'],
          'map_frame':'laboratory_manual_anchor','legs':legs,'target_ids':[r['target']['id'] for r in legs],
          'geofence':fence,'profile':p,'target':copy.deepcopy(legs[0]['target']),
          'goal_pose_xyyaw':anchor[:],'waypoints_xy_m':[anchor[:2]]+[r['goal_pose_xyyaw'][:2] for r in legs],
          'distance_m':2*forward,'duration_s':2*forward/p['speed_m_s']+40.,
          'dwell_s':3.,'gesture':p['gesture_enabled'],'initial_door_fractions':{},'dynamic_obstacles':[],
          'semantic_policy':'workflow_only_no_animal_recognition',
          'camera_lower_shelf_visibility_verified':False}
    plan['plan_hash']=_hash(plan)
    return plan


def _validated_plan(plan):
    _require(isinstance(plan,dict) and plan.get('kind') in ('dengo_lab_mission','dengo_inspection_mission','dengo_patrol_mission'),'Unsupported mission type')
    _require(plan.get('plan_hash')==_hash({k:v for k,v in plan.items() if k!='plan_hash'}),'Mission hash differs from its content')
    if plan['kind']=='dengo_lab_mission':
        _require(plan.get('source')=='simulation' and plan.get('hardware_execution_eligible') is False,'Lab mission must remain a proposal')
        return copy.deepcopy(plan)
    if plan['kind']=='dengo_inspection_mission':
        from animalroom_mission import validate_plan
    else:
        from animalroom_patrol import validate_plan
    return validate_plan(plan)


def build_execution_task(plan,profile,alignment=None):
    """Preserve semantic stages and map goals; never shrink a route to fit the lab."""
    p=validate_profile(profile);plan=_validated_plan(plan);anchor=plan['start_pose_xyyaw']
    if plan['kind']=='dengo_lab_mission':
        _require(p['profile_id']=='lab' and plan.get('profile_hash')==p['profile_hash'],'Lab preset environment changed; regenerate its plan')
    _require(_vector(anchor,3),'Mission start is not a finite pose')
    if alignment is not None:
        _check_alignment_document(alignment)
        _require(alignment['profile_hash']==p['profile_hash'],'Environment changed after alignment')
        _require(math.dist(alignment['map_anchor_xyyaw'][:2],anchor[:2])<1e-8 and abs(_wrap(alignment['map_anchor_xyyaw'][2]-anchor[2]))<1e-8,'Mission start differs from the confirmed simulated anchor')
    fence=geofence_for_profile(p,anchor);operations=[];previous=list(anchor);distance=0.
    def add(kind,target,**extra):
        operations.append({'id':f'op-{len(operations)+1:04d}','kind':kind,'target_id':target,
                           'start_pose_map_xyyaw':previous[:],'target_pose_map_xyyaw':previous[:],**extra})
    legs=plan.get('legs',[plan]);_require(isinstance(legs,list) and 1<=len(legs)<=64,'Mission needs 1–64 inspection legs')
    for leg_index,leg in enumerate(legs):
        target=(leg.get('target') or {}).get('id');_require(isinstance(target,str) and 0<len(target)<=128,'Unknown mission target')
        goal=leg.get('goal_pose_xyyaw');_require(_vector(goal,3),'Invalid observation pose')
        for door in leg.get('crossed_door_ids',[]):
            add('door_checkpoint',target,door_id=str(door)[:128],mode='procedural_only' if p['profile_id']=='lab' else 'operator_verified',virtual=p['profile_id']=='lab',duration_s=0.)
        points=leg.get('waypoints_xy_m');_require(isinstance(points,list) and 1<=len(points)<=512 and all(_vector(v,2) for v in points),'Invalid mission route')
        _require(math.dist(points[0],previous[:2])<=.03,'Mission leg starts away from the previous endpoint')
        for end in points[1:]:
            length=math.dist(previous[:2],end)
            if length<1e-8:continue
            _require(length>=.015,'Route contains an unexecutable sub-1.5 cm displacement')
            count=math.ceil(length-1e-10);begin=previous[:]
            _require(count<=128 and len(operations)+count<=512,'Mission exceeds bounded task size')
            heading=math.atan2(end[1]-begin[1],end[0]-begin[0])
            for i in range(1,count+1):
                target_pose=[begin[0]+(end[0]-begin[0])*i/count,begin[1]+(end[1]-begin[1])*i/count,heading]
                if p['profile_id']=='lab':_require(segment_clear(fence,previous,target_pose),'Route does not fit measured lab boundaries/shelf envelope; select a local segment or the lab preset (no scaling)')
                add('navigate',target,target_pose_map_xyyaw=target_pose,leg_index=leg_index,
                    speed_m_s=min(p['speed_m_s'],float(leg.get('speed_m_s',p['speed_m_s']))),duration_s=None)
                distance+=math.dist(previous[:2],target_pose[:2]);previous=target_pose
        _require(math.dist(previous[:2],goal[:2])<=.03,'Route endpoint differs from observation point')
        if abs(_wrap(goal[2]-previous[2]))>=math.radians(1.):
            add('aim',target,target_pose_map_xyyaw=[*previous[:2],goal[2]],duration_s=None);previous=[*previous[:2],goal[2]]
        if p['gesture_enabled'] and leg.get('gesture') is True:
            if p['profile_id']=='lab':_require(point_clear(fence,previous,radius_m=p['gesture_radius_m']),'Observation point lacks the configured arm/hand gesture clearance')
            add('gesture',target,cue='right_elbow_four_fingers',elbow_deg=20.,finger_raw_delta=-24.,duration_s=4.)
        dwell=leg.get('dwell_s',3.);_require(_finite(dwell) and 0<dwell<=60,'Invalid observation dwell')
        add('dwell',target,duration_s=float(dwell))
        if target!='LAB-RETURN':add('capture',target,duration_s=0.,modalities=['rgb','thermal','depth','four_way_range'],
                                  capture_required=p['profile_id']!='lab',evaluation='record_availability_only' if p['profile_id']=='lab' else 'semantic_inspection_pending_validation')
    _require(operations and len(operations)<=512,'Empty or excessive execution task')
    task={'schema_version':1,'kind':'facility_execution_task','source_plan_hash':plan['plan_hash'],
          'profile_id':p['profile_id'],'profile':p,'map_start_pose_xyyaw':list(anchor),'operations':operations,
          'geofence':fence,'distance_m':distance,'target_ids':[r['target']['id'] for r in legs],
          'alignment_hash':alignment.get('alignment_hash') if alignment else None,
          'odometry_identity':copy.deepcopy(alignment['odometry_identity']) if alignment else None,
          'physical_execution_supported':p['physical_execution_supported'],'hardware_execution_eligible':False,
          'requirements':['fresh_feedback','same_odometry_identity','explicit_operator_start','backend_compiler_preview',
                          'verified_boundaries','valid_four_way_range','backend_geofence_enforcement'],
          'warnings':['Manual origin alignment does not correct odometry drift.',
                      'RGB and thermal are observations, not evidence that the real lab matches animal-room imagery.',
                      'Lower shelf labels do not prove physical camera visibility.']}
    if p['profile_id']=='animalroom':task['requirements']+=['surveyed_map_registration','real_door_state','verified_sensor_extrinsics']
    task['task_hash']=_hash(task)
    return validate_task(task)


def validate_task(task):
    _require(isinstance(task,dict) and task.get('kind')=='facility_execution_task' and task.get('schema_version')==1,'Invalid execution task')
    _require(task.get('task_hash')==_hash({k:v for k,v in task.items() if k!='task_hash'}),'Execution task changed after review')
    profile=validate_profile(task.get('profile'))
    _require(profile==task['profile'] and task.get('profile_id')==profile['profile_id'],'Execution profile mismatch')
    _require(task.get('geofence')==geofence_for_profile(profile,task.get('map_start_pose_xyyaw')),'Task boundary differs from its configured environment')
    _require(task.get('physical_execution_supported')==profile['physical_execution_supported'],'Task physical-support declaration differs from profile')
    operations=task.get('operations');_require(isinstance(operations,list) and 1<=len(operations)<=512,'Invalid operation queue')
    ids=[]
    for op in operations:
        _require(isinstance(op,dict) and op.get('kind') in OPERATION_KINDS and isinstance(op.get('id'),str),'Invalid task operation')
        _require(_vector(op.get('start_pose_map_xyyaw'),3) and _vector(op.get('target_pose_map_xyyaw'),3),'Invalid operation target')
        ids.append(op['id'])
        if op['kind']=='navigate':_require(_finite(op.get('speed_m_s')) and .02<=op['speed_m_s']<=.5,'Invalid navigation speed')
        if profile['profile_id']=='lab':
            _require(segment_clear(task['geofence'],op['start_pose_map_xyyaw'],op['target_pose_map_xyyaw']),'Task path leaves confirmed environment')
            if op['kind']=='gesture':
                _require(point_clear(task['geofence'],op['target_pose_map_xyyaw'],radius_m=profile['gesture_radius_m']),'Task gesture reaches boundary or shelf')
    _require(len(set(ids))==len(ids),'Operation IDs must be unique')
    _require(task.get('hardware_execution_eligible') is False,'Task creation cannot authorize hardware')
    return copy.deepcopy(task)


def proposal_for_operation(task,index,snapshot,alignment,now_ns=None):
    """Build one standard proposal at a fresh reference; goals stay map-fixed."""
    task=validate_task(task);validate_alignment(alignment,snapshot,now_ns=now_ns)
    _require(task['alignment_hash']==alignment['alignment_hash'] and task['odometry_identity']==alignment['odometry_identity'],'Task is not bound to this confirmed alignment')
    _require(type(index) is int and 0<=index<len(task['operations']),'Invalid operation index')
    obs=observation_from_snapshot(snapshot,now_ns);current=obs['pose_xyyaw'];op=task['operations'][index]
    target=map_to_odom(alignment,op['target_pose_map_xyyaw']);kind=op['kind'];proposal=None;complete=False;repeat=False
    if task['profile_id']=='lab':
        current_map=odom_to_map(alignment,current)
        _require(point_clear(task['geofence'],current_map),'Current robot footprint is outside the confirmed lab free area')
        if kind=='navigate':_require(segment_clear(task['geofence'],current_map,op['target_pose_map_xyyaw']),'Current-to-target route leaves confirmed lab free area')
        if kind=='gesture':_require(point_clear(task['geofence'],current_map,radius_m=task['profile']['gesture_radius_m']),'Current arm/hand gesture envelope reaches the lab boundary or shelf')
    if kind in ('aim','gesture'):_require(math.dist(current[:2],target[:2])<=.03,'Reach the observation point before aiming or gesturing')
    source={'type':'waypoints' if kind=='navigate' else 'preset','id':task['task_hash'][:20]+':'+op['id'],
            'title':'实验室验证 '+op['kind']+' '+op['target_id']}
    if kind=='navigate':
        complete=math.dist(current[:2],target[:2])<=.015
        if not complete:
            proposal={'schema_version':1,'kind':'motion_proposal','source':source,'motion':{
                'type':'waypoints','points_xy_m':[target[:2]],'heading_policy':'face_next_segment',
                'speed_m_s':op['speed_m_s'],'upper_body_cue':'none',
                'reference_odom_identity':obs['odometry_identity'],'reference_pose_xyyaw':current[:]}}
    elif kind in ('aim','gesture'):
        delta=_wrap(target[2]-current[2]) if kind=='aim' else 0.
        complete=kind=='aim' and abs(delta)<math.radians(2.)
        if not complete:
            steps=[];remaining=delta
            for _ in range(4 if kind=='aim' else 1):
                turn=max(-math.radians(15),min(math.radians(15),remaining))
                if kind=='aim' and abs(turn)<math.radians(2.):break
                steps.append({'duration_s':4.,'dx_m':0.,'dy_m':0.,'yaw_deg':math.degrees(turn),
                    'arm_cue':'right' if kind=='gesture' else 'none','elbow_delta_deg':20. if kind=='gesture' else 0.,
                    'hand_cue':'right' if kind=='gesture' else 'none','finger_raw_delta':-24. if kind=='gesture' else 0.})
                remaining-=turn
            repeat=kind=='aim' and abs(remaining)>=math.radians(2.)
            proposal={'schema_version':1,'kind':'motion_proposal','source':source,'motion':{'type':'semantic_steps','steps':steps}}
    return {'proposal':proposal,'complete':complete,'needs_repeat':repeat,
            'target_pose_odom_xyyaw':target,'operation_id':op['id'],'kind':kind}


def rehearsal(task,events=None):
    """Offline task-contract audit with deterministic injected interaction events.

    This exercises sequencing and recovery choices, not motor dynamics. A
    blocked route retains the operation and remaining targets; it is not
    labelled completed just because a simulated time interval has elapsed.
    """
    task=validate_task(task);events=events or [];_require(isinstance(events,list) and len(events)<=64,'Too many rehearsal events')
    injected={}
    for event in events:
        _require(isinstance(event,dict) and event.get('kind') in ('pedestrian','blocked','missing_range','tracking_error','cancel'),'Unknown rehearsal event')
        index=event.get('operation_index',0);_require(type(index) is int and 0<=index<len(task['operations']),'Invalid event operation')
        injected.setdefault(index,[]).append(event)
    trace=[];state='completed';completed=0
    for index,op in enumerate(task['operations']):
        for event in injected.get(index,[]):
            if event['kind']=='pedestrian':
                trace.extend([{'operation_id':op['id'],'state':'paused_for_pedestrian','retained_goal':op['target_id']},
                              {'operation_id':op['id'],'state':'resume_after_fresh_clear_samples','retained_goal':op['target_id']}])
            else:
                state={'blocked':'needs_local_replan','missing_range':'waiting_for_feedback','tracking_error':'alignment_review_required','cancel':'cancelled'}[event['kind']]
                trace.append({'operation_id':op['id'],'state':state,'retained_goal':op['target_id']});break
        if state!='completed':break
        if op['kind']=='door_checkpoint' and op['mode']=='operator_verified':
            state='waiting_for_door_confirmation';trace.append({'operation_id':op['id'],'state':state});break
        trace.append({'operation_id':op['id'],'kind':op['kind'],'state':'rehearsed',
                      'evidence':'procedural_only' if op['kind']=='door_checkpoint' else 'synthetic_task_contract',
                      'sensor_data_available':None if op['kind']=='capture' else 'not_requested'})
        completed+=1
    return {'schema_version':1,'kind':'facility_task_rehearsal','task_hash':task['task_hash'],
            'alignment_hash':task.get('alignment_hash'),'passed':state=='completed','state':state,
            'operations_rehearsed':completed,'operations_total':len(task['operations']),'trace':trace,
            'remaining_operation_ids':[r['id'] for r in task['operations'][completed:]],
            'physical_execution_performed':False,'dynamics_validated':False,'real_sensor_data_used':False,
            'semantic_domain':task['profile_id'],'plan_distance_m':task['distance_m'],
            'warnings':list(task['warnings'])}
