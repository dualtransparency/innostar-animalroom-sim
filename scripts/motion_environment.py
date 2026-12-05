"""Pure, immutable laboratory execution envelope; never opens an interface."""
import copy
import math
import re

KEYS={'schema_version','kind','profile_id','task_hash','alignment_hash','odometry_identity',
      'origin_odom_xyyaw','boundary_xy_m','exclusion_aabbs_xy_m','footprint_radius_m',
      'gesture_radius_m','clearance_m','speed_limit_m_s','range_policy'}

def finite(v):
    return type(v) in (int,float) and math.isfinite(v)

def vector(v,n):
    return isinstance(v,list) and len(v)==n and all(finite(x) and abs(x)<1e5 for x in v)

def validate_context(value,identity=None):
    if not isinstance(value,dict) or set(value)!=KEYS:
        raise ValueError('Invalid facility execution environment fields')
    if (type(value['schema_version']) is not int or value['schema_version']!=1 or
        value['kind']!='facility_execution_environment' or value['profile_id']!='lab' or
        value['range_policy']!='required'):
        raise ValueError('Only the qualified laboratory environment protocol is supported')
    if any(not isinstance(value[k],str) or not re.fullmatch('[a-f0-9]{64}',value[k]) for k in ('task_hash','alignment_hash')):
        raise ValueError('Task and alignment hashes are required')
    actual=value['odometry_identity']
    if (not isinstance(actual,dict) or set(actual)!={'boot_id','session_id','calibration_id'} or
        not all(isinstance(x,str) and 0<len(x)<=256 for x in actual.values()) or
        identity is not None and actual!=identity):
        raise ValueError('Laboratory alignment odometry identity changed')
    if not vector(value['origin_odom_xyyaw'],3):raise ValueError('Invalid laboratory origin')
    bounds=value['boundary_xy_m']
    if not vector(bounds,4) or not 1<=bounds[2]-bounds[0]<=100 or not 1<=bounds[3]-bounds[1]<=20:
        raise ValueError('Invalid measured laboratory bounds')
    boxes=value['exclusion_aabbs_xy_m']
    if not isinstance(boxes,list) or len(boxes)>32 or any(not vector(b,4) or b[0]>=b[2] or b[1]>=b[3] for b in boxes):
        raise ValueError('Invalid laboratory exclusion zones')
    for key,lo,hi in [('footprint_radius_m',math.hypot(.6,.6)/2,1.2),('gesture_radius_m',.7,1.5),
                      ('clearance_m',.05,.4),('speed_limit_m_s',.02,.25)]:
        if not finite(value[key]) or not lo<=value[key]<=hi:raise ValueError('Invalid environment '+key)
    return copy.deepcopy(value)

def local_xy(context,odom_pose):
    if not vector(list(odom_pose),3):raise ValueError('Invalid observed odometry pose')
    x,y,a=context['origin_odom_xyyaw'];dx,dy=odom_pose[0]-x,odom_pose[1]-y
    c,s=math.cos(a),math.sin(a)
    return [c*dx+s*dy,-s*dx+c*dy]

def _line_hits_box(a,b,box):
    lo,hi=0.,1.
    for k in range(2):
        d=b[k]-a[k]
        if abs(d)<1e-12:
            if a[k]<box[k] or a[k]>box[k+2]:return False
        else:
            p,q=sorted(((box[k]-a[k])/d,(box[k+2]-a[k])/d))
            lo,hi=max(lo,p),min(hi,q)
            if lo>hi:return False
    return True

def require_segment(context,start,end,*,gesture=False,extra_margin=0.):
    """Heading-independent enclosing circle, including an optional stopping margin."""
    radius=max(context['footprint_radius_m'],context['gesture_radius_m'] if gesture else 0.)+context['clearance_m']+extra_margin
    a,b=local_xy(context,start),local_xy(context,end);bounds=context['boundary_xy_m']
    if any(not bounds[k]+radius-1e-8<=p[k]<=bounds[k+2]-radius+1e-8 for p in (a,b) for k in range(2)):
        raise ValueError('Laboratory boundary envelope would be crossed')
    for box in context['exclusion_aabbs_xy_m']:
        expanded=[box[0]-radius,box[1]-radius,box[2]+radius,box[3]+radius]
        if _line_hits_box(a,b,expanded):raise ValueError('Laboratory shelf/exclusion envelope would be crossed')
    return True

def require_program(context,segments):
    for row in segments:
        if row['base_type']=='translate' and row['speed_limit_m_s']>context['speed_limit_m_s']+1e-9:
            raise ValueError('Program exceeds laboratory speed limit')
        gesture=row['arm_cue']!='none' or row['hand_cue']!='none'
        require_segment(context,row['start_pose_xyyaw'],row['target_pose_xyyaw'],gesture=gesture)

def require_live(context,odom,command=None,*,gesture=False):
    """Measured center plus a bounded stopping projection, independent of route progress."""
    pose=[odom[k] for k in ('x_m','y_m','yaw_rad')]
    require_segment(context,pose,pose,gesture=gesture)
    vx,vy=odom.get('vx_m_s',0.),odom.get('vy_m_s',0.)
    if not finite(vx) or not finite(vy):raise ValueError('Invalid measured velocity at laboratory boundary')
    vectors=[(vx,vy)]
    if command is not None:
        if not vector(list(command),3):raise ValueError('Invalid laboratory velocity command')
        if math.hypot(*command[:2])>context['speed_limit_m_s']+1e-9:raise ValueError('Laboratory command speed exceeded')
        vectors.append(command[:2])
    for vx,vy in vectors:
        speed=math.hypot(vx,vy)
        if speed<1e-8:continue
        distance=speed*.25+speed*speed/(2*.25)
        c,s=math.cos(pose[2]),math.sin(pose[2])
        end=[pose[0]+(c*vx-s*vy)*distance/speed,pose[1]+(s*vx+c*vy)*distance/speed,pose[2]]
        require_segment(context,pose,end,gesture=gesture)
