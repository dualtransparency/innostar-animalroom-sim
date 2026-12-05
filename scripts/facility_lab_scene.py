"""Generate an editable laboratory display scene, with no animals or actuators.

Only cache artifacts are written. This is a measured-dimension preparation
template, not a reconstruction of the current room or a physical clearance claim.
The same profile and doorway anchor define the display and execution geofence.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from facility_execution import load_profile, validate_profile, make_lab_plan

DEFAULT_CACHE=Path.home()/'.cache/dengo/lab-scenes'
REVISION='dengo-laboratory-template-v1'


def _canonical(value):
    return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()


def _pose(value):
    value=[0.,0.,0.] if value is None else value
    if not isinstance(value,(list,tuple)) or len(value)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>1e4 for v in value):
        raise ValueError('Lab display start must be a finite XY/yaw pose')
    return [float(value[0]),float(value[1]),math.remainder(float(value[2]),2*math.pi)]


def _write(path,text):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(prefix='.'+path.name+'.',suffix='.tmp',dir=path.parent)
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as stream:stream.write(text)
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)


def set_active_profile(profile,start_pose=None,*,cache_dir=DEFAULT_CACHE):
    """Persist dimensions/reference only; never persist trusted physical alignment."""
    profile=validate_profile(profile)
    if profile['profile_id']!='lab':raise ValueError('Laboratory display requires the lab profile')
    record={'schema_version':1,'kind':'lab_display_profile','profile':profile,'start_pose_xyyaw':_pose(start_pose)}
    path=Path(cache_dir)/'active_profile.json';_write(path,json.dumps(record,indent=2,allow_nan=False)+'\n')
    return path


def active_profile(*,cache_dir=DEFAULT_CACHE):
    path=Path(cache_dir)/'active_profile.json'
    if not path.exists():return load_profile('lab'),[0.,0.,0.]
    if path.stat().st_size>32*1024:raise ValueError('Lab display settings exceed size limit')
    record=json.loads(path.read_text())
    if not isinstance(record,dict) or record.get('kind')!='lab_display_profile' or record.get('schema_version')!=1:
        raise ValueError('Invalid laboratory display settings')
    profile=validate_profile(record.get('profile'))
    if profile['profile_id']!='lab':raise ValueError('Saved display profile is not a laboratory')
    return profile,_pose(record.get('start_pose_xyyaw'))


def build_lab_assets(profile=None,start_pose=None):
    """Return (MJCF text, semantic scene) from the exact local execution profile."""
    profile=validate_profile(profile or load_profile('lab'))
    if profile['profile_id']!='lab':raise ValueError('Laboratory display requires the lab profile')
    anchor=_pose(start_pose);w=profile['width_m'];length=profile['length_m'];offset=profile['start_offset_m']
    side=profile['shelf_side'];depth=profile['shelf_depth_m'];c,s=math.cos(anchor[2]),math.sin(anchor[2])
    low,high=-offset,length-offset
    def world(x,y,z=0.):return [anchor[0]+c*x-s*y,anchor[1]+s*x+c*y,z]
    def text(values):return ' '.join(f'{v:.10g}' for v in values)
    model=ET.Element('mujoco',model='Dengo laboratory validation')
    ET.SubElement(model,'compiler',angle='radian')
    ET.SubElement(model,'option',gravity='0 0 -9.81',timestep='.002')
    visual=ET.SubElement(model,'visual');ET.SubElement(visual,'global',offwidth='1280',offheight='800')
    ET.SubElement(visual,'headlight',ambient='.5 .5 .5',diffuse='.6 .6 .6',specular='.1 .1 .1')
    ET.SubElement(visual,'rgba',haze='.02 .025 .035 1')
    worldbody=ET.SubElement(model,'worldbody')
    ET.SubElement(worldbody,'light',name='lab_light',pos=text(world(length/2-offset,0,4)),dir='0 0 -1',diffuse='.8 .8 .8',castshadow='false')
    body=ET.SubElement(worldbody,'body',name='lab_reference',pos=text([anchor[0],anchor[1],0]),quat=text([math.cos(anchor[2]/2),0,0,math.sin(anchor[2]/2)]))
    boxes=[]
    def box(name,center,size,color,*,collision=False,semantic=None):
        ET.SubElement(body,'geom',name=name,type='box',pos=text(center),size=text([v/2 for v in size]),
                      rgba=text(color),contype='1' if collision else '0',conaffinity='1' if collision else '0',group='0')
        # Conservative world AABB for the existing geometry-review interface.
        world_size=[abs(c)*size[0]+abs(s)*size[1],abs(s)*size[0]+abs(c)*size[1],size[2]]
        boxes.append({'id':name,'type':'box','center':world(*center),'size':world_size,
                      'collision':collision,'semantic_id':semantic or name,'source':'lab_template_not_as_built'})
    box('lab_floor',[(low+high)/2,0,-.025],[length,w,.05],[.26,.28,.32,1])
    edge_color=[.40,.54,.72,1]
    for y,name in ((-w/2,'right'),(w/2,'left')):
        box('lab_boundary_'+name,[(low+high)/2,y,.004],[length,.025,.008],edge_color)
    for x,name in ((low,'entry'),(high,'far')):
        box('lab_boundary_'+name,[x,0,.004],[.025,w,.008],edge_color)
    box('lab_origin_cross_x',[0,0,.009],[.22,.018,.006],[.90,.15,.10,1])
    box('lab_origin_cross_y',[0,0,.009],[.018,.22,.006],[.90,.15,.10,1])
    for index,y in enumerate((-.12,.12)):
        ET.SubElement(body,'geom',name=f'lab_forward_arrow_{index}',type='capsule',
            fromto=text([.18,y,.012,.40,0,.012]),size='.01',rgba='.90 .15 .10 1',contype='0',conaffinity='0')
    plan=make_lab_plan(profile,anchor);targets=[]
    direction=1. if side!='right' else -1.;shelf_y=direction*(w/2-depth/2)
    station_x=[min(4.5,length-offset-1.)*.5,min(4.5,length-offset-1.)]
    if side!='none':
        rack_span=max(.2,length-.35);rack_mid=(low+high)/2
        for x in (low+.12,station_x[0],station_x[1],high-.12):
            for y in (shelf_y-depth*.42,shelf_y+depth*.42):
                box(f'lab_rack_post_{len(boxes)}',[x,y,.85],[.035,.035,1.7],[.65,.67,.71,1],collision=True,semantic='lab_shelf')
        for z in (.45,1.15):
            box(f'lab_rack_level_{int(z*100)}',[rack_mid,shelf_y,z],[rack_span,depth,.035],[.53,.57,.63,1],collision=True,semantic='lab_shelf')
        for station,x in enumerate(station_x,1):
            for tier,z in (('lower',.61),('upper',1.33)):
                box(f'lab_equipment_{station}_{tier}',[x,shelf_y,z],[.42,max(.06,depth*.66),.28],
                    [.51,.48,.44,1] if tier=='lower' else [.33,.40,.51,1],collision=True,semantic=f'lab_equipment_{station}')
    for station,x in enumerate(station_x,1):
        for suffix,tier,z in (('D','lower',.65),('U','upper',1.5)):
            code='R' if side=='right' else 'L';target_id=f'OBS-LAB-{code}-{suffix}-{station}'
            approach=world(x,0)[:2]+[math.remainder(anchor[2]+direction*math.pi/2,2*math.pi)]
            targets.append({'id':target_id,'room_id':'LAB','cage_id':f'LAB-STATION-{station}',
                            'compartment_id':target_id,'position':world(x,shelf_y,z),'approach':approach,
                            'tier':tier,'label':f'Equipment station {station} / {tier}',
                            'animal_expected':False,'camera_visibility_verified':False})
    corners=[world(x,y) for x in (low,high) for y in (-w/2,w/2)]
    bounds=[min(p[0] for p in corners),min(p[1] for p in corners),max(p[0] for p in corners),max(p[1] for p in corners)]
    scene={'schema':'dengo-laboratory-scene-v1','variant':'lab','units':'metres','frame':'laboratory_map',
           'window_title':'Dengo laboratory validation','bounds':bounds,'robot_spawn':anchor,
           'rooms':[{'id':'LAB','bounds':bounds,'height':2.5,'label':'Laboratory validation area'}],
           'boxes':boxes,'doors':[],'inspection_targets':targets,'animal_instances':[],
           'task_targets':[copy_leg['target'] for copy_leg in plan['legs']],
           'config':{'source_status':'operator_dimension_template_NOT_as_built','profile':profile,
                     'starting_reference':'robot base centre at doorway; +X forward, +Y left',
                     'shelf_heights_m':[.45,1.15],'shelf_heights_measured':False,
                     'camera_semantic_domain':'equipment_not_animals','doors_are_physical':False},
           'physical_calibration_validated':False,'dynamics_validated':False}
    return ET.tostring(model,encoding='unicode'),scene


def lab_resources(profile=None,start_pose=None,*,cache_dir=DEFAULT_CACHE):
    """Return environment/scene files for the existing MuJoCo composition loader."""
    if profile is None:
        profile,stored_start=active_profile(cache_dir=cache_dir)
        if start_pose is None:start_pose=stored_start
    xml,scene=build_lab_assets(profile,start_pose)
    digest=hashlib.sha256(_canonical({'revision':REVISION,'scene':scene})).hexdigest()
    folder=Path(cache_dir)/digest;environment=folder/'environment.xml';scene_file=folder/'scene.json'
    if not environment.exists() or environment.read_text()!=xml:_write(environment,xml)
    document=json.dumps(scene,indent=2,allow_nan=False)+'\n'
    if not scene_file.exists() or scene_file.read_text()!=document:_write(scene_file,document)
    return {'environment':environment,'scene':scene_file,'animal_motion':None,
            'repository':Path(__file__).resolve().parents[1],'revision':REVISION,'profile_hash':scene['config']['profile']['profile_hash']}
