"""Build a separate, explicitly raster-derived dog-room design proposal."""
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np
from dog_geometry import dog_cage_parts, beagle_geometry
from scene_export import export_mjcf

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from sim.animal_motion import AnimalMotion
from sim.doors import door_frame

OUT=ROOT/'assets/dogroom';OUT.mkdir(parents=True,exist_ok=True)
cfg=json.loads((ROOT/'config/dog_layout.json').read_text());cs=cfg['cages']
scene=dict(schema='innostar-scene-v5',variant='dogroom',units='metres',frame='dog_facility_world',
    window_title='InnoStar DogRoom v1 | Beagle / Mission / Views / Scene Graph',
    config=cfg,boxes=[],parts=[],labels=[],rooms=[],doors=[],inspection_targets=[],animal_instances=[],
    robot_spawn=[1.5,14.7,-math.pi/2],bounds=[-8.1,-.4,11.1,16.2],robot_navigation_height=1.9,default_space_id='1306')
graph=dict(schema='innostar-scene-graph-v1',variant='dogroom',units='metres',frame=scene['frame'],nodes=[],edges=[],
    raster_calibration=cfg['raster_calibration'])
def node(id,kind,**kw):graph['nodes'].append(dict(id=id,type=kind,**kw))
def edge(a,b,relation,**kw):graph['edges'].append(dict(source=a,target=b,relation=relation,**kw))
def box(id,c,s,mat='wall',collision=True,sid=None,**kw):
    scene['boxes'].append(dict(id=id,type='box',center=c,size=s,material=mat,collision=collision,semantic_id=sid or id,**kw))
def floor(sid,b,mat='floor'):
    x0,y0,x1,y1=b;box('floor_'+sid,[(x0+x1)/2,(y0+y1)/2,-.07],[x1-x0,y1-y0,.14],mat,sid=sid)
def label(text,p,front=None):
    d=dict(id='LABEL-'+text,text=text,position=p,size=.037,semantic_id=text,
        rotation=[math.pi/2,0,0 if front==-1 else math.pi] if front else [0,0,0])
    if front:d.update(physical_plate=True,dimensions=[.35,.07,.0006],xyaxes=[1,0,0,0,0,1] if front<0 else [-1,0,0,0,0,1])
    else:d['size']=.3
    scene['labels'].append(d)

node('facility','facility',source=cfg['source'],source_status=cfg['source_status'])
node('floor1','floor');edge('facility','floor1','contains')
for sid,kind,b in [('1306','anteroom',[.15,0,2.85,12.95]),('1302','corridor',[-7.65,13.25,10.65,15.85])]:
    node(sid,kind,bounds=b,source_status='raster_reconstruction_with_crop_closure');edge('floor1',sid,'contains');floor(sid,b,'corridor')
    label(sid,[(b[0]+b[2])/2,(b[1]+b[3])/2,.012])
# North mixed corridor and preparation-area simulation boundaries.
box('north_crop',[1.5,15.975,1.5],[18.8,.25,3],sid='1302')
for x in [-7.775,10.775]:box(f'corridor_end_{x}',[x,14.55,1.5],[.25,2.6,3],sid='1302')
box('prep_south',[1.5,-.125,1.5],[3,.25,3],sid='1306')
for x in [0.,3.]:box(f'prep_lower_side_{x}',[x,.625,1.5],[.30,1.25,3],sid='1306')
for lo,hi in [(-7.65,.875),(2.125,10.65)]:
    box(f'corridor_south_{lo}',[(lo+hi)/2,13.1,1.5],[hi-lo,.30,3],sid='1302')

def add_door(did,a,b,center,yaw):
    d=dict(id=did,spaces=[a,b],center=center,inward_yaw_rad=yaw,
        joint=did+'_hinge',actuator=did+'_motor',initial_state='closed',open_angle_rad=math.pi/2)
    r=door_frame(d)
    def p(x,y,z):return [*(np.array(center)+r@np.array([x,y])),z]
    def size(v):return [*(np.abs(r)@np.array(v[:2])),v[2]]
    d['pivot']=p(.18,-.625,0);scene['doors'].append(d)
    node(did,'door',position=[*center,1.1],clear_width=1.25,height=2.2,state='closed',
        inward_yaw_rad=yaw,mujoco_joint=d['joint'],source_status='raster_location_assumed_hinge_and_automatic_device')
    edge(a,b,'connects',via=did);edge(a,did,'contains');edge(did,b,'opens_into')
    box('floor_threshold_'+did,p(0,0,-.07),size([.5,1.25,.14]),'corridor',sid=did)
    box(did+'_lintel',p(0,0,2.6),size([.3,1.25,.8]),sid=did)
    for s in [-1,1]:box(did+f'_jamb{s}',p(0,s*.635,1.12),size([.33,.02,2.24]),'steel304',False,sid=did)
    box(did+'_leaf',p(.18,-.025,1.1),size([.045,1.20,2.14]),'teal',sid=did,dynamic_door=did)
    box(did+'_window',p(.152,-.025,1.55),size([.018,.44,.35]),'glass',False,sid=did,dynamic_door=did)
    box(did+'_handle',p(.124,.405,1.02),size([.025,.12,.025]),'steel304',False,sid=did,dynamic_door=did)
    box(did+'_open_reservation',p(.78,-.625,1.1),size([1.2,.045,2.14]),'teal',sid=did,planning_only=True,hidden_visual=True)
    node('NAV-'+did,'navigation_anchor',position=[*center,0],yaw=yaw);edge('NAV-'+did,did,'traverses')

add_door('D-1306','1302','1306',[1.5,13.1],-math.pi/2)
for r in cfg['rooms']:
    rid=r['id'];west=r['bank']=='west';direction=-1 if west else 1
    y0=7.2 if r['row']=='north' else 1.25;y1=y0+cfg['room_width_m']
    x0,x1=(-7.65,-.15) if west else (3.15,10.65);entrance=x1 if west else x0
    dx=0. if west else 3.;dy=(y0+y1)/2+.4
    original=[x1-cfg['raster_room_length_estimate_m'],y0,x1,y1] if west else [x0,y0,x0+cfg['raster_room_length_estimate_m'],y1]
    room=dict(id=rid,bounds=[x0,y0,x1,y1],door=[dx,dy],height=3.,
        raster_estimated_bounds=original,length_extension_m=cfg['room_length_m']-cfg['raster_room_length_estimate_m'],extension_direction='west' if west else 'east')
    scene['rooms'].append(room);node(rid,'room',**{k:v for k,v in room.items() if k!='id'},function='beagle_room',source_status=cfg['source_status']);edge('floor1',rid,'contains')
    floor(rid,room['bounds']);label(rid,[(x0+x1)/2,(y0+y1)/2,.012])
    for side,y in [('south',y0-.1),('north',y1+.1)]:box(f'{rid}_{side}',[(x0+x1)/2,y,1.5],[x1-x0,.2,3],sid=rid)
    x=x0-.125 if west else x1+.125
    box(rid+'_outer',[x,(y0+y1)/2,1.5],[.25,y1-y0,3],sid=rid)
    for i,(lo,hi) in enumerate([(y0,dy-.625),(dy+.625,y1)]):box(f'{rid}_entry_{i}',[dx,(lo+hi)/2,1.5],[.3,hi-lo,3],sid=rid)
    add_door('D-'+rid,'1306',rid,[dx,dy],math.pi if west else 0.)
    for side,cy,front in [('L',y1-.15-cs['depth_m']/2,-1),('R',y0+.15+cs['depth_m']/2,1)]:
        for i in range(1,cs['per_side']+1):
            cx=entrance+direction*(1.9+(i-1)*(cs['width_m']+cs['row_gap_m']));cid=f'{rid}-{side}-{i}'
            if not x0+.14<=cx-cs['width_m']/2 or not cx+cs['width_m']/2<=x1-.14:raise ValueError('Cage outside room: '+cid)
            node(cid,'cage_unit',room_id=rid,position=[cx,cy,cs['height_m']/2],dimensions=[cs['width_m'],cs['depth_m'],cs['height_m']],
                material='matte 304 stainless steel',source=cfg['cage_source'],engineering_spec=cs)
            edge(rid,cid,'contains');scene['parts'].extend(dog_cage_parts(cid,[cx,cy],front,cs))
            box(cid+'_collision',[cx,cy,cs['height_m']/2],[cs['width_m'],cs['depth_m'],cs['height_m']],'steel304',sid=cid,hidden_visual=True)
            for tier,deck,z in zip(['D','U'],cs['deck_heights_m'],cfg['observation_heights_m']):
                comp=f'{rid}-{side}-{tier}-{i}';aid='SIM-'+comp;anchor='OBS-'+comp
                approach=[cx+direction*(.30 if i==1 else 0),cy+front*1.45,-front*math.pi/2]
                node(comp,'compartment',room_id=rid,cage_unit_id=cid,position=[cx,cy,deck+.435],dimensions=[1.02,.87,.87],occupancy='simulated',species='beagle')
                edge(cid,comp,'contains');node(anchor,'observation_anchor',position=approach[:2]+[z],yaw=approach[2]);edge(anchor,comp,'observes');edge(rid,anchor,'contains')
                scene['inspection_targets'].append(dict(id=anchor,room_id=rid,cage_id=cid,cage_unit_id=cid,compartment_id=comp,position=[cx,cy,z],approach=approach))
                parts,points,edges=beagle_geometry(aid,[cx,cy],deck,front);origin=np.array([cx,cy,deck+.25]);local=[]
                for part in parts:
                    if part['type']=='ellipsoid':low=np.array(part['center'])-part['radii'];high=np.array(part['center'])+part['radii']
                    else:low=np.minimum(part['a'],part['b'])-part['radius'];high=np.maximum(part['a'],part['b'])+part['radius']
                    local.extend([low-origin,high-origin])
                scene['parts'].extend(parts)
                scene['animal_instances'].append(dict(id=aid,compartment_id=comp,species='beagle',origin=origin.tolist(),
                    compartment_bounds=[[cx-.51,cy-.435,deck+.004],[cx+.51,cy+.435,deck+.87]],
                    local_bounds=[np.min(local,axis=0).tolist(),np.max(local,axis=0).tolist()],
                    skeleton_local={k:(np.array(v)-origin).tolist() for k,v in points.items()},skeleton_edges=edges,geometry_scale=1.))
                node(aid,'simulated_animal',room_id=rid,compartment_id=comp,species='beagle',position=origin.tolist(),
                    representation='original_procedural_tricolour_beagle_rigid_proxy',behavior_model='seeded_smooth_SE3_no_limb_joints',collision=False,real_subject_id=None)
                edge(aid,comp,'occupies',status='simulated')
                label(comp,[cx,cy+front*(cs['depth_m']/2-.008),deck+.76],front)
            label(cid,[cx,cy+front*(cs['depth_m']/2-.008),2.185],front)
    for side,y in [('south',y0+.04),('north',y1-.04)]:
        box(f'{rid}_{side}_cove',[(x0+x1)/2,y,.06],[x1-x0,.06,.12],'cove',False,sid=rid)
        box(f'{rid}_{side}_bumper',[(x0+x1)/2,y,.88],[x1-x0,.06,.09],'teal',False,sid=rid)
        box(f'{rid}_{side}_drain',[(x0+x1)/2,y,.008],[x1-x0,.10,.012],'tray',False,sid=rid)
    for i,x in enumerate([x0+2,x1-2]):box(f'{rid}_light_{i}',[x,(y0+y1)/2,2.96],[1.2,.25,.035],'light',False,sid=rid)

# Reuse robot semantic subtree, but copy its metadata and rewrite scenario-specific
# calibration references. Never modify the monkey graph or source assets.
monkey=json.loads((ROOT/'assets/scene_graph.json').read_text())
robot_ids={n['id'] for n in monkey['nodes'] if n['id']=='robot' or n['id'].startswith('robot-')}
for n in monkey['nodes']:
    if n['id'] not in robot_ids:continue
    n=json.loads(json.dumps(n))
    if n['id']=='robot':n.update(position=scene['robot_spawn'],model_spec='assets/dogroom/robot_spec.json')
    if 'calibration' in n:n['calibration']='assets/dogroom/robot_spec.json'
    graph['nodes'].append(n)
graph['edges'].extend(e for e in monkey['edges'] if e['source'] in robot_ids and e['target'] in robot_ids)
edge('floor1','robot','contains')
motion=AnimalMotion(None,scene)
for animal,p,q in zip(scene['animal_instances'],motion.positions,motion.quaternions):
    animal['initial_pose']=dict(position_m=p.tolist(),quaternion_wxyz=q.tolist())
    entity=next(n for n in graph['nodes'] if n['id']==animal['id'])
    entity.update(initial_pose=animal['initial_pose'],pose_source='runtime mocap SE3; nominal position is reference',geometry_selector={'mujoco_body':animal['id'],'blender_semantic_id':animal['id']})
known={n['id'] for n in graph['nodes']}
for b in scene['boxes']:
    if b['semantic_id'] not in known:
        node(b['semantic_id'],'structure',position=b['center'],dimensions=b['size']);edge('floor1',b['semantic_id'],'contains');known.add(b['semantic_id'])
for n in graph['nodes']:n.setdefault('geometry_selector',{'property':'semantic_id','value':n['id']})
provenance=json.loads((ROOT/'config/source_provenance.json').read_text())
digests={path:(hashlib.sha256((ROOT/path).read_bytes()).hexdigest() if (ROOT/path).exists() else provenance[path]['sha256'])
         for path in [cfg['source'],cfg['cage_source']]}
scene['source_digests']=digests;scene['source_digest']=digests[cfg['source']];graph['source_sha256']=scene['source_digest']
spec=json.loads((ROOT/'robot/robot_spec.json').read_text())
spec['observation_design']=dict(source='assets/dogroom/scene.json',observation_heights_m=cfg['observation_heights_m'],
    animal_deck_heights_m=cs['deck_heights_m'],aim_above_deck_m=.30,optical_range_zero_tilt_m=[.5,1.75],
    lift_range_m=[0,1.25],lift_targets_m=[.1,1.12],nominal_view_pitch_deg=0.,
    rationale='Aim at beagle body/head band, not empty cage centre; inherited lift range covers both with 130 mm upper reserve.',
    vertical_fov_deg=70,minimum_distance_for_0_49m_animal_height_m=round(.49/(2*math.tan(math.radians(35))),3))
for filename,data in [('scene.json',scene),('scene_graph.json',graph),('robot_spec.json',spec)]:
    (OUT/filename).write_text(json.dumps(data,ensure_ascii=False,indent=2))
export_mjcf(scene,ROOT,OUT/'dogroom.xml')
print(f'DogRoom: {len(scene["rooms"])} rooms, {len(scene["inspection_targets"])} compartments, {len(graph["nodes"])} graph nodes, {len(scene["parts"])} visual parts')
