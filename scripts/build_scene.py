"""One metric source generates MuJoCo, Blender geometry, and the semantic graph."""
import json, math, hashlib, sys, xml.etree.ElementTree as ET
from pathlib import Path
from cage_geometry import cage_parts
from animal_geometry import monkey_parts, skeleton_points, SKELETON_EDGES
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'assets'; OUT.mkdir(exist_ok=True)
cfg=json.loads((ROOT/'config/core_layout.json').read_text())
scale=cfg['cad_to_world']['metres_per_raw_unit']; origin=cfg['cad_to_world']['origin_raw']
def xy(x,y):return [(x-origin[0])*scale,(y-origin[1])*scale]
def bounds(raw):return xy(*raw[:2])+xy(*raw[2:])
scene=dict(schema='innostar-scene-v4', units='metres',frame='facility_world',config=cfg, boxes=[],parts=[],labels=[],rooms=[],doors=[],inspection_targets=[],animal_instances=[],robot_spawn=[1.0,2.0,math.pi/2],bounds=[-.2,-.15,21.30,14.8],robot_navigation_height=1.9)
graph=dict(schema='innostar-scene-graph-v1',units='metres',frame='facility_world',cad_to_world=cfg['cad_to_world'],nodes=[],edges=[])
def node(id,kind,**kw):graph['nodes'].append(dict(id=id,type=kind,**kw))
def edge(a,b,relation,**kw):graph['edges'].append(dict(source=a,target=b,relation=relation,**kw))
def box(id,c,s,mat='wall',collision=True,semantic_id=None,**kw):
    b=dict(id=id,type='box',center=c,size=s,material=mat,collision=collision,semantic_id=semantic_id or id,**kw);scene['boxes'].append(b);return b
def rawbox(id,r,z,h,mat='wall',**kw):
    a,b,c,d=bounds(r);return box(id,[(a+c)/2,(b+d)/2,z],[c-a,d-b,h],mat,**kw)
def wall(id,r,**kw):return rawbox(id,r,1.5,3,**kw)
def label(text,p,size=.16,rotation=[0,0,0],sid=None,**kw):
    scene['labels'].append(dict(id='LABEL-'+(sid or text)+'-'+text,text=text,position=p,size=size,rotation=rotation,semantic_id=sid or text,**kw))
def cage_label(text,cx,cy,z,front,sid):
    # Local XY plaque plane; local +Z faces the aisle. Keep within 900mm envelope.
    label(text,[cx,cy+front*.448,z],.036,
          rotation=[math.pi/2,0,0 if front<0 else math.pi],sid=sid,
          physical_plate=True,dimensions=[.30,.074,.0006],
          xyaxes=[1,0,0,0,0,1] if front<0 else [-1,0,0,0,0,1])
node('facility','facility',source=cfg['source'],source_status='cad_derived_with_explicit_assumptions')
node('floor3','floor');edge('facility','floor3','contains')
spaces=[('W301',[226.26477299,-480,246.267439727,-335.18077234],'corridor'),('W307',[282.272240989,-377.436407155,311.774189470,-335.18077234],'anteroom'),('W309',[248.267706464,-480,279.271840884,-379.436673892],'anteroom')]
for sid,r,kind in spaces:
    node(sid,kind,bounds=bounds(r));edge('floor3',sid,'contains')
    rawbox('floor_'+sid,r,-.07,.14,'corridor',semantic_id=sid)
# Main hallway widens beside the upper anteroom; actual CAD top is cropped.
rawbox('floor_W301_widen',[246.267439727,-377.436407155,280.271974252,-335.18077234],-.07,.14,'corridor',semantic_id='W301')
wall('outer_west',[223.76443957,-481,226.26477299,-335.18077234],semantic_id='W301')
wall('crop_north',[223.76443957,-335.18077234,419.290512456,-333.1805056],source_status='simulation_crop_closure')
wall('crop_south',[223.76443957,-482,282.272240989,-480],source_status='simulation_crop_closure')
wall('lobby_south',[279.271840884,-480,282.272240989,-466.44827694],semantic_id='W309')
wall('lobby_west_lower',[246.267439727,-480,248.267706464,-476.953787892],semantic_id='W309')
wall('lobby_west_upper',[246.267439727,-464.452120787,248.267706464,-377.436407155],semantic_id='W309')
wall('lobby_north',[248.267706464,-379.436673892,313.274389522,-377.436407155],semantic_id='W309')
wall('anteroom_west_low',[280.271974252,-377.436407155,282.272240989,-352.429040326],semantic_id='W307')
wall('anteroom_west_high',[280.271974252,-339.927373221,282.272240989,-335.18077234],semantic_id='W307')
# Solid service plenum between rooms; CAD contains double wall plus riser detail.
wall('service_plenum',[282.272240989,-425.942875521,416.790179035,-418.941941943],source_status='cad_envelope_simplification')
doors=[('D-W307','W301','W307',xy(281.27210762,-346.178206774)),('D-W309','W301','W309',xy(247.26757310,-470.70295434))]
for r in cfg['rooms']:
    rid=r['id'];x0,y0,x1,y1=bounds(r['bounds_raw']);dx,dy=xy(*r['door_raw'])
    original_bounds=[x0,y0,x1,y1];extension=cfg['room_extension_m'][rid];x1+=extension
    room=dict(id=rid,bounds=[x0,y0,x1,y1],original_cad_bounds=original_bounds,length_extension_m=extension,door=[dx,dy],height=3.0,cad_handle=r['cad_handle']);scene['rooms'].append(room)
    node(rid,'room',**{k:v for k,v in room.items() if k!='id'},source_status='user_authorized_extended_design_NOT_original_CAD',function='dog_or_monkey_room_in_cad; monkey_cage_fitout_per_user',local_to_world=[[0,1,0,x0],[-1,0,0,y1],[0,0,1,0],[0,0,0,1]])
    edge('floor3',rid,'contains')
    box('floor_'+rid,[(x0+x1)/2,(y0+y1)/2,-.07],[x1-x0,y1-y0,.14],'floor',semantic_id=rid)
    # North/south surfaces become solid envelopes (plenum already present for W322/323).
    for side,y in [('south',y0-.1),('north',y1+.1)]:box(f'{rid}_{side}',[(x0+x1)/2,y,1.5],[x1-x0,.2,3],'wall',semantic_id=rid)
    box(rid+'_east',[x1+.125,(y0+y1)/2,1.5],[.25,y1-y0,3],'wall',semantic_id=rid)
    for j,(lo,hi) in enumerate([(y0,dy-.625),(dy+.625,y1)]):box(f'{rid}_entry_{j}',[dx,(lo+hi)/2,1.5],[.3,hi-lo,3],'wall',semantic_id=rid)
    doors.append(('D-'+rid,r['entrance_space'],rid,[dx,dy]))
    label(rid,[x0+.7,(y0+y1)/2,0.012],.30,rotation=[0,0,math.pi/2],sid=rid)
    # Each row contains the configured physical units, within the CAD shell.
    for side,cy,front in [('L',y1-.6,-1),('R',y0+.6,1)]:
        for i in range(1,cfg['cages']['per_side_by_room'][rid]+1):
            cx=x0+1.65+(i-1)*(cfg['cages']['width_m']+cfg['cages']['row_gap_m']);cid=f'{rid}-{side}-{i}'
            if cx+.4>x1-.15+1e-5:raise ValueError(f'{cid}: configured row exceeds room shell')
            node(cid,'cage_unit',room_id=rid,position=[cx,cy,1.08],dimensions=[.8,.9,2.16],material='304 stainless steel',source_status='user_dimensions_assumed_placement',casters_m=.13,tray_clearance_m=.12,side_door_m=[.42,.85],frame_rod_diameter_m=.0095,mesh_diameter_m=.004,square_tube_m=.03)
            edge(rid,cid,'contains');scene['parts'].extend(cage_parts(cid,[cx,cy],front))
            box(cid+'_collision',[cx,cy,1.08],[.8,.9,2.16],'steel304',semantic_id=cid,hidden_visual=True)
            for tier,z in [('D',.70),('U',1.70)]:
                # First-bay anchor shifted 20 cm along the aisle to leave the
                # expanded hinge/open-leaf collision envelope unobstructed.
                comp=f'{rid}-{side}-{tier}-{i}'; aid='OBS-'+comp; approach=[cx+(.20 if i==1 else 0),cy+front*1.10,-front*math.pi/2]
                node(comp,'compartment',cage_unit_id=cid,room_id=rid,position=[cx,cy,z],dimensions=[.74,.84,.85],occupancy='simulated',online_mapping_status='not_linked_to_illustrative_W2xx')
                edge(cid,comp,'contains');node(aid,'observation_anchor',position=approach[:2]+[z],yaw=approach[2]);edge(aid,comp,'observes');edge(rid,aid,'contains')
                scene['inspection_targets'].append(dict(id=aid,room_id=rid,cage_id=cid,cage_unit_id=cid,compartment_id=comp,position=[cx,cy,z],approach=approach))
                deck_z=.27 if tier=='D' else 1.27
                animal='SIM-'+comp
                node(animal,'simulated_animal',compartment_id=comp,room_id=rid,
                     position=[cx,cy,deck_z+.24],occupancy='simulated',
                     representation='original_procedural_rigid_monkey_proxy',
                     behavior_model='seeded_smooth_SE3_no_limb_joints',collision=False,real_subject_id=None,
                     source_status='original_procedural_geometry_not_real_animal')
                edge(animal,comp,'occupies',status='simulated')
                animal_parts=monkey_parts(animal,[cx,cy],deck_z,front)
                animal_origin=np.array([cx,cy,deck_z+.24]);animal_scale=.86;bounds_local=[]
                for part in animal_parts:
                    for field in ['center','a','b']:
                        if field in part:part[field]=(animal_origin+(np.array(part[field])-animal_origin)*animal_scale).tolist()
                    if 'radii' in part:part['radii']=(np.array(part['radii'])*animal_scale).tolist()
                    if 'radius' in part:part['radius']*=animal_scale
                    if part['type']=='ellipsoid':
                        low=np.array(part['center'])-part['radii'];high=np.array(part['center'])+part['radii']
                    else:
                        low=np.minimum(part['a'],part['b'])-part['radius'];high=np.maximum(part['a'],part['b'])+part['radius']
                    bounds_local.extend([low-animal_origin,high-animal_origin])
                scene['parts'].extend(animal_parts)
                scene['animal_instances'].append(dict(id=animal,compartment_id=comp,origin=animal_origin.tolist(),
                    compartment_bounds=[[cx-.37,cy-.42,z-.425],[cx+.37,cy+.42,z+.425]],
                    local_bounds=[np.min(bounds_local,axis=0).tolist(),np.max(bounds_local,axis=0).tolist()],
                    skeleton_local={k:((np.array(v)-animal_origin)*animal_scale).tolist() for k,v in skeleton_points([cx,cy],deck_z,front).items()},
                    skeleton_edges=SKELETON_EDGES,geometry_scale=animal_scale))
                cage_label(comp,cx,cy,deck_z+.73,front,comp)
            cage_label(cid,cx,cy,2.075,front,cid)
            # floor bay number along each row
            label(f'{side}{i:02}',[cx,cy+front*.66,.012],.12,rotation=[0,0,0],sid=cid)
    # Wall bumper and sanitary floor cove, plus grates. Drainage is visual, no fluid model.
    for side,y in [('south',y0+.04),('north',y1-.04)]:
        box(f'{rid}_{side}_cove',[(x0+x1)/2,y,.06],[x1-x0,.06,.12],'cove',False,semantic_id=rid)
        box(f'{rid}_{side}_bumper',[(x0+x1)/2,y,.88],[x1-x0,.06,.09],'teal',False,semantic_id=rid)
        box(f'{rid}_{side}_drain',[(x0+x1)/2,y+(.06 if side=='south' else -.06),.008],[x1-x0,.11,.012],'tray',False,semantic_id=rid)
    for i,cx in enumerate([x0+2.5,x1-2.5]):
        box(f'{rid}_led_{i}',[cx,(y0+y1)/2,2.96],[1.2,.25,.035],'light',False,semantic_id=rid)
        box(f'{rid}_vent_{i}',[cx,y1-.15,2.7],[.65,.06,.28],'vent',False,semantic_id=rid)
        for k in range(6):box(f'{rid}_vent_slit_{i}_{k}',[cx,y1-.185,2.60+k*.037],[.59,.015,.009],'latch',False,semantic_id=rid)
for did,a,b,p in doors:
    x,y=p;node(did,'door',position=[x,y,1.1],clear_width=1.25,height=2.2,state='closed',mujoco_joint=did+'_hinge',protocol='innostar-door-v1 / local JSON simulation',source_status='CAD_GM6_opening_height_and_hinge_assumed');edge(a,b,'connects',via=did);edge(a,did,'contains');edge(did,b,'opens_into')
    scene['doors'].append(dict(id=did,spaces=[a,b],center=[x,y],pivot=[x+.18,y-.625,0],joint=did+'_hinge',actuator=did+'_motor',initial_state='closed',open_angle_rad=math.pi/2))
    box('floor_threshold_'+did,[x,y,-.07],[.5,1.25,.14],'corridor',semantic_id=did)
    box(did+'_lintel',[x,y,2.6],[.30,1.25,.8],'wall',semantic_id=did)
    for s in [-1,1]:box(did+f'_jamb{s}',[x,y+s*.635,1.12],[.33,.02,2.24],'steel304',False,semantic_id=did)
    # Default closed. Static path map reserves the open leaf envelope; the
    # portal state machine explicitly waits for actual opening before passage.
    box(did+'_leaf',[x+.18,y-.025,1.10],[.045,1.20,2.14],'teal',True,semantic_id=did,dynamic_door=did)
    box(did+'_window',[x+.152,y-.025,1.55],[.018,.44,.35],'glass',False,semantic_id=did,dynamic_door=did)
    box(did+'_handle',[x+.124,y+.405,1.02],[.025,.12,.025],'steel304',False,semantic_id=did,dynamic_door=did)
    box(did+'_open_reservation',[x+.78,y-.625,1.10],[1.20,.045,2.14],'teal',True,semantic_id=did,planning_only=True,hidden_visual=True)
    label(b,[x-.177,y+.1,2.32],.14,rotation=[math.pi/2,0,-math.pi/2],sid=did)
    node('NAV-'+did,'navigation_anchor',position=[x,y,0],yaw=0);edge('NAV-'+did,did,'traverses')
node('robot','robot',model='project_wheeled_dual_arm_humanoid_proxy',position=scene['robot_spawn'],navigation='differential_drive',model_spec='robot/robot_spec.json');edge('floor3','robot','contains')
node('robot-lidar','sensor',sensor_kind='simulated_2d_lidar');edge('robot','robot-lidar','mounted_on')
robot_spec=json.loads((ROOT/'robot/robot_spec.json').read_text())
for joint,kind,limits,parent in [
    ('torso_lift','slide',robot_spec['torso']['range_m'],'robot'),
    ('head_pan','hinge',[-math.radians(170),math.radians(170)],'robot-joint-torso_lift'),
    ('head_tilt','hinge',[-math.radians(60),math.radians(70)],'robot-joint-head_pan')]:
    jid='robot-joint-'+joint
    node(jid,'robot_joint',joint_type=kind,limits=limits,units='m' if kind=='slide' else 'rad',
         mujoco_joint=joint,geometry_selector={'mujoco_joint':joint},
         transform_source='runtime joint measurements; extrinsics in robot/robot_spec.json')
    edge(parent,jid,'contains')
node('robot-zed2i','sensor',sensor_kind='simulated_stereo_camera',model='ZED 2i appearance / ideal pinhole',
     nominal_zero_pitch_optical_height_m=robot_spec['camera']['optical_height_range_zero_tilt_m'],calibration='robot/robot_spec.json',
     geometry_selector={'mujoco_body':'head_tilt_link'},depth_backend='MuJoCo ideal optical-axis depth, not ZED SDK')
edge('robot-zed2i','robot-joint-head_tilt','mounted_on')
for eye in ['zed_left','zed_right']:
    node('robot-'+eye,'optical_frame',mujoco_camera=eye,geometry_selector={'mujoco_camera':eye})
    edge('robot-zed2i','robot-'+eye,'contains')
node('robot-thermal','sensor',sensor_kind='synthetic_LWIR',mujoco_camera='thermal_proxy',
     geometry_selector={'mujoco_camera':'thermal_proxy'},temperature_source='configured synthetic surface values; NOT physiological measurement')
edge('robot-thermal','robot-joint-head_tilt','mounted_on')
sys.path.insert(0,str(ROOT))
from sim.animal_motion import AnimalMotion
motion=AnimalMotion(None,scene)
for animal,p,q in zip(scene['animal_instances'],motion.positions,motion.quaternions):
    animal['initial_pose']=dict(position_m=p.tolist(),quaternion_wxyz=q.tolist())
    entity=next(n for n in graph['nodes'] if n['id']==animal['id'])
    entity.update(initial_pose=animal['initial_pose'],pose_source='runtime mocap_pos/mocap_quat; nominal position is reference only',
                  geometry_selector={'mujoco_body':animal['id'],'blender_semantic_id':animal['id']})
known={n['id'] for n in graph['nodes']}
for b in scene['boxes']:
    if b['semantic_id'] not in known:
        node(b['semantic_id'],'structure',position=b['center'],dimensions=b['size'],source_status=b.get('source_status','cad_envelope'))
        edge('floor3',b['semantic_id'],'contains');known.add(b['semantic_id'])
for n in graph['nodes']:n.setdefault('geometry_selector',{'property':'semantic_id','value':n['id']})
source=ROOT/cfg['source']
scene['source_digest']=(hashlib.sha256(source.read_bytes()).hexdigest() if source.exists() else
    json.loads((ROOT/'config/source_provenance.json').read_text())[cfg['source']]['sha256'])
graph['source_sha256']=scene['source_digest']
(OUT/'scene.json').write_text(json.dumps(scene,ensure_ascii=False,indent=2))
(OUT/'scene_graph.json').write_text(json.dumps(graph,ensure_ascii=False,indent=2))
print('Scene:',len(scene['boxes']),'boxes,',len(scene['parts']),'visual parts;',len(graph['nodes']),'semantic nodes;',len(scene['inspection_targets']),'inspection targets')

def generate_label_textures():
    """Full IDs are physical RGB texture content, visible in rendered camera frames."""
    from PIL import Image, ImageDraw, ImageFont
    target=OUT/'labels';target.mkdir(exist_ok=True)
    try:font=ImageFont.truetype('DejaVuSans-Bold.ttf',58)
    except OSError:font=ImageFont.load_default(size=58)
    for d in scene['labels']:
        if not d.get('physical_plate'):continue
        im=Image.new('RGB',(512,128),(15,58,64));draw=ImageDraw.Draw(im)
        draw.rounded_rectangle((3,3,508,124),radius=12,outline=(166,202,195),width=3)
        draw.text((256,64),d['text'],font=font,anchor='mm',fill=(248,252,240))
        im.save(target/(d['semantic_id']+'.png'))
generate_label_textures()

def generate_mjcf():
    # Reuse robot compiler/default/assets/actuators exactly; only environment is added.
    robot=ROOT/'robot/mobile_aloha.xml'
    if not robot.exists():print('Robot pending: scene JSON ready, run again for MJCF');return
    tree=ET.parse(robot);root=tree.getroot();root.set('model','InnoStar_CAD_core')
    compiler=root.find('compiler')
    if compiler is not None:
        for key in ('meshdir','texturedir'):
            if compiler.get(key):compiler.set(key,str(Path('../robot')/compiler.get(key)))
    compiler.set('texturedir','.')
    wb=root.find('worldbody')
    for elem in list(wb):
        if elem.tag in ('geom','light','camera'):wb.remove(elem)
    ET.SubElement(wb,'light',pos='8 6 9',dir='0 0 -1',diffuse='.8 .8 .8',directional='true')
    ET.SubElement(wb,'camera',name='overview',pos='27 -12 24',xyaxes='.65 .76 0 -.46 .39 .8')
    palette={'wall':'.84 .86 .83 1','floor':'.47 .60 .55 1','corridor':'.35 .48 .47 1','teal':'.04 .31 .33 1','steel304':'.64 .69 .72 1','tray':'.36 .43 .47 1','rubber':'.04 .05 .05 1','latch':'.14 .17 .18 1','label':'.08 .27 .32 1','cove':'.56 .65 .62 1','light':'.96 .96 .85 1','vent':'.62 .69 .67 1','glass':'.23 .46 .54 .65'}
    door_bodies={}
    for d in scene['doors']:
        parent=ET.SubElement(wb,'body',name=d['id']+'_body',pos=' '.join(map(str,d['pivot'])))
        ET.SubElement(parent,'joint',name=d['joint'],type='hinge',axis='0 0 -1',range=f'0 {math.pi/2}',damping='18',armature='1')
        ET.SubElement(root.find('actuator'),'position',name=d['actuator'],joint=d['joint'],kp='450',kv='70',ctrlrange=f'0 {math.pi/2}',forcerange='-90 90')
        door_bodies[d['id']]=parent
    for key in root.findall('keyframe/key'):
        for field in ['qpos','qvel','ctrl']:
            if key.get(field):key.set(field,key.get(field)+' 0'*len(scene['doors']))
    for b in scene['boxes']:
        if b.get('planning_only'):continue
        if b.get('hidden_visual'):
            rgba='0 0 0 0';group='3'
        else:rgba=palette[b['material']];group='0'
        parent=door_bodies.get(b.get('dynamic_door'),wb)
        center=np.array(b['center'])
        if b.get('dynamic_door'):center-=next(d['pivot'] for d in scene['doors'] if d['id']==b['dynamic_door'])
        ET.SubElement(parent,'geom',name=b['id'],type='box',pos=' '.join(map(str,center)),size=' '.join(str(v/2) for v in b['size']),rgba=rgba,group=group,contype='1' if b['collision'] else '0',conaffinity='1' if b['collision'] else '0',friction='.8 .02 .002',density='250' if b.get('dynamic_door') else '1000')
    animal_bodies={}
    for animal in scene['animal_instances']:
        pose=animal['initial_pose']
        animal_bodies[animal['id']]=ET.SubElement(wb,'body',name=animal['id'],mocap='true',
            pos=' '.join(map(str,pose['position_m'])),quat=' '.join(map(str,pose['quaternion_wxyz'])))
    origins={a['id']:np.array(a['origin']) for a in scene['animal_instances']}
    for p in scene['parts']:
        color=' '.join(map(str,p['rgba'])) if 'rgba' in p else palette[p['material']]
        at=dict(name=p['id'],type=p['type'],rgba=color,contype='0',conaffinity='0',group='1')
        if p['type']=='box':at.update(pos=' '.join(map(str,p['center'])),size=' '.join(str(v/2) for v in p['size']))
        elif p['type']=='ellipsoid':at.update(pos=' '.join(map(str,p['center'])),size=' '.join(map(str,p['radii'])))
        else:at.update(fromto=' '.join(map(str,p['a']+p['b'])),size=str(p['radius']))
        parent=animal_bodies.get(p['semantic_id'])
        if parent is not None:
            origin=origins[p['semantic_id']]
            for field in ['pos','fromto']:
                if field in at:
                    values=np.array(list(map(float,at[field].split()))).reshape(-1,3)-origin
                    at[field]=' '.join(map(str,values.ravel()))
        ET.SubElement(parent if parent is not None else wb,'geom',**at)
    asset=root.find('asset')
    if asset is None:asset=ET.SubElement(root,'asset')
    for d in scene['labels']:
        if not d.get('physical_plate'):continue
        name=d['id'];texture='tex_'+name;material='mat_'+name
        # Absolute texture files avoid inheriting the robot's optional texturedir.
        ET.SubElement(asset,'texture',name=texture,type='2d',file=str(Path('labels')/(d['semantic_id']+'.png')))
        ET.SubElement(asset,'material',name=material,texture=texture,texrepeat='1 1',texuniform='false',rgba='1 1 1 1',specular='0',emission='.15')
        ET.SubElement(wb,'geom',name=name,type='box',pos=' '.join(map(str,d['position'])),
                      xyaxes=' '.join(map(str,d['xyaxes'])),size=' '.join(str(v/2) for v in d['dimensions']),
                      material=material,contype='0',conaffinity='0',group='1')
    vis=root.find('visual')
    if vis is None:vis=ET.SubElement(root,'visual')
    glob=vis.find('global')
    if glob is None:glob=ET.SubElement(vis,'global')
    glob.set('offwidth','1600');glob.set('offheight','1000')
    ET.indent(root);tree.write(OUT/'animalroom.xml',encoding='unicode')
    print('Wrote',OUT/'animalroom.xml')
if '--scene-only' not in sys.argv:generate_mjcf()
