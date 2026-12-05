#!/usr/bin/env python3
"""Build the original-CAD kinematic model. Run in the original workspace.

Deployed URDF/MJCF and mount editing do not require this CAD build script.
No robot communication, ROS publishers, CAN, or serial interfaces are used.
"""
from pathlib import Path
import collections
import copy
import hashlib
import json
import re
import shutil
import xml.etree.ElementTree as E
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT.parent
REF = WORK / 'robot_redesign_v3/reference'
VENDOR = WORK / 'robot_redesign_v3/vendor/linkerhand_urdf'
C = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])
params = json.loads((ROOT/'config/model_parameters.json').read_text())
inventory = json.loads((REF/'hardware_inventory.json').read_text())
axes = json.loads((REF/'kinematic_axes.json').read_text())
robot = E.Element('robot', name='mobile_robot_original_zed2i_o6')
extension = E.SubElement(robot, 'mujoco')
E.SubElement(extension, 'compiler', discardvisual='false', fusestatic='false', strippath='false')
materials = {
    'original_shell': [.80, .82, .83, 1], 'aluminium': [.50, .54, .58, 1],
    'motor': [.12, .135, .15, 1], 'rubber': [.035, .04, .045, 1],
    'camera_body': [.055, .06, .07, 1], 'camera_glass': [.09, .12, .16, .25],
    'camera_lens': [.18, .31, .44, 1], 'mount': [.24, .27, .31, 1],
}

def vec(v):
    return ' '.join(f'{float(x):.12g}' for x in v)

def write_xml(root, path):
    E.indent(root, space='  ')
    E.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)

def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n')

for name, color in materials.items():
    E.SubElement(E.SubElement(robot, 'material', name=name), 'color', rgba=vec(color))

links = {}
absolute = {}
joint_records = []

def add_link(name, pos=(0,0,0), rot=None):
    links[name] = E.SubElement(robot, 'link', name=name)
    t = np.eye(4)
    t[:3,3] = pos
    t[:3,:3] = np.eye(3) if rot is None else rot
    absolute[name] = t
    return links[name]

def add_joint(name, parent, child, kind='fixed', axis=None, limits=None,
              explicit_xyz=None, explicit_rpy=None, source=None):
    t = np.linalg.inv(absolute[parent]) @ absolute[child]
    xyz = t[:3,3] if explicit_xyz is None else explicit_xyz
    rpy = Rotation.from_matrix(t[:3,:3]).as_euler('xyz') if explicit_rpy is None else explicit_rpy
    j = E.SubElement(robot, 'joint', name=name, type=kind)
    E.SubElement(j, 'parent', link=parent)
    E.SubElement(j, 'child', link=child)
    E.SubElement(j, 'origin', xyz=vec(xyz), rpy=vec(rpy))
    if kind != 'fixed':
        E.SubElement(j, 'axis', xyz=vec(axis))
        kw = dict(effort='1', velocity='1')
        if limits is not None: kw.update(lower=str(limits[0]), upper=str(limits[1]))
        E.SubElement(j, 'limit', **kw)
        E.SubElement(j, 'dynamics', damping='0.05', friction='0')
    joint_records.append(dict(name=name, parent=parent, child=child, type=kind,
        origin_xyz=list(map(float,xyz)), origin_rpy=list(map(float,rpy)),
        axis=None if axis is None else list(map(float,axis)), limits=limits,
        source=source, calibration='unverified' if kind!='fixed' else 'fixed CAD/mount frame'))
    return j

def inertial(link, mass, center, size):
    # Stable positive envelope inertia. Not a measured dynamic model.
    size=np.maximum(size,.005)
    diag=mass/12*np.array([size[1]**2+size[2]**2, size[0]**2+size[2]**2, size[0]**2+size[1]**2])
    i=E.SubElement(link,'inertial')
    E.SubElement(i,'origin',xyz=vec(center),rpy='0 0 0')
    E.SubElement(i,'mass',value=str(mass))
    E.SubElement(i,'inertia',ixx=str(diag[0]),iyy=str(diag[1]),izz=str(diag[2]),ixy='0',ixz='0',iyz='0')

def mesh_visual(linkname, mesh, filename, material):
    if len(mesh.faces)>180000:
        for idx,start in enumerate(range(0,len(mesh.faces),180000)):
            chunk=trimesh.Trimesh(vertices=mesh.vertices.copy(),faces=mesh.faces[start:start+180000].copy(),process=False)
            chunk.remove_unreferenced_vertices()
            mesh_visual(linkname,chunk,Path(filename).stem+f'_{idx}.stl',material)
        return
    path=ROOT/'meshes/visual'/filename
    mesh.export(path)
    v=E.SubElement(links[linkname],'visual',name=path.stem)
    E.SubElement(v,'origin',xyz='0 0 0',rpy='0 0 0')
    E.SubElement(E.SubElement(v,'geometry'),'mesh',filename='../meshes/visual/'+filename)
    E.SubElement(v,'material',name=material)

add_link('base_link')
add_link('mast_link')
add_joint('mast_fixed','base_link','mast_link')
add_link('lift_carriage_link',C@np.array([0,0,1371.3605457])/1000)
lim=params['preview_limits']
add_joint('lift_joint','mast_link','lift_carriage_link','prismatic',[0,0,1],
          [lim['lift_lower'],lim['lift_upper']],source='Original slider and vertical column; travel limits unmeasured')
old_to_new={'carriage':'lift_carriage_link'}
for a in axes:
    side='right' if a['name'].startswith('R') else 'left'
    number=int(a['name'][-1]);name=f'openarm_{side}_link{number}'
    old_to_new[a['link']]=name
    add_link(name,C@np.array(a['point_mm'])/1000)
    axis=C@np.array(a['axis']);axis/=np.linalg.norm(axis)
    add_joint(f'openarm_{side}_joint{number}',old_to_new[a['parent']],name,
              'revolute',axis,[lim['arm_lower'],lim['arm_upper']],source=a['source'])

wheel_modules={
    'Vinci2轮组总装配_1': ('front_right',175,175,86),
    'Vinci2轮组总装配': ('front_left',-175,175,206),
    'Vinci2轮组总装配001': ('rear_right',175,-175,315),
    'Vinci2轮组总装配002': ('rear_left',-175,-175,421),
}
for _,(name,x,y,start) in wheel_modules.items():
    add_link(name+'_steer_link',C@np.array([x,y,264.5])/1000)
    add_joint(name+'_steer_joint','base_link',name+'_steer_link','continuous',[0,0,1],source='CAD steering pulley concentric axis')
    add_link(name+'_wheel_link',C@np.array([x,y,107])/1000)
    add_joint(name+'_wheel_joint',name+'_steer_link',name+'_wheel_link','continuous',[0,1,0],source='CAD hub spindle axis; +rotation rolls toward +x')

moving_slider={728,729,732,733,737,739,744,747,758,767,768,782,791}
def classify(p):
    n=int(p['id'].removeprefix('Part__Feature') or '0')
    g=p['group'];a=p['ancestors'];label=p['label'];lo,hi=np.array(p['bounds_mm'])
    if g=='fixed_D435': return None,'removed: original small head camera'
    if n==1245:return None,'removed in v2 per user: entire original face/head decorative casing'
    if g=='fixed_lidar':return None,'removed in v2: obsolete MID-360 and its mount; four top-deck range probes restored'
    if g.endswith('_gripper') and lo[2]<885:
        return None,'removed: original gripper, motor, wrist camera or obsolete mounting screw'
    if 987<=n<=1005:
        return None,'duplicate left elbow geometry: corresponding replacement assembly 1254..1284 retained'
    if n in moving_slider:return 'lift_carriage_link','moving slider or attached fastener'
    for module,(name,x,y,start) in wheel_modules.items():
        if module in a:
            if n-start in [0,3,4,5]:return name+'_wheel_link','rotating hub shell / tire'
            if 'deep groove ball' in label:return 'base_link','steering bearing envelope held at chassis'
            return name+'_steer_link','steering module; passive suspension frozen at CAD pose'
    if g=='base_hardware' or g=='fixed_lidar' or g=='other_hardware':return 'base_link','original fixed chassis hardware'
    if g=='mast_hardware':return 'mast_link','original fixed column hardware'
    if g=='archived_body_covers':
        if n in [727,1182,1183]:return 'base_link','original base shell restored'
        if n==1185:return 'mast_link','original rear column shell restored'
        return 'lift_carriage_link','original chest shell restored'
    if g=='archived_arm_covers':
        side='right' if (lo[0]+hi[0])>0 else 'left'
        if any('L2_right' in s for s in a):num=1
        elif any('L3_right' in s for s in a) or n in [1334,1335]:num=2
        elif any('L4_right' in s for s in a):num=3
        elif any('L5_right' in s for s in a):num=4
        elif any('L6_right' in s for s in a):num=5
        else:raise ValueError(('unassigned cover',p))
        return f'openarm_{side}_link{num}','original arm cover restored'
    if g in old_to_new:return old_to_new[g],'CAD arm assembly hierarchy'
    raise ValueError(('unassigned',p))

def material(p):
    if p['group'].startswith('archived'):return 'original_shell'
    n=int(p['id'].removeprefix('Part__Feature') or '0')
    if n in [91,211,320,426]:return 'rubber'
    if 'DM-J' in p['label'] or 'RS0' in p['label'] or '线' in p['label'] or p['group']=='fixed_lidar':return 'motor'
    return 'aluminium'

buckets=collections.defaultdict(list);part_manifest=[];reconstruction_error=0.
for p in inventory:
    dest,reason=classify(p)
    record=dict(p, link=dest, assignment_reason=reason, synthesized=False)
    part_manifest.append(record)
    if dest is None:continue
    revised=ROOT/'reference/sensor_revision'/f"{p['id']}.stl"
    mesh=trimesh.load_mesh(revised if revised.exists() else REF/'leaf_meshes'/f"{p['id']}.stl",process=False)
    if revised.exists():record['geometry_revision']='v2: sensor openings added; obsolete large lidar opening closed'
    world=np.asarray(mesh.vertices)@C.T/1000
    local=(world-absolute[dest][:3,3])@absolute[dest][:3,:3]
    mesh.vertices=local
    err=np.max(np.abs(local@absolute[dest][:3,:3].T+absolute[dest][:3,3]-world))
    reconstruction_error=max(reconstruction_error,float(err))
    role=material(p);record['material']=role
    buckets[dest,role].append(mesh)
    if params['restore_missing_right_link2_by_mirroring_left'] and 1307<=int(p['id'].removeprefix('Part__Feature') or 0)<=1333 and p['group']=='L_link2':
        synth=mesh.copy();mirrored_world=world.copy();mirrored_world[:,1]*=-1
        dst='openarm_right_link2';synth.vertices=mirrored_world-absolute[dst][:3,3]
        synth.faces=synth.faces[:,::-1]
        buckets[dst,role].append(synth)
        part_manifest.append(dict(id='Mirrored_'+p['id'],label='Symmetric reconstruction: '+p['label'],
            link=dst,source_id=p['id'],material=role,synthesized=True,
            assignment_reason='Right J2-J3 support absent from STEP; mirrored exact left counterpart'))

mass_guess={'base_link':28.,'mast_link':12.,'lift_carriage_link':4.}
link_bounds={}
for (name,role),meshes in buckets.items():
    combined=trimesh.util.concatenate(meshes)
    mesh_visual(name,combined,name+'_'+role+'.stl',role)
    link_bounds.setdefault(name,[]).append(combined.bounds)
for name,bb in link_bounds.items():
    bb=np.array(bb);bounds=np.array([bb[:,0].min(axis=0),bb[:,1].max(axis=0)])
    mass=mass_guess.get(name,1.5 if name.endswith('_wheel_link') else .8 if 'openarm_' in name else 1.0)
    inertial(links[name],mass,bounds.mean(axis=0),bounds[1]-bounds[0])

# Conservative collision proxies are for display/planning integration only.
# Exact visual mesh does not imply a validated collision or dynamic model.
for name in links:
    if name=='base_link':kind='box';size=[.45,.45,.18];xyz=[0,0,.20];rpy=[0,0,0]
    elif name=='mast_link':kind='box';size=[.065,.12,1.19];xyz=[-.045,0,.90];rpy=[0,0,0]
    elif name.endswith('_wheel_link'):kind='cylinder';size=[.103,.048];xyz=[0,0,0];rpy=[np.pi/2,0,0]
    else:continue
    col=E.SubElement(links[name],'collision',name=name+'_proxy')
    E.SubElement(col,'origin',xyz=vec(xyz),rpy=vec(rpy));geom=E.SubElement(col,'geometry')
    if kind=='box':E.SubElement(geom,'box',size=vec(size))
    else:E.SubElement(geom,'cylinder',radius=str(size[0]),length=str(size[1]))

# Four fixed top-deck probes. Local +X is the outward measurement direction.
sensor_config=json.loads((ROOT/'config/range_sensors.json').read_text())
sensor_source={s['side']:s for s in json.loads((ROOT/'reference/sensor_revision/source_layout.json').read_text())}
sensor_layout=[]
for spec in sensor_config['sensors']:
    name='range_'+spec['name']+'_link';rot=Rotation.from_euler('z',spec['yaw']).as_matrix()
    add_link(name,spec['link_xyz'],rot)
    add_joint('range_'+spec['name']+'_fixed','base_link',name,source='Confirmed top-deck four-probe arrangement; height awaiting measurement')
    for prefix,role in [('PROBE_','motor'),('PROBE_FACE_','camera_lens'),('PROBE_SADDLE_','mount')]:
        m=trimesh.load_mesh(ROOT/'reference/sensor_revision'/(prefix+spec['source_suffix']+'.stl'),process=False)
        source=sensor_source[spec['source_suffix']];source_axis=C@np.array(source['axis'])
        source_rot=Rotation.from_euler('z',np.arctan2(source_axis[1],source_axis[0])).as_matrix()
        m.vertices=(m.vertices@C.T/1000-C@np.array(source['center_mm'])/1000)@source_rot
        mesh_visual(name,m,'range_'+spec['name']+'_'+prefix.lower().rstrip('_')+'.stl',role)
    inertial(links[name],.035,[-.009,0,0],[.025,.042,.057])
    frame='range_'+spec['name']+'_sensor_frame'
    add_link(frame,np.array(spec['link_xyz'])+rot@np.array([sensor_config['sensing_face_offset_m'],0,0]),rot)
    add_joint(frame+'_fixed',name,frame)
    sensor_layout.append(dict(name=spec['name'],body_link=name,sensing_frame=frame,
        center_xyz_m=spec['link_xyz'],sensing_origin_xyz_m=absolute[frame][:3,3].tolist(),
        outward_axis=rot[:,0].tolist(),radius_m=sensor_config['radius_m'],
        deck_top_z_m=sensor_config['deck_top_z_m'],height_status=sensor_config['placement_status']))
write_json(ROOT/'reference/range_sensor_frames.json',sensor_layout)

# Hand flange is exactly 10 mm, with a neutral envelope rather than invented drill dimensions.
w=params['wrist'];mimics=[]
for side in ['right','left']:
    wrist=f'openarm_{side}_link7';flange=f'{side}_hand_flange_link'
    mount=np.array(w[f'{side}_mount_xyz']);mount[2]-=w['flange_thickness']/2
    add_link(flange,mount);add_joint(f'{side}_hand_flange_fixed',wrist,flange)
    shape=trimesh.creation.cylinder(radius=w['flange_diameter']/2,height=w['flange_thickness'],sections=64)
    mesh_visual(flange,shape,flange+'.stl','mount')
    inertial(links[flange],.08,[0,0,0],[w['flange_diameter']]*2+[w['flange_thickness']])
    src=VENDOR/'O6'/side;h=E.parse(src/f'linkerhand_o6_{side}.urdf').getroot()
    hp='rh' if side=='right' else 'lh'
    for mat in h.findall('material'):
        mat=copy.deepcopy(mat);mat.set('name',hp+'_'+mat.get('name'));robot.append(mat)
    for l in h.findall('link'):
        l=copy.deepcopy(l)
        for mesh in l.findall('.//mesh'):
            original=src/mesh.get('filename');new=f'{side}_{original.name}'
            shutil.copyfile(original,ROOT/'meshes/hands'/new)
            mesh.set('filename','../meshes/hands/'+new)
        for mat in l.findall('.//material'):mat.set('name',hp+'_'+mat.get('name'))
        robot.append(l);links[l.get('name')]=l
    for j in h.findall('joint'):
        j=copy.deepcopy(j);robot.append(j)
        mimic=j.find('mimic')
        if mimic is not None:mimics.append(dict(joint=j.get('name'),source=mimic.get('joint'),
            multiplier=float(mimic.get('multiplier','1')),offset=float(mimic.get('offset','0'))))
    handbase=hp+'_hand_base_link'
    t=np.eye(4);t[:3,3]=np.array(w[f'{side}_mount_xyz'])-[0,0,w['flange_thickness']]
    t[:3,:3]=C@Rotation.from_euler('xyz',w[f'{side}_hand_design_rpy_deg'],degrees=True).as_matrix()
    absolute[handbase]=t
    add_joint(f'{side}_o6_mount_fixed',flange,handbase)
    add_link(f'{side}_tool0',t[:3,3],t[:3,:3]);add_joint(f'{side}_tool0_fixed',handbase,f'{side}_tool0')

# Camera mounting chain with individually editable fixed joints.
c=params['camera'];anchor=np.array(c['mount_anchor_xyz']);plate=anchor+np.array(c['plate_offset_xyz'])
prot=Rotation.from_euler('xyz',c['plate_rpy']).as_matrix()
add_link('camera_mount_anchor',anchor);add_joint('camera_anchor_fixed',c['parent'],'camera_mount_anchor')
height=float(c['plate_offset_xyz'][2])
if height>0:
    riser=trimesh.creation.cylinder(radius=.018,height=height,sections=48)
    riser.apply_translation([0,0,height/2])
    mesh_visual('camera_mount_anchor',riser,'camera_riser_envelope.stl','mount')
    inertial(links['camera_mount_anchor'],.05,[0,0,height/2],[.036,.036,height])
add_link('camera_plate_link',plate,prot);add_joint('camera_plate_fixed','camera_mount_anchor','camera_plate_link')
size=c['plate_size_xyz'];m=trimesh.creation.box(extents=size);m.apply_translation([0,0,size[2]/2])
mesh_visual('camera_plate_link',m,'camera_plate.stl','mount')
inertial(links['camera_plate_link'],.13,[0,0,size[2]/2],size)
base=plate+prot@np.array([*c['ball_base_xy'],size[2]])
add_link('ball_base_link',base,prot);add_joint('ball_base_fixed','camera_plate_link','ball_base_link')
m=trimesh.load_mesh(WORK/'zed_mount_design/simulation/meshes/ball_housing.stl',process=False)
m.vertices=(m.vertices-[0,0,10])@C.T/1000
mesh_visual('ball_base_link',m,'ball_housing.stl','camera_body')
inertial(links['ball_base_link'],.08,[0,0,.012],[.035,.035,.026])
pivot=base+prot@np.array([0,0,c['ball_pivot_height']]);brot=prot@Rotation.from_euler('xyz',c['ball_rpy']).as_matrix()
add_link('ball_swivel_link',pivot,brot);add_joint('ball_angle_fixed','ball_base_link','ball_swivel_link')
m=trimesh.load_mesh(WORK/'zed_mount_design/simulation/meshes/ball_moving.stl',process=False);m.vertices=m.vertices@C.T/1000
mesh_visual('ball_swivel_link',m,'ball_moving.stl','camera_body')
inertial(links['ball_swivel_link'],.05,[0,0,.008],[.028,.028,.03])
cp=pivot+brot@np.array([0,0,c['ball_pivot_to_camera_mount']])
add_link('zed2i_mount_link',cp,brot);add_joint('zed2i_mount_fixed','ball_swivel_link','zed2i_mount_link')
for name,role in [('camera','camera_body'),('camera_glass','camera_glass'),('camera_lenses','camera_lens')]:
    m=trimesh.load_mesh(WORK/f'zed_mount_design/simulation/meshes/{name}.stl',process=False)
    m.vertices=m.vertices@C.T/1000;mesh_visual('zed2i_mount_link',m,'zed2i_'+name+'.stl',role)
inertial(links['zed2i_mount_link'],.232,[0,0,.015],[.035,.175,.030])
# Optical-frame poses are nominal CAD lens centres, not a camera extrinsic calibration.
# Optical x right, y down, z forward; camera body x forward, y left, z up.
optical=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
for side,yy in [('left',.06),('right',-.06)]:
    p=cp+brot@np.array([.011003597,yy,.015125240])
    name=f'zed2i_{side}_optical_frame';add_link(name,p,brot@optical)
    add_joint(name+'_fixed','zed2i_mount_link',name)

write_xml(robot,ROOT/'urdf/mobile_robot_original.urdf')
write_json(ROOT/'reference/part_manifest.json',part_manifest)
write_json(ROOT/'reference/joint_frames.json',joint_records)
write_json(ROOT/'config/hand_mimic.json',mimics)
write_json(ROOT/'reference/build_report.json',dict(
    source='mobilerobot.stp via unchanged MobileRobot_view.FCStd tessellation',
    source_leaf_count=len(inventory),included_source_leaves=sum(p.get('link') is not None and not p['synthesized'] for p in part_manifest),
    excluded_source_leaves=sum(p.get('link') is None for p in part_manifest),
    synthesized_symmetric_parts=sum(p['synthesized'] for p in part_manifest),
    restored_original_shells=sum(p.get('group','').startswith('archived') and p.get('link') is not None for p in part_manifest),
    revision='v2: face removed; four top-deck probes restored; large original lidar replaced',
    fixed_range_sensors=sensor_layout,
    neutral_geometry_transform_max_error_m=reconstruction_error,
    meshes='Original tessellation grouped by rigid link/material; two original base covers locally revised for sensor apertures; units metres',
    mass_properties='Robot envelope estimates; official O6 inertias preserved; NOT dynamically identified',
    kinematics='CAD joint axes; right/left J5 CAD tilt retained; encoder zero/sign uncalibrated',
    frozen_mechanisms=['passive four-bar wheel suspension','lead screw rotation','flexible cables'],
    camera_mount='Photo-informed adjustable envelope; attachment drilling and exact extrinsics unmeasured'))
shutil.copyfile(VENDOR/'LICENSE',ROOT/'reference/LinkerHand_LICENSE')
write_json(ROOT/'reference/provenance.json',dict(
    robot_source='mobilerobot.stp', robot_sha256=hashlib.sha256((WORK/'mobilerobot.stp').read_bytes()).hexdigest(),
    hand_source='https://github.com/linker-bot/linkerhand-urdf',hand_commit='075cc7d42cc1e756bdcbece0fc069a0779fc5237',
    mujoco_docs='https://mujoco.readthedocs.io/en/stable/modeling.html#urdf-extensions',
    runtime_naming_evidence='Local Openarm/vla_data_collector config: openarm_left_joint1..7 and openarm_right_joint1..7; no hardware communication performed'))
print(json.dumps(json.loads((ROOT/'reference/build_report.json').read_text()),ensure_ascii=False,indent=2),flush=True)
