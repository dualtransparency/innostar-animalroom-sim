"""Run: blender -b --python scripts/build_blender.py. Blender 4.2+; no addons."""
import bpy, json, math, sys, argparse
from pathlib import Path
from mathutils import Vector, Quaternion
from collections import defaultdict
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser()
p.add_argument('--scene',type=Path,default=ROOT/'assets/scene.json')
p.add_argument('--blend',type=Path,default=ROOT/'artifacts/monkey.blend')
p.add_argument('--glb',type=Path,default=ROOT/'artifacts/monkey.glb')
p.add_argument('--artifacts',type=Path,default=ROOT/'artifacts')
p.add_argument('--no-render',action='store_true')
args=p.parse_args(sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else [])
scene_data=json.loads(args.scene.read_text())
out=args.artifacts;out.mkdir(parents=True,exist_ok=True)
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
sc=bpy.context.scene;sc.unit_settings.system='METRIC';sc.unit_settings.scale_length=1
palette={
 'wall':((.84,.865,.84,1),0,.75),'floor':((.40,.55,.48,1),.05,.32),'corridor':((.27,.41,.39,1),.05,.37),
 'teal':((.035,.27,.29,1),.15,.3),'steel304':((.61,.66,.69,1),.92,.29),'tray':((.35,.42,.47,1),.85,.34),
 'rubber':((.025,.03,.034,1),.02,.78),'latch':((.085,.12,.14,1),.7,.3),'label':((.02,.19,.23,1),.25,.35),
 'cove':((.48,.59,.53,1),.15,.4),'light':((.95,.96,.89,1),0,.22),'vent':((.63,.71,.68,1),.4,.38),'glass':((.19,.38,.43,1),.25,.12)}
mats={}
for name,(color,metal,rough) in palette.items():
    m=bpy.data.materials.new(name);m.use_nodes=True;bs=next(n for n in m.node_tree.nodes if n.type=='BSDF_PRINCIPLED');bs.inputs['Base Color'].default_value=color;bs.inputs['Metallic'].default_value=metal;bs.inputs['Roughness'].default_value=rough;m.diffuse_color=color
    if name=='light':bs.inputs['Emission Color'].default_value=color;bs.inputs['Emission Strength'].default_value=3
    if name in ('floor','corridor','steel304'):
        n=m.node_tree.nodes.new('ShaderNodeTexNoise');n.inputs['Scale'].default_value=180 if name=='steel304' else 90;n.inputs['Detail'].default_value=2
        bump=m.node_tree.nodes.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.13;bump.inputs['Distance'].default_value=.002
        m.node_tree.links.new(n.outputs['Fac'],bump.inputs['Height']);m.node_tree.links.new(bump.outputs['Normal'],bs.inputs['Normal'])
    mats[name]=m
# Original animal visual materials are separate from the facility CMF palette.
for p in scene_data['parts']:
    if 'rgba' not in p or p['material'] in mats:continue
    m=bpy.data.materials.new(p['material']);m.use_nodes=True
    shader=next(n for n in m.node_tree.nodes if n.type=='BSDF_PRINCIPLED')
    shader.inputs['Base Color'].default_value=p['rgba'];shader.inputs['Roughness'].default_value=.82
    m.diffuse_color=p['rgba'];mats[p['material']]=m
white=bpy.data.materials.new('sign_white');white.diffuse_color=(.94,.98,.96,1)
collections={}
def coll(name):
    if name not in collections:
        c=bpy.data.collections.new(name);sc.collection.children.link(c);collections[name]=c
    return collections[name]
def object_mesh(name,verts,faces,mat,sid,collection):
    mesh=bpy.data.meshes.new(name);mesh.from_pydata(verts,[],faces);mesh.update();obj=bpy.data.objects.new(name,mesh);coll(collection).objects.link(obj);obj.data.materials.append(mats[mat]);obj['semantic_id']=sid;obj['units']='metres';return obj
def mesh_box(c,s):
    x,y,z=c;a,b,h=[v/2 for v in s]
    v=[(x+i*a,y+j*b,z+k*h) for i,j,k in [(-1,-1,-1),(-1,-1,1),(-1,1,-1),(-1,1,1),(1,-1,-1),(1,-1,1),(1,1,-1),(1,1,1)]]
    return v,[(0,4,6,2),(1,3,7,5),(0,1,5,4),(2,6,7,3),(0,2,3,1),(4,5,7,6)]
def mesh_cylinder(a,b,r):
    a,b=Vector(a),Vector(b);w=(b-a).normalized();u=w.cross(Vector((0,0,1)))
    if u.length<.1:u=w.cross(Vector((0,1,0)))
    u.normalize();v=w.cross(u);n=12
    verts=[tuple(p+r*(math.cos(i*2*math.pi/n)*u+math.sin(i*2*math.pi/n)*v)) for p in [a,b] for i in range(n)]
    faces=[tuple(reversed(range(n))),tuple(range(n,2*n))]+[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    return verts,faces
def mesh_ellipsoid(c,radii):
    # Shared low-poly latitude mesh for faces, ears, bodies and rounded limb ends.
    n,rings=12,8;verts=[]
    for j in range(rings+1):
        latitude=-math.pi/2+j*math.pi/rings
        for i in range(n):
            longitude=i*2*math.pi/n
            verts.append((c[0]+radii[0]*math.cos(latitude)*math.cos(longitude),
                          c[1]+radii[1]*math.cos(latitude)*math.sin(longitude),
                          c[2]+radii[2]*math.sin(latitude)))
    faces=[(j*n+i,j*n+(i+1)%n,(j+1)*n+(i+1)%n,(j+1)*n+i)
           for j in range(rings) for i in range(n)]
    return verts,faces
def mesh_part(p):
    if p['type']=='box':return mesh_box(p['center'],p['size'])
    if p['type']=='ellipsoid':return mesh_ellipsoid(p['center'],p['radii'])
    verts,faces=mesh_cylinder(p['a'],p['b'],p['radius'])
    if p['type']=='capsule':
        for endpoint in [p['a'],p['b']]:
            vs,fs=mesh_ellipsoid(endpoint,[p['radius']]*3);offset=len(verts)
            verts.extend(vs);faces.extend(tuple(i+offset for i in f) for f in fs)
    return verts,faces
for b in scene_data['boxes']:
    if b.get('hidden_visual'):continue
    obj=object_mesh(b['id'],*mesh_box(b['center'],b['size']),b['material'],b['semantic_id'],'Architecture')
    obj['collision']=b['collision'];obj['source_status']=b.get('source_status','generated_from_scene_json')
    if min(b['size'])>.025:
        be=obj.modifiers.new('Edge finish','BEVEL');be.width=.008;be.segments=2
        obj.modifiers.new('Weighted normals','WEIGHTED_NORMAL')
animal_instances={a['id']:a for a in scene_data.get('animal_instances',[])}
groups=defaultdict(lambda:[[],[]])
for p in scene_data['parts']:
    vs,fs=mesh_part(p)
    animal=animal_instances.get(p['semantic_id'])
    if animal:
        rotation=Quaternion(animal['initial_pose']['quaternion_wxyz']);anchor=Vector(animal['initial_pose']['position_m']);origin=Vector(animal['origin'])
        vs=[tuple(anchor+rotation@(Vector(v)-origin)) for v in vs]
    target=groups[(p['semantic_id'],p['material'])];off=len(target[0]);target[0].extend(vs);target[1].extend([tuple(i+off for i in f) for f in fs])
for (sid,mat),(vs,fs) in groups.items():
    group='Animals / seeded initial 6D pose snapshot' if sid.startswith('SIM-') else f"Cages / {len(scene_data['inspection_targets'])//2} units / {len(scene_data['inspection_targets'])} compartments"
    obj=object_mesh(sid+'__'+mat,vs,fs,mat,sid,group)
    if sid.startswith('SIM-'):
        obj['occupancy']='simulated';obj['behavior_model']='runtime MuJoCo smooth SE3; no Blender keys';obj['collision']=False
for d in scene_data['labels']:
    font=bpy.data.curves.new(d['text'],'FONT');font.body=d['text'];font.size=d['size'];font.align_x='CENTER';font.extrude=.0005
    if d.get('physical_plate'):font.align_y='CENTER'
    ob=bpy.data.objects.new('Label '+d['text'],font);coll('Semantic labels').objects.link(ob);ob.location=d['position'];ob.rotation_euler=d['rotation'];ob.data.materials.append(white);ob['semantic_id']=d['semantic_id']
# Real open-source articulated robot meshes in their collision-safe neutral pose.
before=set(bpy.data.objects);bpy.ops.import_scene.gltf(filepath=str(ROOT/'robot/neutral_robot.glb'))
root=bpy.data.objects.new('robot',None);coll('Robot').objects.link(root);root['semantic_id']='robot'
for ob in set(bpy.data.objects)-before-{root}:
    if ob.parent is None:ob.parent=root
    ob['semantic_id']='robot'
    # Some glTF imports preserve COLOR_0 without a material using it. Each source
    # MuJoCo geom has one colour: bind it explicitly so robot CMF survives export.
    if ob.type=='MESH':
        attr=ob.data.color_attributes.active_color
        color=tuple(attr.data[0].color) if attr and len(attr.data) else (.13,.17,.20,1)
        material=bpy.data.materials.new('Robot '+ob.name);material.use_nodes=True
        shader=next(n for n in material.node_tree.nodes if n.type=='BSDF_PRINCIPLED')
        shader.inputs['Base Color'].default_value=color
        shader.inputs['Metallic'].default_value=0 if 'tire' in ob.name or 'caster' in ob.name else .45
        shader.inputs['Roughness'].default_value=.65 if 'tire' in ob.name else .32
        material.diffuse_color=color;ob.data.materials.clear();ob.data.materials.append(material)
root.location=(*scene_data['robot_spawn'][:2],0);root.rotation_euler.z=scene_data['robot_spawn'][2]
sc.world.use_nodes=True;background=next(n for n in sc.world.node_tree.nodes if n.type=='BACKGROUND');background.inputs[0].default_value=(.56,.68,.75,1);background.inputs[1].default_value=.45
def area(name,p,power,size):
    data=bpy.data.lights.new(name,'AREA');data.energy=power;data.shape='DISK';data.size=size;ob=bpy.data.objects.new(name,data);coll('Lighting').objects.link(ob);ob.location=p
area('Large softbox',(9,7,13),4200,14)
area('Warm fill',(4,0,9),1900,8)
for room in scene_data['rooms']:
    x0,y0,x1,y1=room['bounds'];area('Room '+room['id'],((x0+x1)/2,(y0+y1)/2,4.5),350,4)
def camera(name,p,target,ortho=None):
    data=bpy.data.cameras.new(name);ob=bpy.data.objects.new(name,data);coll('Cameras').objects.link(ob);ob.location=p;ob.rotation_euler=(Vector(target)-ob.location).to_track_quat('-Z','Y').to_euler();data.lens=23
    if ortho:data.type='ORTHO';data.ortho_scale=ortho
    return ob
overview=camera('01 / Core cutaway',(29,-17,29),(9.5,7,0),29)
if scene_data.get('variant')=='dogroom':
    b=scene_data['bounds'];cx=(b[0]+b[2])/2;cy=(b[1]+b[3])/2
    overview.location=(cx+18,cy-24,29)
    overview.rotation_euler=(Vector((cx,cy,0))-overview.location).to_track_quat('-Z','Y').to_euler()
    overview.data.ortho_scale=max(b[2]-b[0],b[3]-b[1])*1.35
room=scene_data['rooms'][0];x0,y0,x1,y1=room['bounds']
close=camera('02 / Stainless cage detail',(x0+5.8,(y0+y1)/2,1.65),(x0+2.3,y1-.7,1.1))
sc.render.engine='CYCLES';sc.cycles.samples=32;sc.cycles.use_denoising=True
try:
    prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
    for dev in prefs.devices:dev.use=dev.type!='CPU'
    sc.cycles.device='GPU'
except Exception as e:print('Cycles CPU fallback:',e)
sc.render.resolution_x=1600;sc.render.resolution_y=1100;sc.render.resolution_percentage=100
sc.view_settings.view_transform='AgX';sc.camera=overview
sc['scene_graph']='scene_graph.json';sc['source']='CAD + user cage specification';sc['assumptions']=json.dumps(scene_data['config']['assumptions'])
# Embed source graph in native .blend and retain ID extras in the interchange asset.
txt=bpy.data.texts.new('scene_graph.json');txt.write(args.scene.with_name('scene_graph.json').read_text())
for screen in bpy.data.screens:
    for ar in screen.areas:
        if ar.type=='VIEW_3D':
            ar.spaces.active.region_3d.view_distance=28
            ar.spaces.active.region_3d.view_location=(1.5,7.9,0) if scene_data.get('variant')=='dogroom' else (9,7,0)
            ar.spaces.active.shading.type='MATERIAL'
bpy.ops.wm.save_as_mainfile(filepath=str(args.blend))
bpy.ops.export_scene.gltf(filepath=str(args.glb),export_format='GLB',export_extras=True,export_cameras=False,export_lights=False)
if not args.no_render:
    # Open two exterior facades only for the editorial cutaway. Native model stays complete.
    hidden=[]
    for ob in bpy.data.objects:
        if ob.name.endswith('_east') or ob.name in ['W323_south','outer_west','crop_south','lobby_south']:
            ob.hide_render=True;hidden.append(ob)
    sc.render.filepath=str(out/'overview.png');bpy.ops.render.render(write_still=True)
    for ob in hidden:ob.hide_render=False
    sc.camera=close;sc.render.resolution_x=1400;sc.render.resolution_y=1000;sc.render.filepath=str(out/'cage_detail.png');bpy.ops.render.render(write_still=True)
print('BLENDER BUILD COMPLETE')
