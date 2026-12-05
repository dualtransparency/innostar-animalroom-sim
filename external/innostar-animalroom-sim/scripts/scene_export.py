"""Metric scene -> standalone MJCF, supporting doorway frames of any yaw.

Dog-room exporter. Existing monkey artifacts and its builder remain untouched.
"""
from pathlib import Path
import math
import os
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image, ImageDraw, ImageFont

PALETTE={'wall':'.84 .86 .83 1','floor':'.47 .60 .55 1','corridor':'.35 .48 .47 1',
 'teal':'.04 .31 .33 1','steel304':'.64 .69 .72 1','tray':'.36 .43 .47 1',
 'rubber':'.04 .05 .05 1','latch':'.14 .17 .18 1','label':'.08 .27 .32 1',
 'cove':'.56 .65 .62 1','light':'.96 .96 .85 1','vent':'.62 .69 .67 1','glass':'.23 .46 .54 .65'}


def export_mjcf(scene, root_path, output):
    output=Path(output);out=output.parent;out.mkdir(parents=True,exist_ok=True)
    labels=out/'labels';labels.mkdir(exist_ok=True)
    tree=ET.parse(root_path/'robot/mobile_aloha.xml');root=tree.getroot();root.set('model','InnoStar_DogRoom_v1')
    compiler=root.find('compiler')
    for key in ('meshdir','texturedir'):
        if compiler.get(key):compiler.set(key,os.path.relpath(root_path/'robot'/compiler.get(key),out))
    compiler.set('texturedir','.')
    wb=root.find('worldbody')
    for elem in list(wb):
        if elem.tag in ('geom','light','camera'):wb.remove(elem)
    ET.SubElement(wb,'light',pos='1 7 10',dir='0 0 -1',diffuse='.8 .8 .8',directional='true')
    ET.SubElement(wb,'camera',name='overview',pos='24 -15 28',xyaxes='.7 .7 0 -.5 .5 .7')
    door_bodies={};door_specs={d['id']:d for d in scene['doors']}
    for d in scene['doors']:
        # All box sizes are world-axis aligned at q=0. Revolute rotation works
        # identically for mirrored doors; no per-body initial rotation needed.
        body=ET.SubElement(wb,'body',name=d['id']+'_body',pos=' '.join(map(str,d['pivot'])))
        ET.SubElement(body,'joint',name=d['joint'],type='hinge',axis='0 0 -1',range=f'0 {math.pi/2}',damping='18',armature='1')
        ET.SubElement(root.find('actuator'),'position',name=d['actuator'],joint=d['joint'],kp='450',kv='70',ctrlrange=f'0 {math.pi/2}',forcerange='-90 90')
        door_bodies[d['id']]=body
    for key in root.findall('keyframe/key'):
        for field in ['qpos','qvel','ctrl']:
            if key.get(field):key.set(field,key.get(field)+' 0'*len(scene['doors']))
    for b in scene['boxes']:
        if b.get('planning_only'):continue
        center=np.array(b['center']);did=b.get('dynamic_door')
        if did:center-=door_specs[did]['pivot']
        ET.SubElement(door_bodies.get(did,wb),'geom',name=b['id'],type='box',pos=' '.join(map(str,center)),
            size=' '.join(str(v/2) for v in b['size']),rgba='0 0 0 0' if b.get('hidden_visual') else PALETTE[b['material']],
            group='3' if b.get('hidden_visual') else '0',contype='1' if b['collision'] else '0',conaffinity='1' if b['collision'] else '0',
            friction='.8 .02 .002',density='250' if did else '1000')
    animals={a['id']:a for a in scene['animal_instances']};bodies={}
    for aid,a in animals.items():
        pose=a['initial_pose'];bodies[aid]=ET.SubElement(wb,'body',name=aid,mocap='true',pos=' '.join(map(str,pose['position_m'])),quat=' '.join(map(str,pose['quaternion_wxyz'])))
    for part in scene['parts']:
        aid=part['semantic_id'];origin=np.array(animals[aid]['origin']) if aid in animals else np.zeros(3)
        at=dict(name=part['id'],type=part['type'],rgba=' '.join(map(str,part['rgba'])) if 'rgba' in part else PALETTE[part['material']],contype='0',conaffinity='0',group='1')
        if part['type'] in ('box','ellipsoid'):
            at['pos']=' '.join(map(str,np.array(part['center'])-origin))
            at['size']=' '.join(map(str,np.array(part['size'])/2 if part['type']=='box' else part['radii']))
        else:
            at['fromto']=' '.join(map(str,np.r_[np.array(part['a'])-origin,np.array(part['b'])-origin]));at['size']=str(part['radius'])
        ET.SubElement(bodies.get(aid,wb),'geom',**at)
    asset=root.find('asset');font=ImageFont.truetype('DejaVuSans-Bold.ttf',58)
    for d in scene['labels']:
        if not d.get('physical_plate'):continue
        im=Image.new('RGB',(512,128),(15,58,64));draw=ImageDraw.Draw(im)
        draw.rounded_rectangle((3,3,508,124),12,outline=(166,202,195),width=3)
        draw.text((256,64),d['text'],font=font,anchor='mm',fill=(248,252,240))
        path=labels/(d['semantic_id']+'.png');im.save(path)
        name=d['id'];texture='tex_'+name;material='mat_'+name
        ET.SubElement(asset,'texture',name=texture,type='2d',file=str(Path('labels')/path.name))
        ET.SubElement(asset,'material',name=material,texture=texture,texrepeat='1 1',texuniform='false',rgba='1 1 1 1',specular='0',emission='.15')
        ET.SubElement(wb,'geom',name=name,type='box',pos=' '.join(map(str,d['position'])),xyaxes=' '.join(map(str,d['xyaxes'])),
            size=' '.join(str(v/2) for v in d['dimensions']),material=material,contype='0',conaffinity='0',group='1')
    visual=root.find('visual')
    if visual is None:visual=ET.SubElement(root,'visual')
    glob=visual.find('global')
    if glob is None:glob=ET.SubElement(visual,'global')
    glob.set('offwidth','1600');glob.set('offheight','1000')
    ET.indent(root);tree.write(output,encoding='unicode')
