#!/usr/bin/env python3
"""Convert the delivered URDF using MuJoCo's actual URDF importer."""
from pathlib import Path
import argparse
import copy
import json
import xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation
import mujoco

ROOT=Path(__file__).resolve().parents[1]

def values(e, key, default):
    return np.array([float(v) for v in e.get(key,default).split()]) if e is not None else np.array([float(v) for v in default.split()])

def vec(v):return ' '.join(f'{float(x):.12g}' for x in v)

def save(e,p):
    E.indent(e,space='  ');E.ElementTree(e).write(p,encoding='utf-8',xml_declaration=True)

def convert(urdf=None):
    urdf=Path(urdf or ROOT/'urdf/mobile_robot_original.urdf').resolve()
    out=ROOT/'mujoco';out.mkdir(exist_ok=True)
    m=mujoco.MjModel.from_xml_path(str(urdf))
    path=out/'mobile_robot_original.xml'
    mujoco.mj_saveLastXML(str(path),m)
    xml=E.parse(path).getroot();source=E.parse(urdf).getroot()
    compiler=xml.find('compiler');compiler.set('angle','radian');compiler.set('fusestatic','false')
    # Restore full-precision URDF frames after mj_saveLastXML's numeric formatting.
    bodies={b.get('name'):b for b in xml.findall('.//body')}
    mjjoints={j.get('name'):j for j in xml.findall('.//body/joint')}
    for j in source.findall('joint'):
        b=bodies[j.find('child').get('link')];o=j.find('origin')
        b.set('pos',vec(values(o,'xyz','0 0 0')))
        q=Rotation.from_euler('xyz',values(o,'rpy','0 0 0')).as_quat()
        b.set('quat',vec(q[[3,0,1,2]]))
        if j.get('type')!='fixed':
            mjjoints[j.get('name')].set('axis',vec(values(j.find('axis'),'xyz','1 0 0')))
            limit=j.find('limit')
            if limit is not None and 'lower' in limit.attrib:
                mjjoints[j.get('name')].set('range',limit.get('lower')+' '+limit.get('upper'))
    # Relative asset paths remain portable after copying the complete package.
    for mesh in xml.findall('asset/mesh'):
        p=Path(mesh.get('file'))
        if p.is_absolute():
            try:mesh.set('file','../'+p.relative_to(ROOT).as_posix())
            except ValueError:raise ValueError(f'Non-portable mesh outside package: {p}')
    eq=xml.find('equality')
    if eq is None:eq=E.SubElement(xml,'equality')
    existing={j.get('joint1'):j for j in eq.findall('joint')}
    for j in source.findall('joint'):
        mimic=j.find('mimic')
        if mimic is None:continue
        row=existing.get(j.get('name'))
        if row is None:row=E.SubElement(eq,'joint',joint1=j.get('name'))
        row.set('joint2',mimic.get('joint'))
        row.set('polycoef',f"{mimic.get('offset','0')} {mimic.get('multiplier','1')} 0 0 0")
    option=E.SubElement(xml,'option',gravity='0 0 0',timestep='0.002')
    E.SubElement(option,'flag',contact='disable')
    # Contact proxies are hidden and inactive in pose-alignment scenes.
    for geom in xml.findall('.//geom'):
        visual=geom.get('contype')=='0' and geom.get('conaffinity')=='0'
        geom.set('group','1' if visual else '3')
        geom.set('contype','0');geom.set('conaffinity','0')
        if not visual:geom.set('rgba','0.4 0.6 1 0')
    save(xml,path)
    scene=copy.deepcopy(xml);scene.set('model','Original mobile robot - pose alignment')
    E.SubElement(scene.find('asset'),'texture',name='studio_sky',type='skybox',builtin='gradient',rgb1='.72 .78 .85',rgb2='.92 .94 .97',width='512',height='3072')
    v=E.SubElement(scene,'visual')
    E.SubElement(v,'global',offwidth='1800',offheight='1400')
    E.SubElement(v,'headlight',ambient='.28 .28 .28',diffuse='.40 .40 .40',specular='.12 .12 .12')
    E.SubElement(v,'quality',shadowsize='4096')
    E.SubElement(v,'rgba',haze='.93 .95 .97 1')
    world=scene.find('worldbody')
    E.SubElement(world,'geom',name='display_floor',type='plane',pos='0 0 .004',size='3 3 .01',rgba='.85 .87 .90 1',contype='0',conaffinity='0',group='2')
    E.SubElement(world,'light',name='key',pos='2 -2 4',dir='-.5 .5 -1',diffuse='.4 .4 .4',castshadow='true')
    E.SubElement(world,'light',name='fill',pos='-1 2 3',dir='.4 -.5 -1',diffuse='.2 .2 .2',castshadow='false')
    save(scene,out/'scene.xml')
    floating=copy.deepcopy(scene);floating.set('model','Original mobile robot - optional floating base')
    E.SubElement(floating.find(".//body[@name='base_link']"),'freejoint',name='floating_base_joint')
    save(floating,out/'scene_floating.xml')
    checks={}
    for p in [path,out/'scene.xml',out/'scene_floating.xml']:
        mm=mujoco.MjModel.from_xml_path(str(p));dd=mujoco.MjData(mm);mujoco.mj_forward(mm,dd)
        checks[p.name]=dict(nbody=mm.nbody,njnt=mm.njnt,nq=mm.nq,nv=mm.nv,neq=mm.neq)
    (ROOT/'checks/import_report.json').write_text(json.dumps(dict(mujoco_version=mujoco.__version__,files=checks),indent=2)+'\n')
    print(json.dumps(checks,indent=2))
    return checks

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--urdf',type=Path);args=ap.parse_args();convert(args.urdf)
