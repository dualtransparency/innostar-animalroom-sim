#!/usr/bin/env python3
import os
os.environ.setdefault('MUJOCO_GL','egl')
from pathlib import Path
import json
import mujoco
from PIL import Image
from pose_mapping import PoseMapper
ROOT=Path(__file__).resolve().parents[1]
m=mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/scene.xml'));d=mujoco.MjData(m)
mapper=PoseMapper(m,allow_uncalibrated=True);mujoco.mj_forward(m,d)
renderer=mujoco.Renderer(m,height=1400,width=1400)
opt=mujoco.MjvOption();opt.geomgroup[3]=0

def render(name,lookat,distance,azimuth,elevation):
    cam=mujoco.MjvCamera();cam.lookat[:]=lookat;cam.distance=distance;cam.azimuth=azimuth;cam.elevation=elevation
    renderer.update_scene(d,camera=cam,scene_option=opt)
    Image.fromarray(renderer.render()).save(ROOT/'preview'/name)

render('01_original_reference.png',[0,0,.90],2.75,140,-12)
render('02_front.png',[0,0,.89],2.7,180,-5)
render('03_zed2i_top_mount.png',[-.03,0,1.65],.62,135,-8)
render('04_o6_10mm_flange.png',[.08,-.197,.89],.50,140,-10)
render('07_base_four_sensors.png',[0,0,.28],1.15,140,-24)
render('08_base_rear_sensors.png',[0,0,.28],1.15,320,-24)
rgba=m.geom_rgba.copy()
for i in range(m.ngeom):
    if d.geom_xpos[i,2]>.55 or 'original_shell' in (m.geom(i).name or ''):m.geom_rgba[i,3]=0
render('09_base_top_layout.png',[0,0,.28],1.1,180,-80)
m.geom_rgba[:]=rgba
render('10_front_sensor_window.png',[.24,0,.3005],.32,180,-4)
sample=json.loads((ROOT/'config/example_model_pose.jsonl').read_text().splitlines()[30]);mapper.apply(d,sample)
render('05_joint_pose_check.png',[0,0,.87],2.75,140,-12)
for i in range(m.ngeom):
    if 'original_shell' in (m.geom(i).name or ''):m.geom_rgba[i,3]=0
render('06_mechanisms_visible.png',[0,0,.87],2.75,140,-12)
renderer.close();print('Wrote ten MuJoCo previews')
