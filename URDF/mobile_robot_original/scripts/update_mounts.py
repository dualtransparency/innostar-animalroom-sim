#!/usr/bin/env python3
"""Apply editable camera/flange parameters to the portable URDF and regenerate MJCF."""
from pathlib import Path
import json
import xml.etree.ElementTree as E
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
from kinematics import forward_kinematics
from convert_to_mujoco import convert,vec,save
ROOT=Path(__file__).resolve().parents[1]

def update():
    params=json.loads((ROOT/'config/model_parameters.json').read_text())
    path=ROOT/'urdf/mobile_robot_original.urdf';fk=forward_kinematics(path)
    robot=E.parse(path).getroot();joints={j.get('name'):j for j in robot.findall('joint')}
    def pose(name,xyz,rpy=(0,0,0)):
        e=joints[name].find('origin');e.set('xyz',vec(xyz));e.set('rpy',vec(rpy))
    c=params['camera'];w=params['wrist'];size=c['plate_size_xyz']
    if c['parent']!='mast_link':raise ValueError('Camera is fixed to mast_link; changing parent requires explicit kinematic integration')
    pose('camera_anchor_fixed',c['mount_anchor_xyz'])
    pose('camera_plate_fixed',c['plate_offset_xyz'],c['plate_rpy'])
    pose('ball_base_fixed',[*c['ball_base_xy'],size[2]])
    pose('ball_angle_fixed',[0,0,c['ball_pivot_height']],c['ball_rpy'])
    pose('zed2i_mount_fixed',[0,0,c['ball_pivot_to_camera_mount']])
    mesh=trimesh.creation.box(extents=size);mesh.apply_translation([0,0,size[2]/2]);mesh.export(ROOT/'meshes/visual/camera_plate.stl')
    height=c['plate_offset_xyz'][2]
    if height<=0:raise ValueError('Plate stand-off height must be positive')
    # Riser is an envelope only; lateral offset and tilt do not define a manufactured support.
    mesh=trimesh.creation.cylinder(radius=.018,height=height,sections=48);mesh.apply_translation([0,0,height/2]);mesh.export(ROOT/'meshes/visual/camera_riser_envelope.stl')
    C=np.array([[0,1,0],[-1,0,0],[0,0,1]])
    for side in ['left','right']:
        center=np.array(w[side+'_mount_xyz'])-[0,0,w['flange_thickness']/2]
        wrist=fk['openarm_'+side+'_link7']
        pose(side+'_hand_flange_fixed',wrist[:3,:3].T@(center-wrist[:3,3]))
        rot=C@Rotation.from_euler('xyz',w[side+'_hand_design_rpy_deg'],degrees=True).as_matrix()
        pose(side+'_o6_mount_fixed',[0,0,-w['flange_thickness']/2],Rotation.from_matrix(rot).as_euler('xyz'))
        mesh=trimesh.creation.cylinder(radius=w['flange_diameter']/2,height=w['flange_thickness'],sections=64)
        mesh.export(ROOT/f'meshes/visual/{side}_hand_flange_link.stl')
    save(robot,path);convert(path)
    print('Mount frames and envelopes updated. Joint calibration mapping preserved; inertias remain approximate.')

if __name__=='__main__':update()
