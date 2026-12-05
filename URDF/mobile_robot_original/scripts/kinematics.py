"""Small independent URDF forward kinematics implementation for validation."""
import xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation

def parse_vec(e,key,default):return np.array([float(x) for x in (e.get(key,default) if e is not None else default).split()])

def forward_kinematics(path,positions=None):
    root=E.parse(path).getroot();positions=positions or {}
    joints={j.find('child').get('link'):j for j in root.findall('joint')}
    links=[l.get('name') for l in root.findall('link')];result={}
    def solve(n):
        if n in result:return result[n]
        if n not in joints:result[n]=np.eye(4);return result[n]
        j=joints[n];origin=j.find('origin');t=np.eye(4)
        t[:3,3]=parse_vec(origin,'xyz','0 0 0')
        t[:3,:3]=Rotation.from_euler('xyz',parse_vec(origin,'rpy','0 0 0')).as_matrix()
        motion=np.eye(4);kind=j.get('type');q=positions.get(j.get('name'),0.)
        axis=parse_vec(j.find('axis'),'xyz','1 0 0');axis/=np.linalg.norm(axis)
        if kind in ['revolute','continuous']:motion[:3,:3]=Rotation.from_rotvec(axis*q).as_matrix()
        elif kind=='prismatic':motion[:3,3]=axis*q
        elif kind!='fixed':raise ValueError('Unsupported type '+kind)
        result[n]=solve(j.find('parent').get('link'))@t@motion
        return result[n]
    for n in links:solve(n)
    return result
