#!/usr/bin/env python3
"""Generate a package:// mesh URI variant for ROS resource_retriever/RViz."""
from pathlib import Path
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1]

def export():
    tree=E.parse(ROOT/'urdf/mobile_robot_original.urdf')
    for mesh in tree.findall('.//mesh'):
        name=mesh.get('filename')
        if not name.startswith('../meshes/'):raise ValueError('Unexpected mesh URI '+name)
        mesh.set('filename','package://mobile_robot_original/'+name.removeprefix('../'))
    extension=tree.find('mujoco')
    if extension is not None:tree.getroot().remove(extension)
    E.indent(tree,space='  ')
    tree.write(ROOT/'urdf/mobile_robot_original_ros.urdf',encoding='utf-8',xml_declaration=True)
    print('Updated ROS package:// URDF variant')

if __name__=='__main__':export()
