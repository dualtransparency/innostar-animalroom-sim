"""Derive robot-free MJCFs, retaining doors, animals, semantics and textures."""
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.scenarios import get_scenario

def export(name):
    scenario = get_scenario(name)
    tree = ET.parse(scenario.model)
    root = tree.getroot()
    root.set('model', f'innostar_{name}_environment')
    body = root.find('worldbody')
    body.remove(body.find("body[@name='robot_base']"))
    for tag in ['contact', 'equality', 'keyframe', 'sensor', 'tendon', 'default']:
        for item in root.findall(tag):
            root.remove(item)
    # All environmental joints/geometries carry explicit properties.
    for mesh in root.findall('asset/mesh'):
        root.find('asset').remove(mesh)
    compiler = root.find('compiler')
    compiler.attrib.pop('meshdir', None)
    joints = {door['joint'] for door in scenario.scene['doors']}
    actuators = root.find('actuator')
    for actuator in list(actuators):
        if actuator.get('joint') not in joints:
            actuators.remove(actuator)
    ET.indent(tree)
    tree.write(scenario.environment, encoding='unicode')
    return scenario.environment

if __name__ == '__main__':
    for name in ['monkey', 'dog']:
        print(export(name))
