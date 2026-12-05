#!/usr/bin/env python3
"""Prepare independent MuJoCo models from audited URDF files; no robot IO."""
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import mujoco

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'simulation'
GENERATED = SIM / 'generated'
ARM_SHARE = Path('/home/openarm/ros2_ws/install/openarm_description/share/openarm_description')


def prepare(name, source, hand=False):
    folder = GENERATED / name
    meshes = folder / 'meshes'
    meshes.mkdir(parents=True, exist_ok=True)
    root = ET.parse(source).getroot()
    if root.findall('.//ros2_control') or root.findall('.//hardware'):
        raise ValueError('Hardware configuration must not be included in simulation')
    copied = {}
    for item in root.findall('.//mesh'):
        uri = item.get('filename')
        if uri.startswith('package://openarm_description/'):
            path = ARM_SHARE / uri.removeprefix('package://openarm_description/')
        elif uri.startswith('package://'):
            raise ValueError('Unexpected package URI: ' + uri)
        else:
            path = source.parent / uri
        if path.suffix.lower() == '.dae':
            path = path.with_suffix('.stl')
        path = path.resolve(strict=True)
        if path not in copied:
            dest = meshes / (str(len(copied)) + '_' + path.name)
            shutil.copyfile(path, dest)
            copied[path] = dest
        item.set('filename', str(copied[path]))
    extra = ET.SubElement(root, 'mujoco')
    ET.SubElement(extra, 'compiler', discardvisual='false', strippath='false', fusestatic='false')
    urdf = folder / 'model.urdf'
    ET.ElementTree(root).write(urdf, encoding='utf-8', xml_declaration=True)
    model = mujoco.MjModel.from_xml_path(str(urdf))
    mjcf = folder / 'model.xml'
    mujoco.mj_saveLastXML(str(mjcf), model)
    scene = ET.parse(mjcf).getroot()
    option = scene.find('option')
    if option is None:
        option = ET.SubElement(scene, 'option')
    option.set('timestep', '0.002')
    option.set('gravity', '0 0 0')
    option.set('integrator', 'implicitfast')
    joints = {j.get('name'): j for j in root.findall('joint') if j.get('type') != 'fixed'}
    active = [n for n, j in joints.items() if j.find('mimic') is None]
    if hand:
        prefix = 'rh_' if name == 'o6_right' else 'lh_'
        active = [prefix + n for n in ('thumb_cmc_pitch', 'thumb_cmc_yaw',
                  'index_mcp_pitch', 'middle_mcp_pitch', 'ring_mcp_pitch', 'pinky_mcp_pitch')]
    ranges = {n: [float(j.find('limit').get(k)) for k in ('lower', 'upper')] for n, j in joints.items()}
    mimics, adjustments = [], []
    equality = ET.SubElement(scene, 'equality')
    for name_j, joint in joints.items():
        mimic = joint.find('mimic')
        if mimic is None:
            continue
        parent = mimic.get('joint')
        multiplier = float(mimic.get('multiplier', '1'))
        offset = float(mimic.get('offset', '0'))
        if multiplier <= 0:
            raise ValueError('This model adapter expects positive mimic multipliers')
        implied = [(v - offset) / multiplier for v in ranges[name_j]]
        before = ranges[parent].copy()
        ranges[parent] = [max(before[0], implied[0]), min(before[1], implied[1])]
        if before != ranges[parent]:
            adjustments.append({'joint': parent, 'original_range': before,
                                'simulation_range': ranges[parent], 'reason': 'Respect mimic child limits'})
        ET.SubElement(equality, 'joint', joint1=name_j, joint2=parent,
                      polycoef=f'{offset} {multiplier} 0 0 0')
        mimics.append({'joint': name_j, 'parent': parent, 'multiplier': multiplier, 'offset': offset})
    actuator = ET.SubElement(scene, 'actuator')
    for n in active:
        limit = ' '.join(str(v) for v in ranges[n])
        target = scene.find(f".//worldbody//joint[@name='{n}']")
        target.set('range', limit)
        target.set('limited', 'true')
        target.set('damping', '0.02' if hand else '0.5')
        # These are offline demonstration gains/force caps, never hardware settings.
        force = 0.2 if hand else min(40.0, float(joints[n].find('limit').get('effort')))
        ET.SubElement(actuator, 'position', name=n, joint=n,
                      kp='1' if hand else '80', kv='0.03' if hand else '8',
                      ctrllimited='true', ctrlrange=limit, forcelimited='true',
                      forcerange=f'-{force} {force}')
    ET.indent(scene)
    ET.ElementTree(scene).write(mjcf, encoding='utf-8', xml_declaration=True)
    model = mujoco.MjModel.from_xml_path(str(mjcf))
    metadata = {'name': name, 'source': str(source), 'model': str(mjcf),
                'active_joints': active, 'ranges_rad': ranges, 'mimics': mimics,
                'adjustments': adjustments, 'nq': model.nq, 'nu': model.nu,
                'model_mass_kg': float(model.body_mass.sum()),
                'physical_parameters_validated': False,
                'notes': ['No CAN, ROS topics or real robot connection.',
                          'Gravity off initially. Gains, damping and force caps are simulation examples.',
                          'Mass, inertia, friction and mounting transforms are not calibrated on this robot.']}
    (folder / 'metadata.json').write_text(json.dumps(metadata, indent=2) + '\n')
    return metadata


def main():
    results = [prepare('arms', SIM / 'source/openarm_bimanual_no_hand.urdf')]
    for side in ('right', 'left'):
        results.append(prepare('o6_' + side, SIM / f'vendor/linkerhand/O6/{side}/linkerhand_o6_{side}.urdf', True))
    (GENERATED / 'manifest.json').write_text(json.dumps(results, indent=2) + '\n')
    for row in results:
        print(row['name'], 'joints', row['nq'], 'actuators', row['nu'], 'model_mass_kg', row['model_mass_kg'], 'adjustments', row['adjustments'])


if __name__ == '__main__':
    main()
