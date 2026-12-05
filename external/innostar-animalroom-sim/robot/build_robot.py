"""Compose a differential-drive research proxy with Menagerie's ALOHA 2 arms.

Generated files are reproducible resources, not hand-authored source edits.
The chassis is a project assumption; arm descriptions remain BSD-3-Clause.
"""
from pathlib import Path
import argparse
import copy
import hashlib
import json
import math
import shutil
import warnings
import xml.etree.ElementTree as E

HERE = Path(__file__).resolve().parent
DEFAULT_SOURCE = HERE / 'vendor' / 'aloha'


def write_xml(root, path):
    E.indent(root, space='  ')
    E.ElementTree(root).write(path, encoding='unicode', xml_declaration=True)


def build(source):
    from observation_design import calculate
    design=calculate(json.loads((HERE.parent/'assets/scene.json').read_text()))
    lift_max=design['lift_range_m'][1];neutral_lift=design['neutral_lift_m']
    vendor = HERE / 'vendor' / 'aloha'
    vendor.mkdir(parents=True, exist_ok=True)
    for filename in ['LICENSE', 'README.md', 'aloha.xml', 'joint_position_actuators.xml', 'keyframe_ctrl.xml']:
        if not (vendor / filename).exists():
            shutil.copy2(source / filename, vendor / filename)
    for asset in (source / 'assets').iterdir():
        target = vendor / 'assets' / asset.name
        target.parent.mkdir(exist_ok=True)
        if not target.exists():
            shutil.copy2(asset, target)
    provenance = {'model_source': 'https://github.com/google-deepmind/mujoco_menagerie/tree/main/aloha',
                  'urdf_ancestor': 'https://github.com/Interbotix/interbotix_ros_manipulators/blob/main/interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/vx300s.urdf.xacro',
                  'license': 'BSD-3-Clause', 'source_kind': 'existing local Menagerie copy',
                  'sha256': {str(f.relative_to(vendor)): hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(vendor.rglob('*')) if f.is_file()}}
    (HERE / 'provenance.json').write_text(json.dumps(provenance, indent=2) + '\n')
    robot = E.parse(vendor / 'aloha.xml').getroot()
    white='.93 .94 .93 1'
    robot.find("asset/material[@name='black']").set('rgba',white)
    robot.set('model', 'innostar_lifting_mobile_bimanual_proxy')
    robot.find('compiler').set('meshdir', 'vendor/aloha/assets')
    option = robot.find('option')
    option.set('timestep', '0.002')
    option.set('integrator', 'implicitfast')
    world = robot.find('worldbody')
    arms = list(world.findall('body'))
    world.clear()
    base = E.SubElement(world, 'body', name='robot_base', pos='0 0 0')
    # Planar guide constrains heave/roll/pitch; translation and yaw remain dynamic.
    for name, kind, axis in [('base_x', 'slide', '1 0 0'), ('base_y', 'slide', '0 1 0'), ('base_yaw', 'hinge', '0 0 1')]:
        E.SubElement(base, 'joint', name=name, type=kind, axis=axis, damping='0.05')
    E.SubElement(base, 'geom', name='robot_chassis', type='box', pos='0 0 0.24', size='.30 .25 .10', mass='28', rgba=white)
    E.SubElement(base, 'geom', name='robot_column', type='box', pos='-.09 0 .57', size='.095 .10 .25', mass='8', rgba='.15 .20 .25 1')
    E.SubElement(base, 'geom', name='fixed_column_white_enclosure', type='box', pos='-.09 0 .57', size='.103 .112 .255', mass='.7', rgba=white)
    E.SubElement(base, 'geom', name='lift_guide_front', type='box', pos='.011 0 .57', size='.008 .085 .23', mass='.25', rgba='.62 .69 .74 1')
    E.SubElement(base, 'geom', name='robot_lidar', type='cylinder', pos='.22 0 .365', size='.055 .03', mass='.3', rgba='.10 .30 .35 1')
    E.SubElement(base, 'site', name='robot/base_anchor', pos='0 0 .24', size='.015', rgba='0 1 0 1')
    E.SubElement(base, 'site', name='robot/lidar_origin', pos='.22 0 .4', size='.005')
    for side, y in [('left', .28), ('right', -.28)]:
        suspension = E.SubElement(base, 'body', name='wheel_' + side + '_suspension', pos=f'0 {y} .12')
        E.SubElement(suspension, 'joint', name='suspension_' + side, type='slide', axis='0 0 1', range='-.03 .03', damping='100', stiffness='10000', springref='-.025')
        E.SubElement(suspension, 'inertial', pos='0 0 0', mass='.2', diaginertia='.001 .001 .001')
        wheel = E.SubElement(suspension, 'body', name='wheel_' + side + '_link')
        E.SubElement(wheel, 'joint', name='wheel_' + side, axis='0 1 0', damping='.03', armature='.015')
        E.SubElement(wheel, 'geom', name='wheel_' + side + '_tire', type='cylinder', size='.12 .035', euler='1.57079632679 0 0', mass='1.2', rgba='.045 .05 .055 1', friction='1.3 .005 .0001', condim='3')
    for name, x in [('front', .23), ('rear', -.23)]:
        E.SubElement(base, 'geom', name='caster_' + name, type='sphere', pos=f'{x} 0 .04', size='.04', mass='.2', friction='.001 .0001 .0001', priority='1', rgba='.15 .15 .15 1', condim='3')
    torso = E.SubElement(base, 'body', name='torso_link', pos='0 0 .78')
    E.SubElement(torso, 'geom', name='lift_moving_column', type='box', pos='-.09 0 -.08', size='.067 .067 .18', mass='3', rgba='.65 .71 .75 1')
    E.SubElement(torso, 'geom', name='torso_chest', type='box', pos='-.025 0 .30', size='.104 .134 .224', mass='8', rgba=white)
    E.SubElement(torso, 'geom', name='torso_front_panel', type='box', pos='.079 0 .32', size='.008 .10 .13', mass='.3', rgba='.10 .24 .30 1')
    E.SubElement(torso, 'geom', name='torso_status_strip', type='box', pos='.089 0 .43', size='.003 .071 .007', mass='.02', rgba='.09 .75 .84 1')
    E.SubElement(torso, 'geom', name='shoulder_yoke', type='box', pos='-.015 0 .515', size='.095 .245 .025', mass='1.5', rgba=white)
    for arm, y in zip(arms, [.235, -.235]):
        arm.set('pos', f'-.015 {y} .50')
        arm.attrib.pop('quat', None)
        arm.attrib.pop('euler', None)
        arm.set('euler', '3.141592653589793 0 0')
        torso.append(arm)
    E.SubElement(base, 'geom', name='sensor_lift_rail', type='box', pos=f'.10 0 {.93+(lift_max-1)/2}', size=f'.012 .025 {.56+(lift_max-1)/2}', mass='1.8', rgba='.77 .79 .80 1')
    platform = E.SubElement(base, 'body', name='sensor_lift_link', pos='.30 0 .448', gravcomp='1')
    E.SubElement(platform, 'joint', name='torso_lift', type='slide', axis='0 0 1', range=f'0 {lift_max}', damping='50', armature='.4')
    E.SubElement(platform, 'geom', name='sensor_carriage', type='box', pos='-.20 0 -.04', size='.02 .038 .04', mass='.4', rgba='.17 .23 .27 1')
    E.SubElement(platform, 'geom', name='sensor_support_arm', type='box', pos='-.10 0 -.07', size='.11 .025 .015', mass='.2', rgba='.55 .62 .67 1')
    E.SubElement(platform, 'geom', name='sensor_neck', type='cylinder', pos='0 0 -.035', size='.025 .035', mass='.12', rgba='.22 .28 .31 1')
    pan = E.SubElement(platform, 'body', name='head_pan_link', gravcomp='1')
    E.SubElement(pan, 'joint', name='head_pan', axis='0 0 1', range='-2.96705972839 2.96705972839', damping='1', armature='.025')
    E.SubElement(pan, 'geom', name='head_pan_hub', type='cylinder', size='.044 .028', mass='.35', rgba='.19 .25 .29 1')
    tilt = E.SubElement(pan, 'body', name='head_tilt_link', pos='.035 0 .04', gravcomp='1')
    E.SubElement(tilt, 'joint', name='head_tilt', axis='0 -1 0', range='-1.0471975512 1.2217304764', damping='1', armature='.02')
    E.SubElement(tilt, 'geom', name='head_shell', type='box', pos='-.008 0 0', size='.06 .105 .08', mass='.85', rgba=white)
    E.SubElement(tilt, 'geom', name='head_face_panel', type='box', pos='.054 0 .012', size='.006 .097 .044', mass='.08', rgba='.055 .085 .105 1')
    zed = E.SubElement(tilt, 'body', name='zed2i_link', pos='.068 0 .012', gravcomp='1')
    E.SubElement(zed, 'geom', name='zed2i_housing', type='box', size='.02155 .08765 .01515', mass='.219', rgba='.10 .13 .16 1')
    for side, y in [('left', .06), ('right', -.06)]:
        E.SubElement(zed, 'geom', name='zed2i_' + side + '_lens', type='cylinder', pos=f'.023 {y} 0', size='.0105 .001', euler='0 1.57079632679 0', mass='.005', rgba='.035 .19 .26 1')
        E.SubElement(tilt, 'camera', name='zed_' + side, pos=f'.092 {y} .012', xyaxes='0 -1 0 0 0 1', fovy='70')
        E.SubElement(tilt, 'site', name='zed_' + side + '_optical_center', pos=f'.092 {y} .012', size='.002', rgba='0 .8 1 .4')
    E.SubElement(tilt, 'camera', name='robot_inspection', pos='.092 .06 .012', xyaxes='0 -1 0 0 0 1', fovy='70')
    E.SubElement(tilt, 'camera', name='thermal_proxy', pos='.092 .06 .012', xyaxes='0 -1 0 0 0 1', fovy='70')
    for include in list(robot.findall('include')):
        robot.remove(include)
    actuator = E.parse(vendor / 'joint_position_actuators.xml').getroot().find('actuator')
    for side in ['left', 'right']:
        E.SubElement(actuator, 'velocity', name='wheel_' + side, joint='wheel_' + side, kv='80', ctrllimited='true', ctrlrange='-12 12', forcelimited='true', forcerange='-35 35')
    E.SubElement(actuator, 'position', name='torso_lift', joint='torso_lift', kp='20000', kv='500', ctrlrange=f'0 {lift_max}', forcerange='-500 500')
    E.SubElement(actuator, 'position', name='head_pan', joint='head_pan', kp='100', kv='12', ctrlrange='-2.96705972839 2.96705972839', forcerange='-20 20')
    E.SubElement(actuator, 'position', name='head_tilt', joint='head_tilt', kp='100', kv='12', ctrlrange='-1.0471975512 1.2217304764', forcerange='-20 20')
    robot.append(actuator)
    contact = robot.find('contact')
    # Adjacent mounting geometries overlap by construction.
    for arm in arms:
        E.SubElement(contact, 'exclude', body1='torso_link', body2=arm.get('name'))
    E.SubElement(contact, 'exclude', body1='robot_base', body2='torso_link')
    E.SubElement(contact, 'exclude', body1='sensor_lift_link', body2='head_tilt_link')
    E.SubElement(contact, 'exclude', body1='head_pan_link', body2='zed2i_link')
    for side in ['left', 'right']:
        E.SubElement(contact, 'exclude', body1='robot_base', body2='wheel_' + side + '_link')
    neutral = [0, -.96, 1.16, 0, -.30, 0, .0084, .0084]
    qpos = [0] * 7 + neutral * 2 + [neutral_lift, 0, 0]
    ctrl = (neutral[:7] * 2) + [0, 0, neutral_lift, 0, 0]
    keyframe = E.SubElement(robot, 'keyframe')
    E.SubElement(keyframe, 'key', name='neutral_pose', qpos=' '.join(map(str, qpos)), ctrl=' '.join(map(str, ctrl)))
    write_xml(robot, HERE / 'mobile_aloha.xml')
    fragments = HERE / 'include'
    fragments.mkdir(exist_ok=True)
    for tag in ['asset', 'default', 'contact', 'equality', 'actuator']:
        outer = E.Element('mujoco')
        elem = copy.deepcopy(robot.find(tag))
        if tag == 'asset':
            for mesh in elem.findall('mesh'):
                mesh.set('file', '../vendor/aloha/assets/' + mesh.get('file'))
        outer.append(elem)
        write_xml(outer, fragments / (tag + '.xml'))
    body_fragment = E.Element('mujoco')
    body_fragment.append(copy.deepcopy(base))
    write_xml(body_fragment, fragments / 'body.xml')
    metadata = {'name': 'InnoStar lifting mobile bimanual research proxy v2', 'physical_robot_replica': False,
                'units': 'meters_radians_seconds', 'forward_axis': '+X',
                'wheel_radius_m': .12, 'wheel_track_m': .56,
                'base_box_m': [.60, .50, .20], 'wheel_outer_width_m': .63,
                'neutral_collision_radius_m': .43, 'recommended_navigation_radius_m': .45,
                'height_range_m': [1.49, 1.568],
                'camera_optical_height_range_at_zero_tilt_m': [.50, 1.50],
                'torso': {'body': 'sensor_lift_link', 'joint': 'torso_lift', 'actuator': 'torso_lift', 'range_m': [0, 1], 'axis': [0, 0, 1], 'neutral_control_m': 1, 'meaning': 'Independent sensor platform elevator; joint name retained for compatibility. Main torso and arm mounts remain fixed.', 'gravity_compensation': 'Ideal gravity compensation enabled on sensor platform/head subtree', 'assumed': True},
                'head': {'pan_body': 'head_pan_link', 'tilt_body': 'head_tilt_link', 'pan_joint_and_actuator': 'head_pan', 'tilt_joint_and_actuator': 'head_tilt', 'pan_range_rad': [-2.96705972839, 2.96705972839], 'tilt_range_rad': [-1.0471975512, 1.2217304764], 'pan_axis': [0, 0, 1], 'tilt_axis': [0, -1, 0], 'positive_pan': 'turn left counterclockwise viewed from above', 'positive_tilt': 'look up', 'neutral_controls_rad': [0, 0], 'pivot_height_at_zero_lift_m': 1.47},
                'camera': {'model': 'ZED 2i wide 2.1mm idealized stereo proxy', 'body': 'head_tilt_link', 'housing_body': 'zed2i_link', 'primary': 'zed_left', 'stereo_pair': ['zed_left', 'zed_right'], 'left_offset_m': [.092, .06, .012], 'right_offset_m': [.092, -.06, .012], 'stereo_baseline_m': .120, 'housing_width_height_depth_m': [.1753, .0303, .0431], 'mass_kg': .229, 'zero_lift_optical_height_m': 1.482, 'optical_forward': '+X', 'optical_image_right': '-Y', 'optical_image_up': '+Z', 'fovy_deg': 70, 'simulated_hfov_at_16_9_deg': 102.44785777799, 'official_maximum_hfov_vfov_deg': [110, 70], 'official_depth_range_m': [.3, 20], 'projection_note': 'Ideal pinhole rendering with 70 degree vertical FOV; horizontal FOV follows viewport aspect. Not calibrated per-device ZED SDK optics, distortion or stereo depth error.', 'official_source': 'https://docs.stereolabs.com/docs/products/cameras/zed/specifications'},
                'base_joints': ['base_x', 'base_y', 'base_yaw'],
                'wheel_velocity_actuators': ['wheel_left', 'wheel_right'],
                'recommended_max_linear_velocity_m_s': .25,
                'arm_initial_qpos_per_arm': neutral,
                'arm_position_actuator_ctrl_per_arm': neutral[:7],
                'arm_mounts_base_xyz_m': {'left': [-.015, .235, 1.28], 'right': [-.015, -.235, 1.28]},
                'arm_mount_orientation_rpy_rad': [math.pi, 0, 0],
                'arm_mount_note': 'Project-designed inverted shoulder mounts allow arms to fold down beside the fixed torso; original ALOHA arm internal kinematics are unchanged.',
                'qpos_order': 'base_x, base_y, base_yaw, suspension_left, wheel_left, suspension_right, wheel_right, left arm 8, right arm 8, torso_lift, head_pan, head_tilt',
                'actuator_order': 'left arm 7, right arm 7, wheel_left, wheel_right, torso_lift, head_pan, head_tilt',
                'neutral_ctrl': ctrl,
                'drive_model': 'dynamic planar guide + friction-driven differential wheels; no direct base actuators',
                'limitation': 'Planar guide suppresses chassis heave/roll/pitch. Wheel suspensions use 10kN/m stiffness with 250N preload each. Chassis, torso, head geometry/masses, joint strokes and mounts are design assumptions. ALOHA arms are preserved open-source components. This is not an official Mobile ALOHA, TIAGo or commercial humanoid replica.'}
    metadata['head'].update({'head_pan_pivot_base_xyz': [.30, 0, .448],
                             'head_pivot_base_xyz': [.335, 0, .488],
                             'pivot_height_at_zero_lift_m': .488,
                             'pan_to_tilt_offset_m': [.035, 0, .04],
                             'pivot_note': 'Base coordinates at torso_lift=0 and head_pan=0. Add measured lift to Z and rotate pan_to_tilt_offset XY by measured pan.'})
    focal_pixels = 720 / (2 * math.tan(math.radians(35)))
    metadata['camera'].update({'camera_center_offset_in_tilt': [.092, 0, .012],
                               'head_pivot_base_xyz': [.335, 0, .488],
                               'zero_lift_optical_height_m': .500,
                               'optical_height_range_zero_tilt_m': [.5, 1.5],
                               'preferred_pan_range_without_looking_into_torso_rad': [-1.5708, 1.5708],
                               'self_occlusion_note': 'At some lift/tilt settings, large rearward pan angles look toward the fixed torso/arms. Mechanical range is not a promise of an unobstructed optical ray; use base rotation or ray-cast visibility to select a view.',
                               'intrinsics_reference_resolution': [1280, 720],
                               'intrinsics_reference_K': [[focal_pixels, 0, 640], [0, focal_pixels, 360], [0, 0, 1]],
                               'intrinsics_for_viewport': 'fy=height/(2*tan(35deg)); fx=fy; cx=width/2; cy=height/2',
                               'simulated_hfov_at_16_9_deg': math.degrees(2*math.atan((1280/720)*math.tan(math.radians(35))))})
    metadata.update(name='InnoStar white enclosed bimanual proxy v3',observation_design=design,
                    camera_optical_height_range_at_zero_tilt_m=design['optical_range_zero_tilt_m'],
                    height_range_m=[1.49+lift_max-1,1.568+lift_max-1],
                    cmf='Satin white chassis, fixed torso enclosure and arm shells; dark tires, lenses and service panel')
    metadata['torso'].update(range_m=[0,lift_max],neutral_control_m=neutral_lift)
    metadata['camera']['optical_height_range_zero_tilt_m']=design['optical_range_zero_tilt_m']
    metadata['thermal']={'camera':'thermal_proxy','kind':'synthetic LWIR radiance proxy',
        'registration':'co-located with zed_left for ideal registered modality comparison',
        'hardware':'separate hypothetical thermal sensor, NOT a ZED feature',
        'temperature_source':'configured synthetic surface temperatures; not core temperature or clinical measurement'}
    (HERE / 'robot_spec.json').write_text(json.dumps(metadata, indent=2) + '\n')


def export_urdf():
    """Export compiled kinematics/visuals to self-contained standard URDF.

    The base is fixed in URDF; navigation systems publish world→base transform.
    MJCF remains authoritative for actuators, equalities, planar guide and contacts.
    """
    import mujoco
    import numpy as np
    from scipy.spatial.transform import Rotation
    model = mujoco.MjModel.from_xml_path(str(HERE / 'mobile_aloha.xml'))
    root = E.Element('robot', name='innostar_lifting_mobile_bimanual_proxy')
    ext = E.SubElement(root, 'mujoco')
    E.SubElement(ext, 'compiler', discardvisual='false', strippath='false', fusestatic='false')
    source_meshes = E.parse(HERE / 'mobile_aloha.xml').getroot().find('asset').findall('mesh')
    mesh_by_name = {(m.get('name') or Path(m.get('file')).stem): m for m in source_meshes}
    def fmt(values):
        return ' '.join(f'{v:.10g}' for v in values)
    def rpy(quat):
        with warnings.catch_warnings():
            warnings.filterwarnings('ignore', message='Gimbal lock detected')
            return fmt(Rotation.from_quat(np.roll(quat, -1)).as_euler('xyz'))
    def origin(element, pos, quat):
        E.SubElement(element, 'origin', xyz=fmt(pos), rpy=rpy(quat))
    names = {i: model.body(i).name.replace('/', '_') for i in range(1, model.nbody)}
    for bid in range(1, model.nbody):
        link = E.SubElement(root, 'link', name=names[bid])
        inertia = E.SubElement(link, 'inertial')
        origin(inertia, model.body_ipos[bid], model.body_iquat[bid])
        E.SubElement(inertia, 'mass', value=str(model.body_mass[bid]))
        diag = model.body_inertia[bid]
        E.SubElement(inertia, 'inertia', ixx=str(diag[0]), iyy=str(diag[1]), izz=str(diag[2]), ixy='0', ixz='0', iyz='0')
        for gid in range(model.body_geomadr[bid], model.body_geomadr[bid] + model.body_geomnum[bid]):
            # Source has duplicate visual and collision meshes. Keep both intentionally.
            tags = ['visual'] if model.geom_contype[gid] == 0 else ['collision']
            if model.geom_group[gid] != 2 and model.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
                tags = ['visual', 'collision']
            for tag in tags:
                geom = E.SubElement(link, tag)
                origin(geom, model.geom_pos[gid], model.geom_quat[gid])
                shape = E.SubElement(geom, 'geometry')
                size = model.geom_size[gid]
                typ = model.geom_type[gid]
                if typ == mujoco.mjtGeom.mjGEOM_MESH:
                    mid = model.geom_dataid[gid]
                    mesh = mesh_by_name[model.mesh(mid).name]
                    # Compiled mesh geoms are shifted to mesh principal axes; undo for original STL.
                    g_rot = Rotation.from_quat(np.roll(model.geom_quat[gid], -1))
                    m_rot = Rotation.from_quat(np.roll(model.mesh_quat[mid], -1))
                    original_rot = g_rot * m_rot.inv()
                    geom.find('origin').set('xyz', fmt(model.geom_pos[gid] - original_rot.apply(model.mesh_pos[mid])))
                    geom.find('origin').set('rpy', rpy(np.roll(original_rot.as_quat(), 1)))
                    E.SubElement(shape, 'mesh', filename='vendor/aloha/assets/' + mesh.get('file'), scale=mesh.get('scale', '1 1 1'))
                elif typ == mujoco.mjtGeom.mjGEOM_BOX:
                    E.SubElement(shape, 'box', size=fmt(size * 2))
                elif typ == mujoco.mjtGeom.mjGEOM_SPHERE:
                    E.SubElement(shape, 'sphere', radius=str(size[0]))
                else:
                    # URDF does not support capsules; use the same axial cylinder.
                    E.SubElement(shape, 'cylinder', radius=str(size[0]), length=str(size[1] * 2))
                if tag == 'visual':
                    material = E.SubElement(geom, 'material', name=f'geom_{gid}')
                    E.SubElement(material, 'color', rgba=fmt(model.geom_rgba[gid]))
        parent = model.body_parentid[bid]
        if not parent:
            continue
        jid = model.body_jntadr[bid]
        moving = model.body_jntnum[bid] > 0
        kind = ('prismatic' if model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_SLIDE else ('revolute' if model.jnt_limited[jid] else 'continuous')) if moving else 'fixed'
        name = model.joint(jid).name.replace('/', '_') if moving else names[bid] + '_fixed'
        joint = E.SubElement(root, 'joint', name=name, type=kind)
        E.SubElement(joint, 'parent', link=names[parent])
        E.SubElement(joint, 'child', link=names[bid])
        origin(joint, model.body_pos[bid], model.body_quat[bid])
        if moving:
            E.SubElement(joint, 'axis', xyz=fmt(model.jnt_axis[jid]))
            E.SubElement(joint, 'limit', lower=str(model.jnt_range[jid, 0]), upper=str(model.jnt_range[jid, 1]), effort='150', velocity='12')
            E.SubElement(joint, 'dynamics', damping=str(model.dof_damping[model.jnt_dofadr[jid]]))
            if name.endswith('right_finger'):
                E.SubElement(joint, 'mimic', joint=name.replace('right_finger', 'left_finger'), multiplier='1', offset='0')
    for side, lateral in [('left', .06), ('right', -.06)]:
        name = 'zed_' + side + '_optical_frame'
        E.SubElement(root, 'link', name=name)
        joint = E.SubElement(root, 'joint', name=name + '_fixed', type='fixed')
        E.SubElement(joint, 'parent', link='head_tilt_link')
        E.SubElement(joint, 'child', link=name)
        E.SubElement(joint, 'origin', xyz=f'.092 {lateral} .012', rpy='-1.57079632679 0 -1.57079632679')
    write_xml(root, HERE / 'mobile_aloha.urdf')


def export_visual_glb():
    """Pose-matched neutral robot asset for Blender; runtime stays articulated MJCF."""
    import mujoco
    import numpy as np
    import trimesh
    model = mujoco.MjModel.from_xml_path(str(HERE / 'mobile_aloha.xml'))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    scene = trimesh.Scene()
    for gid in range(model.ngeom):
        typ = model.geom_type[gid]
        if model.geom_group[gid] == 3:
            continue
        size = model.geom_size[gid]
        if typ == mujoco.mjtGeom.mjGEOM_MESH:
            mid = model.geom_dataid[gid]
            va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
            fa, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
            mesh = trimesh.Trimesh(vertices=model.mesh_vert[va:va+vn], faces=model.mesh_face[fa:fa+fn], process=False)
        elif typ == mujoco.mjtGeom.mjGEOM_BOX:
            mesh = trimesh.creation.box(extents=size*2)
        elif typ == mujoco.mjtGeom.mjGEOM_SPHERE:
            mesh = trimesh.creation.icosphere(subdivisions=2, radius=size[0])
        elif typ == mujoco.mjtGeom.mjGEOM_CAPSULE:
            mesh = trimesh.creation.capsule(radius=size[0], height=size[1]*2, count=[12, 12])
        else:
            mesh = trimesh.creation.cylinder(radius=size[0], height=size[1]*2, sections=32)
        rgba = model.geom_rgba[gid]
        if model.geom_matid[gid] >= 0:
            rgba = model.mat_rgba[model.geom_matid[gid]]
        mesh.visual = trimesh.visual.ColorVisuals(mesh, vertex_colors=np.tile((rgba*255).astype(np.uint8), (len(mesh.vertices), 1)))
        transform = np.eye(4)
        transform[:3, :3] = data.geom_xmat[gid].reshape(3, 3)
        transform[:3, 3] = data.geom_xpos[gid]
        name = model.geom(gid).name or f'{model.body(model.geom_bodyid[gid]).name}_visual_{gid}'
        scene.add_geometry(mesh, node_name=name, geom_name=name, transform=transform)
    # glTF uses +Y up. Blender reverses this conversion on import to its +Z up.
    scene.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2, [1, 0, 0]))
    scene.export(HERE / 'neutral_robot.glb')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, default=DEFAULT_SOURCE)
    args = parser.parse_args()
    if not args.source.exists() and (HERE / 'vendor/aloha').exists():
        args.source = HERE / 'vendor/aloha'
    build(args.source)
    export_urdf()
    export_visual_glb()
    print('Generated mobile_aloha.xml, mobile_aloha.urdf, neutral_robot.glb and include fragments')
