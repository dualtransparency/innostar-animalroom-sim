"""Small physics integration check; writes evidence used for handoff."""
import json
from pathlib import Path
import xml.etree.ElementTree as E
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
root = E.parse(HERE / 'mobile_aloha.xml').getroot()
root.find('compiler').set('meshdir', str(HERE / 'vendor/aloha/assets'))
E.SubElement(root.find('worldbody'), 'geom', name='test_ground', type='plane', size='20 20 .1')
model = mujoco.MjModel.from_xml_string(E.tostring(root, encoding='unicode'))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, 0)

def step(seconds):
    for _ in range(round(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)

step(1)
start = data.qpos[:3].copy()
data.ctrl[model.actuator('wheel_left').id] = 2
data.ctrl[model.actuator('wheel_right').id] = 2
step(3)
translation = data.qpos[:3] - start
start = data.qpos[:3].copy()
data.ctrl[model.actuator('wheel_left').id] = -1
data.ctrl[model.actuator('wheel_right').id] = 1
step(2)
rotation = data.qpos[:3] - start
data.ctrl[model.actuator('wheel_left').id] = 0
data.ctrl[model.actuator('wheel_right').id] = 0
optical_height_results = []
lift_max=float(model.joint('torso_lift').range[1])
for lift in [0, lift_max, lift_max/2]:
    for name, target in [('torso_lift', lift), ('head_pan', 0), ('head_tilt', 0)]:
        data.ctrl[model.actuator(name).id] = target
    step(3)
    actual_height = float(data.cam_xpos[model.camera('zed_left').id, 2])
    assert abs(actual_height - (.5 + lift)) < .001, (lift, actual_height)
    optical_height_results.append({'lift_command_m': lift, 'left_optical_height_m': actual_height})
head_results = []
for pan, tilt in [(2.9, 1.20), (-2.9, -1.04), (0, 0)]:
    data.ctrl[model.actuator('head_pan').id] = pan
    data.ctrl[model.actuator('head_tilt').id] = tilt
    step(3)
    actual = [float(data.joint(name).qpos[0]) for name in ['head_pan', 'head_tilt']]
    assert np.max(np.abs(np.array(actual)-[pan, tilt])) < .015, actual
    baseline = np.linalg.norm(data.cam_xpos[model.camera('zed_left').id] - data.cam_xpos[model.camera('zed_right').id])
    assert abs(baseline - .12) < 1e-6
    head_results.append({'target_pan_tilt_rad': [pan, tilt], 'measured_pan_tilt_rad': actual, 'measured_baseline_m': float(baseline)})
# Forward-kinematics clearance check; dynamic tests above never teleport the robot.
clearance_data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, clearance_data, 0)
clearance_cases = 0
for lift in [0, lift_max/2, lift_max]:
    for pan in [-2.967, -2.3, -1.57, 0, 1.57, 2.3, 2.967]:
        for tilt in [-1.047, 0, 1.221]:
            for name, target in [('torso_lift', lift), ('head_pan', pan), ('head_tilt', tilt)]:
                clearance_data.joint(name).qpos[0] = target
            mujoco.mj_forward(model, clearance_data)
            overlaps = [(model.geom(c.geom1).name, model.geom(c.geom2).name, float(c.dist))
                        for c in clearance_data.contact
                        if model.geom(c.geom1).name != 'test_ground' and model.geom(c.geom2).name != 'test_ground' and c.dist < -.0001]
            assert not overlaps, (lift, pan, tilt, overlaps)
            clearance_cases += 1
urdf = mujoco.MjModel.from_xml_path(str(HERE / 'mobile_aloha.urdf'))
report = {'mujoco_version': mujoco.__version__, 'mjcf_nq': model.nq, 'mjcf_nu': model.nu,
          'urdf_load_passed': True, 'urdf_nq': urdf.nq,
          'forward_command_rad_s': [2, 2], 'forward_duration_s': 3,
          'forward_displacement_m': translation[:2].tolist(),
          'forward_ideal_distance_m': .72,
          'turn_command_rad_s': [-1, 1], 'turn_duration_s': 2,
          'turn_angle_rad': float(rotation[2]),
          'camera_height_dynamic_tests': optical_height_results,
          'head_dynamic_tests': head_results,
          'self_collision_clearance_configurations': clearance_cases,
          'self_collision_clearance_passed': True,
          'solver_warning_counts': data.warning.number.tolist(),
          'finite_state': bool(np.isfinite(data.qpos).all()),
          'base_actuators_present': False}
assert .60 < translation[0] < .80, report
assert .60 < rotation[2] < .95, report
assert np.isfinite(data.qpos).all() and not data.warning.number.any(), report
report['passed'] = True
output = HERE.parent / 'artifacts'
output.mkdir(exist_ok=True)
(output / 'robot-validation.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
