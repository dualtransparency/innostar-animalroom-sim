#!/usr/bin/env python3
"""Compare imported URDF forward kinematics with MuJoCo, one model per process."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'URDF/mobile_robot_original'
FILES = ('urdf/mobile_robot_original.urdf', 'mujoco/mobile_robot_original.xml',
         'mujoco/scene.xml', 'mujoco/scene_floating.xml')


def check_one(filename):
    import resource
    # The real controller shares this host. Bound each offline compiler process.
    resource.setrlimit(resource.RLIMIT_AS, (4 * 1024**3, 4 * 1024**3))
    resource.setrlimit(resource.RLIMIT_CPU, (45, 50))
    import mujoco
    import numpy as np
    sys.path.insert(0, str(PACKAGE / 'scripts'))
    from kinematics import forward_kinematics
    from pose_mapping import PoseMapper
    assert mujoco.__version__ == '3.16.0', 'Use the separate whole-robot environment'
    model = mujoco.MjModel.from_xml_path(str(PACKAGE / filename))
    data = mujoco.MjData(model)
    floating = filename.endswith('scene_floating.xml')
    assert model.nq == (52 if floating else 45) and model.neq == 10 and model.nu == 0
    mapper = PoseMapper(model, allow_uncalibrated=True)
    rng = np.random.default_rng(42)
    max_position_error = max_rotation_error = 0.
    for trial in range(13):
        q = {}
        for i in range(model.njnt):
            name = model.joint(i).name
            if name == 'floating_base_joint':
                continue
            lo, hi = model.jnt_range[i] if model.jnt_limited[i] else (-.5, .5)
            q[name] = 0. if trial == 0 else float(rng.uniform(max(lo, -.6), min(hi, .6)))
        for item in mapper.mimics:
            q[item['joint']] = item['multiplier'] * q[item['source']] + item['offset']
        for name, value in q.items():
            data.qpos[mapper.index[name]] = value
        mujoco.mj_forward(model, data)
        fk = forward_kinematics(PACKAGE / 'urdf/mobile_robot_original.urdf', q)
        for name, transform in fk.items():
            body = data.body(name)
            max_position_error = max(max_position_error, float(np.max(np.abs(transform[:3, 3] - body.xpos))))
            max_rotation_error = max(max_rotation_error, float(np.max(np.abs(transform[:3, :3] - body.xmat.reshape(3, 3)))))
    assert max_position_error < 2e-8 and max_rotation_error < 2e-8
    if floating:
        mapper.apply(data, {'name': [], 'position': [], 'base_pose': {
            'xyz': [1., 2., .02], 'quaternion_wxyz': [0., 0., 0., 2.]}})
        assert np.allclose(data.body('base_link').xpos, [1., 2., .02])
    print(json.dumps({'model': filename, 'passed': True, 'poses': 13, 'links': len(fk),
                      'max_position_error_m': max_position_error,
                      'max_rotation_matrix_error': max_rotation_error,
                      'peak_memory_MiB': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-one', choices=FILES)
    parser.add_argument('--report', type=Path, default=ROOT / 'log/whole_robot_mapping_20261016/model_validation.json')
    args = parser.parse_args()
    if args.check_one:
        check_one(args.check_one)
        return
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTHONNOUSERSITE='1')
    env.pop('PYTHONPATH', None)
    reports = []
    for filename in FILES:
        result = subprocess.run([sys.executable, __file__, '--check-one', filename],
                                capture_output=True, text=True, timeout=60, env=env)
        if result.returncode:
            raise RuntimeError(f'{filename}: {result.stderr or result.stdout}')
        item = json.loads(result.stdout)
        reports.append(item)
        print(f"PASS {filename}: 13 poses, {item['links']} links", flush=True)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps({'passed': True, 'models': reports,
        'scope': 'Internal model consistency only; not physical calibration or dynamics validation',
        'hardware_commands_sent': False}, indent=2) + '\n')


if __name__ == '__main__':
    main()
