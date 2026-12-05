#!/usr/bin/env python3
"""Offline simulation or measured-pose mirror; no CAN, ROS or real control output."""
import argparse
import json
from pathlib import Path
import time

import mujoco
import numpy as np
from telemetry_common import STATE_DIR
from telemetry_pose import feedback_pose

ROOT = Path(__file__).resolve().parents[1]


def apply_pose(model, data, metadata):
    for i, name in enumerate(metadata['active_joints']):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[jid]] = np.clip(data.ctrl[i], *metadata['ranges_rad'][name])
    for item in metadata['mimics']:
        child = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, item['joint'])
        parent = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, item['parent'])
        data.qpos[model.jnt_qposadr[child]] = item['offset'] + item['multiplier'] * data.qpos[model.jnt_qposadr[parent]]
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)


def apply_feedback(model, data, metadata, path):
    try:
        snapshot = json.loads(path.read_text())
    except (OSError, ValueError):
        snapshot = {}
    positions, missing = feedback_pose(snapshot, metadata['active_joints'])
    outside = []
    for i, name in enumerate(metadata['active_joints']):
        if name not in positions:
            continue  # Last pose is retained only as a visibly stale reference.
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        value = positions[name]
        data.qpos[model.jnt_qposadr[jid]] = value
        # Sliders are bounded UI values; measured qpos is never silently clamped.
        data.ctrl[i] = np.clip(value, *metadata['ranges_rad'][name])
    for item in metadata['mimics']:
        child = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, item['joint'])
        parent = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, item['parent'])
        data.qpos[model.jnt_qposadr[child]] = item['offset'] + item['multiplier'] * data.qpos[model.jnt_qposadr[parent]]
    for name, (lo, hi) in metadata['ranges_rad'].items():
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if not lo <= data.qpos[model.jnt_qposadr[jid]] <= hi:
            outside.append(name)
    data.qvel[:] = 0
    data.qacc[:] = 0
    data.qfrc_applied[:] = 0
    data.xfrc_applied[:] = 0
    mujoco.mj_forward(model, data)
    return {'fresh': len(positions), 'missing': missing, 'outside_model_range': outside,
            'sequence': snapshot.get('sequence'), 'real_control_available': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=('arms', 'o6_right', 'o6_left'), default='arms')
    parser.add_argument('--headless', action='store_true', help='Offline model and dynamics validation, no window')
    parser.add_argument('--screenshot', type=Path)
    parser.add_argument('--mirror', action='store_true', help='Display measured feedback from local telemetry')
    parser.add_argument('--feedback-file', type=Path, default=STATE_DIR / 'upper_body.json')
    args = parser.parse_args()
    folder = ROOT / 'simulation/generated' / args.model
    meta = json.loads((folder / 'metadata.json').read_text())
    model = mujoco.MjModel.from_xml_path(str(folder / 'model.xml'))
    data = mujoco.MjData(model)
    for i, name in enumerate(meta['active_joints']):
        data.ctrl[i] = np.clip(0, *meta['ranges_rad'][name])
    apply_pose(model, data, meta)
    print('NO REAL CONTROL: offline sliders or measured-state mirror only.', flush=True)
    print('M: mirror/offline. P: offline pose/dynamics. G: offline gravity. R: offline reset.', flush=True)
    if args.headless and args.mirror:
        status = apply_feedback(model, data, meta, args.feedback_file)
        print(json.dumps(status), flush=True)
        if status['missing']:
            raise SystemExit('Missing or stale feedback; not a live mirror')
        return
    if args.headless:
        for fraction in (0.0, 0.25, 0.5, 1.0):
            for i, name in enumerate(meta['active_joints']):
                lo, hi = meta['ranges_rad'][name]
                data.ctrl[i] = lo + (hi-lo)*fraction
            apply_pose(model, data, meta)
            assert np.isfinite(data.qpos).all()
            for name, (lo, hi) in meta['ranges_rad'].items():
                jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                value = data.qpos[model.jnt_qposadr[jid]]
                assert lo-1e-8 <= value <= hi+1e-8, (name, value, lo, hi)
        mujoco.mj_resetData(model, data)
        data.ctrl[:] = np.clip(0, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])
        apply_pose(model, data, meta)
        for _ in range(500):
            mujoco.mj_step(model, data)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        assert max(abs(data.qvel), default=0) < 100, 'Unstable dynamics'
        print('PASS: pose limits, mimic coupling and 1 s zero-gravity simulation', flush=True)
        if args.screenshot:
            import struct
            import zlib
            model.vis.global_.offwidth = 800
            model.vis.global_.offheight = 600
            renderer = mujoco.Renderer(model, height=600, width=800)
            camera = mujoco.MjvCamera()
            mujoco.mjv_defaultFreeCamera(model, camera)
            renderer.update_scene(data, camera=camera)
            pixels = renderer.render()
            def chunk(kind, value):
                return struct.pack('!I', len(value)) + kind + value + struct.pack('!I', zlib.crc32(kind+value))
            raw = b''.join(b'\0'+row.tobytes() for row in pixels)
            png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR',struct.pack('!2I5B',800,600,8,2,0,0,0)) + chunk(b'IDAT',zlib.compress(raw)) + chunk(b'IEND',b'')
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            args.screenshot.write_bytes(png)
            renderer.close()
        return
    from mujoco import viewer as mj_viewer
    mode = {'physics': False, 'reset': False, 'toggle_gravity': False,
            'mirror': args.mirror, 'toggle_mirror': False}
    def keypress(key):
        if key == ord('M'):
            mode['toggle_mirror'] = True
        elif key == ord('P') and not mode['mirror']:
            mode['physics'] = not mode['physics']
            print('Mode:', 'dynamics' if mode['physics'] else 'pose', flush=True)
        elif key == ord('G') and not mode['mirror']:
            mode['toggle_gravity'] = True
        elif key == ord('R') and not mode['mirror']:
            mode['reset'] = True
    with mj_viewer.launch_passive(model, data, key_callback=keypress,
                                 show_left_ui=True, show_right_ui=True) as viewer:
        colors = model.geom_rgba.copy()
        while viewer.is_running():
            start = time.monotonic()
            with viewer.lock():
                if mode['toggle_mirror']:
                    mode['mirror'] = not mode['mirror']
                    mode['physics'] = mode['reset'] = mode['toggle_gravity'] = False
                    mode['toggle_mirror'] = False
                    data.qvel[:] = 0
                    print('Mode:', 'measured mirror' if mode['mirror'] else 'offline', flush=True)
                if mode['reset']:
                    mujoco.mj_resetData(model, data)
                    data.ctrl[:] = np.clip(0, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])
                    mode['physics'] = mode['reset'] = False
                if mode['toggle_gravity']:
                    model.opt.gravity[2] = 0 if model.opt.gravity[2] else -9.81
                    mode['toggle_gravity'] = False
                    print('Gravity:', model.opt.gravity, flush=True)
                if mode['mirror']:
                    status = apply_feedback(model, data, meta, args.feedback_file)
                    model.geom_rgba[:] = colors
                    if status['missing']:
                        model.geom_rgba[:, :3] = [0.55, 0.38, 0.15]
                    label = ('STALE / MISSING - held reference pose' if status['missing'] else
                             'LIVE ENCODER MIRROR - read only')
                    detail = (f"Fresh joints: {status['fresh']}/{len(meta['active_joints'])}\n"
                              f"Outside model limits: {len(status['outside_model_range'])}\n"
                              'Signs / zeros / O6 scaling need physical validation\n'
                              'Real control: unavailable\nM: switch to offline simulation')
                elif mode['physics']:
                    model.geom_rgba[:] = colors
                    for _ in range(5):
                        mujoco.mj_step(model, data)
                    label, detail = 'OFFLINE DYNAMICS', 'Real control: unavailable\nM: measured mirror'
                else:
                    model.geom_rgba[:] = colors
                    apply_pose(model, data, meta)
                    label, detail = 'OFFLINE POSE', 'Sliders affect simulation only\nM: measured mirror'
            viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, label, detail))
            viewer.sync()
            time.sleep(max(0, 0.01-(time.monotonic()-start)))


if __name__ == '__main__':
    main()
