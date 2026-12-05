#!/usr/bin/env python3
"""Offline whole-robot snapshot preview. Reads files; has no robot command path."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

from whole_robot_mapping import prepare_sample

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'URDF/mobile_robot_original'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot', type=Path, required=True)
    parser.add_argument('--mapping', type=Path, default=ROOT / 'simulation/config/whole_robot_mapping.json')
    parser.add_argument('--preview-candidates', action='store_true',
                        help='Show explicitly uncalibrated sign/zero hypotheses; never enables real control')
    parser.add_argument('--report', type=Path)
    parser.add_argument('--screenshot', type=Path)
    parser.add_argument('--view', action='store_true', help='Open a static recorded-pose viewer')
    args = parser.parse_args()
    config = json.loads(args.mapping.read_text())
    snapshot = json.loads(args.snapshot.read_text())
    urdf = ROOT / config['model_urdf']
    if hashlib.sha256(urdf.read_bytes()).hexdigest() != config['model_sha256']:
        raise SystemExit('Model changed: review mapping against the new URDF before previewing')
    if hashlib.sha256((ROOT / config['model_scene']).read_bytes()).hexdigest() != config['scene_sha256']:
        raise SystemExit('MuJoCo scene changed: review mapping before previewing')
    sample, report = prepare_sample(config, snapshot, args.preview_candidates)
    if args.screenshot and not args.view:
        os.environ.setdefault('MUJOCO_GL', 'egl')
    import mujoco
    import numpy as np
    if mujoco.__version__ != '3.16.0':
        raise SystemExit('Use .venv-whole-robot/bin/python (MuJoCo 3.16.0); old environment is not compatible')
    sys.path.insert(0, str(PACKAGE / 'scripts'))
    from pose_mapping import PoseMapper
    model = mujoco.MjModel.from_xml_path(str(ROOT / config['model_scene']))
    if model.nu != 0:
        raise SystemExit('This viewer expects the supplied kinematic model without actuators')
    data = mujoco.MjData(model)
    mapper = PoseMapper(model, args.mapping, allow_uncalibrated=args.preview_candidates)
    mapper.apply(data, sample)
    # Independent adapter conversion must agree with the supplied model mapper.
    for name, item in report['mapped'].items():
        assert abs(data.qpos[mapper.index[name]] - item['model_position']) < 1e-12, name
    report['mujoco_version'] = mujoco.__version__
    report['model_joint_count'] = model.njnt
    report['mimic_joint_count'] = len(mapper.mimics)
    report['known_conflicts'] = config['known_conflicts']
    report['outside_model_ranges'] = []
    report['model_positions'] = {}
    for i in range(model.njnt):
        name = model.joint(i).name
        value = float(data.qpos[model.jnt_qposadr[i]])
        report['model_positions'][name] = value
        if model.jnt_limited[i] and not model.jnt_range[i, 0] - 1e-9 <= value <= model.jnt_range[i, 1] + 1e-9:
            report['outside_model_ranges'].append(name)
    assert np.isfinite(data.qpos).all()
    report['snapshot_path'] = str(args.snapshot.resolve())
    report['snapshot_host_timestamp_ns'] = snapshot.get('captured_host_timestamp_ns')
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    label = 'RECORDED SNAPSHOT - UNCALIBRATED PREVIEW'
    detail = (f"Mapped: {report['mapped_count']}/35 | Held at CAD reference: {report['withheld_count']}\n"
              'Base world pose unavailable; lift and wheel phase uncalibrated\n'
              'No robot control output')
    if args.screenshot:
        from PIL import Image, ImageDraw, ImageFont
        with mujoco.Renderer(model, height=800, width=1100) as renderer:
            camera = mujoco.MjvCamera()
            camera.lookat[:] = [0, 0, .9]
            camera.distance, camera.azimuth, camera.elevation = 2.8, 135, -12
            option = mujoco.MjvOption()
            option.geomgroup[3] = 0
            renderer.update_scene(data, camera=camera, scene_option=option)
            frame = Image.fromarray(renderer.render())
        annotated = Image.new('RGB', (frame.width, frame.height + 110), (25, 28, 32))
        annotated.paste(frame, (0, 110))
        draw = ImageDraw.Draw(annotated)
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 16)
        draw.text((12, 10), label + '\n' + detail, font=font,
                  fill=(255, 215, 150), spacing=7)
        args.screenshot.parent.mkdir(parents=True, exist_ok=True)
        annotated.save(args.screenshot)
    if args.view:
        from mujoco import viewer as mj_viewer
        with mj_viewer.launch_passive(model, data) as viewer:
            viewer.cam.lookat[:] = [0, 0, .9]
            viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.8, 135, -12
            viewer.opt.geomgroup[3] = 0
            viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, label, detail))
            while viewer.is_running():
                viewer.sync()
                time.sleep(.04)
    print(json.dumps({key: report[key] for key in ('mapped_count', 'withheld_count',
                      'outside_model_ranges', 'physical_calibration_complete',
                      'hardware_control_available')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
