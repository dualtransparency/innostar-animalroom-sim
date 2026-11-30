"""Check both packaged scenarios without relying on the original workstation."""
import argparse
import json
import os
import platform
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--render', action='store_true', help='Also test the selected OpenGL backend')
    args = parser.parse_args()
    os.environ.setdefault('MUJOCO_GL', 'egl')
    import mujoco
    import numpy as np
    from .scenarios import get_scenario
    report = dict(python=platform.python_version(), mujoco=mujoco.__version__, platform=platform.platform(),
                  gl_backend=os.environ.get('MUJOCO_GL'), scenarios={})
    for name in ['monkey', 'dog']:
        scenario = get_scenario(name)
        for path in [scenario.model, scenario.environment]:
            root = ET.parse(path).getroot()
            for item in root.iter():
                if item.get('file') and Path(item.get('file')).is_absolute():
                    raise ValueError(f'Nonportable resource reference in {path}: {item.tag}')
            model = mujoco.MjModel.from_xml_path(str(path))
            if path == scenario.model:
                data = mujoco.MjData(model)
                if model.nkey:
                    mujoco.mj_resetDataKeyframe(model, data, 0)
                mujoco.mj_forward(model, data)
                if args.render:
                    with mujoco.Renderer(model, height=90, width=160, max_geom=model.ngeom+1000) as renderer:
                        renderer.update_scene(data, camera='zed_left')
                        rgb = renderer.render().copy()
                        renderer.enable_depth_rendering()
                        depth = renderer.render().copy()
                    assert rgb.shape == (90,160,3) and np.isfinite(depth).all()
                    assert float(rgb.std()) > 0, 'Blank RGB image'
        scene = scenario.scene
        report['scenarios'][name] = dict(targets=len(scene['inspection_targets']), animals=len(scene['animal_instances']),
                                       doors=len(scene['doors']), full_model='ok', environment_model='ok',
                                       rgb_depth='ok' if args.render else 'not requested')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0

if __name__ == '__main__':
    sys.exit(main())
