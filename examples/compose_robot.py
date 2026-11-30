"""Compile an external MJCF with either facility; optionally show passive viewer.

Does NOT run autonomous inspection or issue real-robot commands.
"""
import argparse
import sys
from pathlib import Path
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mujoco
from sim.integration import compose_robot, FacilityRuntime
from sim.scenarios import ROOT

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=['monkey', 'dog'], default='monkey')
    parser.add_argument('--robot', type=Path, default=ROOT/'robot/mobile_aloha.xml')
    parser.add_argument('--viewer', action='store_true')
    args = parser.parse_args()
    spec, model, data = compose_robot(args.scenario, args.robot)
    print(f'Composed {args.scenario}: {model.nbody} bodies, {model.nq} qpos, {model.nu} actuators')
    print('External robot names have robot/ prefix. No autonomous controller attached.')
    if args.viewer:
        import mujoco.viewer
        # Viewer example intentionally holds door commands closed; the user's
        # controller must supply measured robot pose before enabling door IPC.
        with mujoco.viewer.launch_passive(model, data) as viewer:
            motion = FacilityRuntime(args.scenario, model, data)
            try:
                while viewer.is_running():
                    started = time.monotonic()
                    motion.motion.update(data, data.time)
                    mujoco.mj_step(model, data)
                    viewer.sync()
                    time.sleep(max(0, model.opt.timestep-(time.monotonic()-started)))
            finally:
                motion.close()

if __name__ == '__main__':
    main()
