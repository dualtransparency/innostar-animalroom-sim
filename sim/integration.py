"""Robot/environment composition, not an automatic robot-controller adapter.

Facility names stay unprefixed; all attached robot names get `robot/`.
Coordinates: metres, radians, right-handed Z-up; quaternion order wxyz.
"""
from pathlib import Path
import math
import mujoco
from .scenarios import get_scenario
from .animal_motion import AnimalMotion
from .doors import DoorSystem

def compose_robot(scenario_name, robot_mjcf, *, position=None, yaw=None, prefix='robot/'):
    scenario = get_scenario(scenario_name)
    if not prefix:
        raise ValueError('A nonempty robot prefix prevents name collisions')
    path = Path(robot_mjcf).expanduser().resolve(strict=True)
    environment = mujoco.MjSpec.from_file(str(scenario.environment))
    robot = mujoco.MjSpec.from_file(str(path))
    spawn = scenario.scene['robot_spawn']
    position = list(position) if position is not None else [spawn[0], spawn[1], 0.]
    yaw = float(spawn[2] if yaw is None else yaw)
    frame = environment.worldbody.add_frame(pos=position, quat=[math.cos(yaw/2), 0, 0, math.sin(yaw/2)])
    environment.attach(robot, frame=frame, prefix=prefix)
    # Compile now so missing meshes, unsupported references, etc. fail here.
    model = environment.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return environment, model, data

class FacilityRuntime:
    """Update dynamic animals and doors in an externally controlled model.

    The caller owns mj_step and passes its actual robot pose (sim.agents.Pose).
    Use a context manager to close the local simulated door IPC sockets.
    """
    def __init__(self, scenario_name, model, data, seed=20260923):
        self.scene = get_scenario(scenario_name).scene
        self.motion = AnimalMotion(model, self.scene, seed=seed)
        self.doors = DoorSystem(model, data, self.scene)
        self.data = data

    def update(self, robot_pose, dt):
        self.motion.update(self.data, self.data.time)
        self.doors.step(dt, robot_pose)

    def close(self):
        self.doors.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
