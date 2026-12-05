"""Local deterministic gaze allocation: camera joints first, base yaw if needed."""
import math
import numpy as np
from .agents import wrap

def rz(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1.]])

def tilt_rotation(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,0,-s],[0,1,0],[s,0,c]])

def camera_self_occluded(model,data,camera_id,robot_geoms,ray_group):
    """Simple centre-ray self visibility; do not hit the optical lens itself."""
    import mujoco
    hit=np.array([-1],dtype=np.int32)
    direction=-data.cam_xmat[camera_id].reshape(3,3)[:,2]
    distance=mujoco.mj_ray(model,data,data.cam_xpos[camera_id],direction,ray_group,
                           1,int(model.cam_bodyid[camera_id]),hit)
    return bool(hit[0] in robot_geoms and 1e-5<distance<1.2)

class GazeAgent:
    def __init__(self,spec):
        self.spec=spec
        self.lift_range=spec['torso']['range_m']
        self.pan_range=spec['head']['pan_range_rad']
        self.tilt_range=spec['head']['tilt_range_rad']
        self.pivot=np.array(spec['head']['head_pan_pivot_base_xyz'],float)
        self.pan_to_tilt=np.array(spec['head']['pan_to_tilt_offset_m'],float)
        self.offset=np.array(spec['camera']['left_offset_m'],float)
        self.zero_height=spec['camera']['zero_lift_optical_height_m']

    def command(self,pose,target,joints,self_occluded=False):
        # Global target -> estimated base frame. Only known extrinsics and joint
        # measurements are needed; MuJoCo world truth is not a controller input.
        goal=rz(-pose.yaw)@(np.array(target,float)-np.array([pose.x,pose.y,0]))
        lift=float(np.clip(goal[2]-self.zero_height,*self.lift_range))
        pivot=self.pivot+np.array([0,0,lift])
        delta=goal-pivot
        pan=math.atan2(delta[1],delta[0]);tilt=math.atan2(delta[2],np.linalg.norm(delta[:2]))
        for _ in range(5):
            camera=pivot+rz(pan)@(self.pan_to_tilt+tilt_rotation(tilt)@self.offset)
            delta=goal-camera
            pan=math.atan2(delta[1],delta[0]);tilt=math.atan2(delta[2],np.linalg.norm(delta[:2]))
        lower,upper=self.pan_range
        margin=.07
        feasible=lower+margin<=pan<=upper-margin
        # Sensor-reported self occlusion can request a small chassis correction.
        # Keep a side-looking target instead of forcing the entire base to face it.
        omega=0.
        if not feasible or self_occluded:
            safe=0. if self_occluded else math.copysign(min(abs(pan),math.radians(80)),pan)
            omega=float(np.clip(1.4*wrap(pan-safe),-.5,.5))
        commands={'torso_lift':lift,'head_pan':float(np.clip(pan,lower,upper)),
                  'head_tilt':float(np.clip(tilt,*self.tilt_range))}
        tilt_ok=self.tilt_range[0]+.015<tilt<self.tilt_range[1]-.015
        settled=(abs(joints['torso_lift']-commands['torso_lift'])<.015 and
                 abs(wrap(joints['head_pan']-commands['head_pan']))<.035 and
                 abs(joints['head_tilt']-commands['head_tilt'])<.035)
        return commands,omega,feasible and tilt_ok and settled and not self_occluded

class DwellTimer:
    """Only uninterrupted, aligned automatic observation counts as dwell time."""
    def __init__(self,seconds=30.):self.seconds=seconds;self.start=None
    def reset(self):self.start=None
    def update(self,now,ready):
        if not ready:self.start=None
        elif self.start is None:self.start=float(now)
        elapsed=0. if self.start is None else max(0.,float(now)-self.start)
        return elapsed,elapsed+1e-8>=self.seconds

class LiftMotionProfile:
    """Acceleration-limited ramp with constant-speed cruise; all units SI."""
    def __init__(self,position,speed=.12,acceleration=.4):
        self.position=float(position);self.velocity=0.;self.speed=speed;self.acceleration=acceleration
    def step(self,target,dt):
        error=float(target)-self.position
        # Reserve one discrete integration interval of braking distance.
        # sqrt(2*a*d) alone brakes one step late and requires a final speed snap.
        reserve=self.acceleration*dt
        braking_speed=max(0.,math.sqrt(reserve*reserve+2*self.acceleration*abs(error))-reserve)
        desired=math.copysign(min(self.speed,braking_speed),error)
        self.velocity+=float(np.clip(desired-self.velocity,-self.acceleration*dt,self.acceleration*dt))
        step=self.velocity*dt
        if abs(step)>=abs(error) and step*error>=0:
            self.position=float(target);self.velocity=0.
        else:self.position+=step
        return self.position
