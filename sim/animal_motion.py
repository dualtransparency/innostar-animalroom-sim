"""Seeded continuous rigid 6D animal poses, no animation keys or limb joints.

Kinematic visual motion is deliberately not a biomechanics/locomotion model.
All transformed local bounding-box corners remain inside the compartment.
"""
import numpy as np
from scipy.spatial.transform import Rotation

def smoothstep5(s):
    s=np.clip(s,0.,1.)
    return s*s*s*(10+s*(-15+6*s))

def slerp(a,b,t):
    dot=np.sum(a*b,axis=-1,keepdims=True)
    b=np.where(dot<0,-b,b);dot=np.abs(dot).clip(0,1)
    theta=np.arccos(dot);den=np.sin(theta)
    linear=(1-t)*a+t*b
    curved=(np.sin((1-t)*theta)*a+np.sin(t*theta)*b)/np.maximum(den,1e-12)
    q=np.where(dot>.9995,linear,curved)
    return q/np.linalg.norm(q,axis=-1,keepdims=True)

class AnimalMotion:
    def __init__(self,model,scene,seed=20260923,enabled=True):
        self.items=scene.get('animal_instances',[]);self.n=len(self.items);self.enabled=enabled
        self.rng=np.random.default_rng(seed);self.seed=seed;self.last_time=0.
        self.start=np.zeros(self.n);self.duration=self.rng.uniform(4.,8.,self.n)
        self.lo=np.array([a['compartment_bounds'][0] for a in self.items]).reshape(-1,3)
        self.hi=np.array([a['compartment_bounds'][1] for a in self.items]).reshape(-1,3)
        signs=np.array([[i,j,k] for i in [0,1] for j in [0,1] for k in [0,1]])
        self.corners=np.array([np.array(a['local_bounds'][0])+signs*(np.array(a['local_bounds'][1])-a['local_bounds'][0]) for a in self.items]).reshape(-1,8,3)
        self.u0,self.q0=self._goals(self.n);self.u1,self.q1=self._goals(self.n)
        self.mocap_ids=None if model is None else np.array([model.body(a['id']).mocapid[0] for a in self.items],int)
        if self.mocap_ids is not None and np.any(self.mocap_ids<0):raise ValueError('Animals must be mocap rigid bodies')
        self.positions,self.quaternions=self.sample(0.)

    def _goals(self,n):
        u=self.rng.uniform(-1.,1.,(n,3))
        angles=self.rng.uniform([-6,-6,-165],[6,6,165],(n,3))
        q=Rotation.from_euler('xyz',angles,degrees=True).as_quat() if n else np.empty((0,4))
        return u,q

    def sample(self,now):
        if not self.n:return np.empty((0,3)),np.empty((0,4))
        now=float(now) if self.enabled else 0.
        if now<self.last_time-1e-9:raise ValueError('Motion clock must be monotonic; create a new instance to reset')
        # Handle skipped frames without changing seeded waypoint generation.
        while np.any(now>=self.start+self.duration):
            due=np.where(now>=self.start+self.duration)[0]
            self.start[due]+=self.duration[due]
            self.u0[due]=self.u1[due];self.q0[due]=self.q1[due]
            self.u1[due],self.q1[due]=self._goals(len(due));self.duration[due]=self.rng.uniform(4.,8.,len(due))
        s=smoothstep5((now-self.start)/self.duration)[:,None]
        u=self.u0+(self.u1-self.u0)*s;q=slerp(self.q0,self.q1,s)
        rotation=Rotation.from_quat(q).as_matrix()
        corners=np.einsum('nij,nkj->nki',rotation,self.corners)
        low=self.lo+.008-corners.min(axis=1);high=self.hi-.008-corners.max(axis=1)
        if np.any(high<low):raise ValueError('Animal rotated envelope exceeds compartment')
        p=low+(u+1)*.5*(high-low)
        # Keep feet close to the deck, with only 0–12 mm procedural bobbing.
        p[:,2]=low[:,2]+.012*(u[:,2]+1)*.5
        self.last_time=now;self.positions=p;self.quaternions=np.roll(q,1,axis=1)
        return self.positions.copy(),self.quaternions.copy()

    def update(self,data,now):
        p,q=self.sample(now)
        if self.mocap_ids is not None:
            data.mocap_pos[self.mocap_ids]=p;data.mocap_quat[self.mocap_ids]=q

    def records(self):
        return [dict(animal_id=a['id'],compartment_id=a['compartment_id'],
                     position_m=p.tolist(),quaternion_wxyz=q.tolist(),source='procedural_simulation_ground_truth')
                for a,p,q in zip(self.items,self.positions,self.quaternions)]
