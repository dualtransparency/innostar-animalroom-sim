"""Versioned JSON over local socket-pair IPC, hinged-door feedback and portals.

This is a simulated door device, NOT a real PLC/MQTT/Modbus integration. Only
the device changes its actuator goal. The navigator must wait for measured
open/closed feedback. The static navigation map reserves the fully open leaf.
"""
from __future__ import annotations
import json
import math
import socket
import numpy as np
from .agents import NavigationAgent


class DoorFault(RuntimeError):
    pass


def door_frame(spec):
    """Columns are inward normal and doorway tangent; legacy doors face +X."""
    yaw=float(spec.get('inward_yaw_rad',0.))
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


class DoorSystem:
    protocol = 'innostar-door-v1'

    def __init__(self, model, data, scene):
        self.model, self.data = model, data
        self.specs = {d['id']: d for d in scene.get('doors', [])}
        self.goals = {did: 0. for did in self.specs}
        self.setpoints = self.goals.copy()
        self.events, self.cache = [], {}
        self.sequence = 0
        self.client, self.device = socket.socketpair()
        self.client.settimeout(.25); self.device.settimeout(.25)

    def close(self):
        self.client.close(); self.device.close()

    def event(self, kind, did, **extra):
        self.events.append(dict(time_s=float(self.data.time),event=kind,door_id=did,**extra))

    def clear(self, did, pose):
        """Conservative swept AABB plus 0.60 m robot/localization allowance."""
        spec=self.specs[did]
        x,y=(np.asarray([pose.x,pose.y])-spec['center'])@door_frame(spec)
        return not (-.60 <= x <= 2.00 and -1.225 <= y <= 1.225)

    def status(self, did):
        d=self.specs[did];q=float(self.data.joint(d['joint']).qpos[0])
        v=float(self.data.joint(d['joint']).qvel[0])
        settled=abs(v)<.03
        state=('OPEN' if q>=math.radians(88) and settled else
               'CLOSED' if abs(q)<math.radians(1) and settled else
               'OPENING' if self.goals[did]>0 else 'CLOSING')
        return dict(door_id=did,state=state,angle_rad=q,velocity_rad_s=v)

    def handle(self, message, pose):
        if message.get('protocol')!=self.protocol:
            return dict(ok=False,error='PROTOCOL_VERSION')
        did=message.get('door_id');action=message.get('action');seq=message.get('sequence')
        if did not in self.specs or action not in ('OPEN','CLOSE','STATUS') or not isinstance(seq,int):
            return dict(ok=False,error='INVALID_COMMAND')
        canonical=json.dumps(message,sort_keys=True)
        if seq in self.cache:
            old,response=self.cache[seq]
            return response if old==canonical else dict(ok=False,error='SEQUENCE_CONFLICT')
        if action!='STATUS' and not self.clear(did,pose):
            response=dict(ok=False,error='SWEPT_ZONE_OCCUPIED',sequence=seq,door_id=did)
        else:
            if action!='STATUS':
                self.goals[did]=self.specs[did]['open_angle_rad'] if action=='OPEN' else 0.
            response=dict(ok=True,ack='ACCEPTED' if action!='STATUS' else 'STATUS',sequence=seq,**self.status(did))
        self.cache[seq]=(canonical,response)
        if action!='STATUS':self.event('protocol_command',did,request=message,response=response)
        return response

    def request(self, did, action, pose):
        self.sequence+=1
        message=dict(protocol=self.protocol,sequence=self.sequence,door_id=did,action=action)
        try:
            # Actual local IPC byte transport; deliberately no listening network
            # port, remote credentials, or assumed physical device adapter.
            self.client.sendall(json.dumps(message).encode()+b'\n')
            request=json.loads(self._receive(self.device))
            response=self.handle(request,pose)
            self.device.sendall(json.dumps(response).encode()+b'\n')
            reply=json.loads(self._receive(self.client))
        except (OSError,ValueError) as exc:
            raise DoorFault(f'Door IPC timeout/invalid message: {exc}') from exc
        if not reply.get('ok') or reply.get('sequence')!=self.sequence:
            raise DoorFault(f'{did}: {reply}')
        return reply

    @staticmethod
    def _receive(channel):
        packet=bytearray()
        while not packet.endswith(b'\n'):
            chunk=channel.recv(4096)
            if not chunk:raise DoorFault('Door IPC disconnected')
            packet.extend(chunk)
            if len(packet)>8192:raise DoorFault('Oversized door frame')
        return packet.decode()

    def step(self, dt, pose):
        for did,d in self.specs.items():
            # Obstruction during closing: reopen, don't keep pushing the robot.
            if self.goals[did]==0 and self.status(did)['state']!='CLOSED' and not self.clear(did,pose):
                self.goals[did]=d['open_angle_rad']
                self.event('safety_reopen',did,reason='swept_zone_occupied')
            goal=self.goals[did]
            self.setpoints[did]+=float(np.clip(goal-self.setpoints[did],-.45*dt,.45*dt))
            self.data.ctrl[self.model.actuator(d['actuator']).id]=self.setpoints[did]


class PortalNavigator:
    """Turn geometric path crossings into STOP/OPEN/PASS/CLOSE transactions."""
    def __init__(self, planner, doors, start, goal, speed=.25):
        self.planner,self.doors,self.speed=planner,doors,speed
        self.goal=np.asarray(goal,float);route=planner.plan(start,goal)
        self.crossings=[];seen=set()
        for a,b in zip(route,route[1:]):
            hits=[]
            for did,d in doors.specs.items():
                aa=(np.asarray(a)-d['center'])@door_frame(d)
                bb=(np.asarray(b)-d['center'])@door_frame(d)
                if abs(bb[0]-aa[0])<1e-9:continue
                f=-aa[0]/(bb[0]-aa[0])
                if 0<=f<=1 and abs(aa[1]+f*(bb[1]-aa[1]))<.65 and did not in seen:
                    hits.append((f,did,1 if bb[0]>aa[0] else -1))
            for _,did,direction in sorted(hits):
                self.crossings.append((did,direction));seen.add(did)
        self.index=0;self.phase='NAVIGATING';self.wait_start=0.;self.active=None
        self._next(np.asarray(start))

    def _next(self, start):
        if self.index<len(self.crossings):
            did,direction=self.crossings[self.index];self.active=did
            spec=self.doors.specs[did];normal=door_frame(spec)[:,0];center=np.array(spec['center'])
            self.entry=center+normal*(-.90 if direction>0 else 2.25)
            self.exit=center+normal*(2.25 if direction>0 else -.90)
            self.phase='APPROACH_DOOR'
            destination=self.entry
        else:
            self.phase='NAVIGATING';self.active=None;destination=self.goal
        self.controller=NavigationAgent(self.planner.plan(start,destination),None,self.speed)

    def command(self, pose):
        if self.phase in ('WAIT_OPEN','WAIT_CLOSED'):
            status=self.doors.request(self.active,'STATUS',pose)
            wanted='OPEN' if self.phase=='WAIT_OPEN' else 'CLOSED'
            if status['state']==wanted:
                self.doors.event('confirmed_'+wanted.lower(),self.active,angle_rad=status['angle_rad'])
                if wanted=='OPEN':
                    self.phase='PASS_DOOR'
                    self.controller=NavigationAgent(self.planner.plan(pose.xy,self.exit),None,self.speed)
                else:
                    self.index+=1;self._next(pose.xy)
            elif self.doors.data.time-self.wait_start>15:
                raise DoorFault(f'{self.active}: {self.phase} feedback timeout')
            return 0.,0.,False
        v,w,arrived=self.controller.command(pose)
        if not arrived:return v,w,False
        if self.phase=='NAVIGATING':return v,w,True
        if self.phase=='APPROACH_DOOR':
            self.doors.request(self.active,'OPEN',pose);self.phase='WAIT_OPEN'
        elif self.phase=='PASS_DOOR':
            if not self.doors.clear(self.active,pose):
                raise DoorFault(f'{self.active}: exit staging point is not clear')
            self.doors.event('robot_cleared',self.active,position=pose.xy.tolist())
            self.doors.request(self.active,'CLOSE',pose);self.phase='WAIT_CLOSED'
        self.wait_start=float(self.doors.data.time)
        return 0.,0.,False
