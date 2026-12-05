"""Validated task priority and safe physical starting poses, shared by CLI/UI."""
from dataclasses import dataclass
import numpy as np
from .agents import TaskAgent
from .doors import door_frame

@dataclass
class RestartRequest:
    options: dict

def resolve_mission(scene, world, *, first_room=None, start_door=None, scope='all', rooms=None, compartments=None):
    first_room=None if first_room in (None,'AUTO') else first_room
    start_door=None if start_door in (None,'CORRIDOR') else start_door
    room_ids={r['id'] for r in scene['rooms']}
    if first_room and first_room not in room_ids:raise ValueError('Unknown first room: '+first_room)
    if scope not in ('all','room'):raise ValueError('Scope must be all or room')
    if scope=='room' and not first_room:raise ValueError('Choose a first room for single-room scope')
    spawn=list(scene['robot_spawn'])
    if start_door:
        door=next((d for d in scene['doors'] if d['id']==start_door),None)
        if door is None:raise ValueError('Unknown start door: '+start_door)
        xy=np.asarray(door['center'])-.90*door_frame(door)[:,0]
        spawn=[*xy,float(door.get('inward_yaw_rad',0.))]
    if not world.free(world.cell(spawn[:2])):raise ValueError('Selected spawn is not collision-free')
    selected=dict(scene)
    selected['inspection_targets']=[t for t in scene['inspection_targets'] if
        (not rooms or t['room_id'] in rooms) and
        (not compartments or t['compartment_id'] in compartments) and
        (scope!='room' or t['room_id']==first_room)]
    targets=TaskAgent(selected,spawn,first_room=first_room).targets
    if not targets:raise ValueError('No targets in selected scope')
    return spawn,targets
