"""Read-only, structured narration of the existing simulated mission timeline.

No imports of Qt, control clients, cameras, speech, or robot devices. The caller
owns wording and playback. In particular, a planned camera view is not evidence
that an animal has been observed: animal visibility belongs to a separate check.
"""
from collections import OrderedDict
import math
import re


def _dict(value):
    return value if isinstance(value, dict) else {}


def _identifier(value):
    return value if isinstance(value, str) and re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}', value) else ''


def _point(value):
    if (isinstance(value, (tuple, list)) and len(value) >= 2 and
            all(type(v) in (int, float) and math.isfinite(v) for v in value[:2])):
        return tuple(float(v) for v in value[:2])
    return None


def room_at_point(scene, point, *, inset=.025):
    """Find an unambiguous room interior, not a target's advertised room ID."""
    if point is None:
        return None
    found=[]
    for room in _dict(scene).get('rooms', []):
        room=_dict(room);bounds=room.get('bounds')
        if (not isinstance(bounds, (tuple,list)) or len(bounds)!=4 or
                not all(type(v) in (int,float) and math.isfinite(v) for v in bounds)):
            continue
        x0,y0,x1,y1=bounds
        if x0+inset <= point[0] <= x1-inset and y0+inset <= point[1] <= y1-inset:
            name=_identifier(room.get('id'))
            if name:found.append(name)
    return found[0] if len(found)==1 else None


class SimulationNarrator:
    """Observe(run, status, scene) returns [{key, details, identity}, ...].

    IDs come from the current simulated timeline, never from arbitrary free-form
    descriptions. Navigation is announced once per target leg, while distinct
    door operations keep their actual door identity. Room arrival requires XY
    movement into the room bounds. The initial room is a baseline, not arrival.
    """
    def __init__(self):
        self.run_id=None
        self._seen=OrderedDict()
        self._room=None
        self._point=None
        self._travel=0.
        self._observing=None

    def _emit(self, key, details, token):
        identity=':'.join(str(part) for part in (self.run_id,*token,key))
        if identity in self._seen:
            return None
        self._seen[identity]=None
        while len(self._seen)>512:
            self._seen.popitem(last=False)
        return {'key':key,'details':dict(details),'identity':identity}

    def observe(self, run, status, scene):
        status=_dict(status)
        if (run is None or status.get('source')!='simulation' or
                status.get('hardware_execution_eligible') is not False):
            return []
        run_id=_identifier(getattr(run,'run_id',None))
        if not run_id:
            return []
        try:
            point=_point(_dict(_dict(run.frame()).get('base_pose')).get('xyz'))
        except (ValueError,TypeError,KeyError,AttributeError):
            return []
        room=room_at_point(scene,point)
        first=run_id!=self.run_id
        if first:
            self.run_id=run_id;self._seen.clear();self._room=room;self._point=point
            self._travel=0.;self._observing=None
        state=status.get('state')
        if state not in ('running','completed'):
            return []
        if first and state=='completed':
            return []  # Attaching to a finished result is not a new observation.
        events=[]
        if point is not None and self._point is not None:
            self._travel+=math.dist(point,self._point)
        self._point=point

        parent_plan=_dict(getattr(run,'plan',None))
        engine=getattr(run,'current_run',None) or getattr(run,'_engine',None) or run
        plan=_dict(getattr(engine,'plan',None))
        scenario=parent_plan.get('scenario',plan.get('scenario'))
        laboratory=parent_plan.get('kind')=='dengo_lab_mission' or scenario=='lab'
        scenario='lab' if laboratory else scenario if scenario in ('dog','monkey') else 'unknown'
        target=_dict(plan.get('target'))
        target_id=_identifier(status.get('current_target_id') or status.get('target_id') or target.get('id'))
        if laboratory:
            target=next((_dict(leg.get('target')) for leg in parent_plan.get('legs',[])
                         if isinstance(leg,dict) and _dict(leg.get('target')).get('id')==target_id),target)
        details={'source':'simulation','scenario':scenario}
        for key in ('room_id','compartment_id','cage_id'):
            value=_identifier(target.get(key))
            if value:details[key]=value
        if target_id:details['target_id']=target_id
        leg=(status.get('current_index',0) if parent_plan.get('kind')=='dengo_patrol_mission' else 0,target_id)

        def emit(key, values=None, token=None):
            event=self._emit(key,details if values is None else values,leg if token is None else token)
            if event:events.append(event)

        if room is not None and room!=self._room and self._travel>.02:
            # Position-derived room has precedence over the current destination.
            room_details=dict(details,room_id=room)
            room_details.pop('compartment_id',None);room_details.pop('cage_id',None)
            emit('sim_room_arrived',room_details,('room',room))
        if point is not None:
            self._room=room

        stages=plan.get('stages',[])
        index=status.get('stage_index')
        if state=='completed':
            self._observing=None
            return events  # Existing lifecycle speech already covers completion.
        if type(index) is not int or not 0 <= index < len(stages):
            return events
        stage=_dict(stages[index]);kind=stage.get('kind')
        if status.get('stage')!=kind:
            return events  # Do not combine an old status with another timeline.
        if self._observing and (kind!='observe' or self._observing[0]!=leg):
            old_token,old_details=self._observing
            emit('sim_observation_finished',old_details,old_token)
            self._observing=None
        if kind=='navigate':
            emit('sim_walking')
        elif kind in ('door_open','door_close','door_held_open'):
            door_id=_identifier(stage.get('door_id'))
            if door_id:
                key={'door_open':'sim_door_open','door_close':'sim_door_close',
                     'door_held_open':'sim_door_held'}[kind]
                emit(key,dict(details,door_id=door_id),
                     (*leg,_identifier(getattr(engine,'run_id',None)),index,door_id))
        elif kind=='door_checkpoint':
            emit('sim_door_checkpoint',token=(*leg,index))

        goal=_point(plan.get('goal_pose_xyyaw') or target.get('approach'))
        if laboratory:
            goal=_point(target.get('approach'))
        arrived=(point is not None and goal is not None and math.dist(point,goal)<=.06)
        if arrived and kind in ('aim','door_close','door_held_open','settle','gesture','observe','capture'):
            emit('sim_checkpoint_arrived' if laboratory else 'sim_cage_arrived')
        if kind=='gesture':
            emit('sim_gesture')
        elif kind=='observe':
            emit('sim_lab_observing' if laboratory else 'sim_observing')
            self._observing=(leg,dict(details))
        elif kind=='capture':
            emit('sim_capture')
        return events
