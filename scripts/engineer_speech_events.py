"""Bounded engineer announcements from events, never a motion authority.

Personality: Dengo is a calm, precise engineering colleague. Introduce the name
at a task start; ongoing Mandarin updates normally omit the subject. Execution
mode stays in metadata/UI rather than a repeated spoken prefix. Requests and
measured acknowledgements remain distinct; no free-form rewriting of facts.
"""
from collections import OrderedDict, deque
from dataclasses import dataclass
import math
import re
import time


# key: (Mandarin text, priority, useful lifetime in seconds)
PHRASES = {
    'test': ('Dengo 语音播报已就绪。', 40, 12.),
    'planning_started': ('开始规划。', 20, 5.),
    'planning_ready': ('规划已生成，请预览校验。', 35, 10.),
    'planning_failed': ('规划失败，请查看界面原因。', 70, 12.),
    'preview_started': ('开始预览校验。', 20, 5.),
    'preview_passed': ('预览校验通过，等待执行。', 40, 10.),
    'preview_failed': ('预览校验未通过，请查看阻断原因。', 75, 12.),
    'execution_requested': ('执行请求已提交，等待确认。', 40, 6.),
    'execution_rejected': ('执行请求未获确认，请查看界面。', 75, 10.),
    'execution_started': ('Dengo 开始执行任务。', 55, 6.),
    'execution_finished': ('本次任务已完成，已确认停止。', 75, 10.),
    'execution_aborted': ('本次执行已中止，已确认停止。', 80, 10.),
    'stop_requested': ('已请求停止，等待反馈。', 80, 6.),
    'stop_request_failed': ('停止请求未获确认，请检查现场。', 100, 8.),
    'stopping': ('正在停止，等待确认。', 80, 6.),
    'stop_confirmed': ('已确认停止。', 85, 8.),
    'stop_unconfirmed': ('停止状态未确认，请检查现场。', 100, 8.),
    'feedback_lost': ('执行反馈中断，请检查现场。', 100, 8.),
    'execution_fault': ('执行异常，请检查现场和界面。', 95, 8.),
    'obstacle_paused': ('检测到障碍，任务暂停。', 70, 6.),
    'avoidance_planning': ('正在规划绕行。', 60, 5.),
    'obstacle_avoiding': ('正在绕行。', 60, 5.),
    'obstacle_rejoining': ('正在接回原路线。', 60, 5.),
    'obstacle_resuming': ('障碍处理结束，继续原任务。', 60, 6.),
    'range_wait': ('测距反馈暂缺，等待更新。', 65, 6.),
    'upper_skipped': ('臂手动作已跳过，底盘继续。', 65, 8.),
    'waiting_checkpoint': ('已到检查点，等待确认。', 60, 10.),
    'facility_submitted': ('任务步骤已提交，等待执行反馈。', 45, 6.),
    'facility_resuming': ('继续执行任务。', 55, 6.),
    'facility_completed': ('本次任务已完成，已确认停止。', 75, 10.),
    'facility_cancelled': ('本次任务已取消，已确认停止。', 80, 10.),
    'sim_started': ('Dengo 开始执行任务。', 40, 6.),
    'sim_resumed': ('继续执行。', 45, 6.),
    'sim_paused': ('任务已暂停。', 45, 6.),
    'sim_completed': ('本次任务已完成。', 55, 10.),
    'sim_cancelled': ('本次任务已停止。', 50, 8.),
    'sim_failed': ('任务未完成，请查看界面原因。', 70, 10.),
    'sim_walking': ('正在前往目标位置。', 35, 8.),
    'sim_door_open': ('正在开门。', 35, 8.),
    'sim_door_close': ('正在关门。', 35, 8.),
    'sim_door_held': ('门保持打开。', 35, 8.),
    'sim_room_arrived': ('已到达目标房间。', 45, 12.),
    'sim_cage_arrived': ('已到达目标笼位。', 45, 12.),
    'sim_gesture': ('正在向动物挥手示意。', 35, 8.),
    'sim_observing': ('正在观察目标动物。', 35, 10.),
    'sim_observation_finished': ('当前笼位观察完成。', 45, 10.),
    'sim_animal_visible': ('视野中发现动物。', 45, 10.),
    'sim_animal_unconfirmed': ('暂未确认动物可见，继续观察。', 40, 10.),
    'sim_checkpoint_arrived': ('已到达检查点。', 45, 12.),
    'sim_lab_observing': ('正在检查目标位置。', 35, 10.),
    'sim_door_checkpoint': ('开始通行检查环节。', 35, 8.),
    'sim_capture': ('进入记录环节。', 35, 8.),
    'journey_progress': ('', 22, 6.),
    'journey_summary': ('', 45, 16.),
    'walking_comment': ('', 15, 5.),
    'robot_status': ('', 35, 6.),
    'agent_started': ('正在请求规划助手。', 20, 5.),
    'agent_ready': ('助手方案已返回，请审阅。', 40, 10.),
    'agent_failed': ('助手请求未完成，请查看界面原因。', 65, 10.),
}
TERMINAL = {'execution_finished', 'execution_aborted', 'stop_confirmed',
            'stop_unconfirmed', 'execution_fault', 'feedback_lost',
            'facility_completed', 'facility_cancelled', 'sim_completed',
            'sim_cancelled', 'sim_failed'}
ACTIVITIES = {'sim_walking','sim_door_open','sim_door_close','sim_door_held',
              'sim_gesture','sim_observing','sim_lab_observing','sim_door_checkpoint','sim_capture'}
MILESTONES = {'sim_room_arrived','sim_cage_arrived','sim_animal_visible',
              'sim_animal_unconfirmed','sim_checkpoint_arrived','sim_observation_finished'}
PROGRESS = {'journey_progress','journey_summary','walking_comment','robot_status'}
INTERRUPTING = TERMINAL | {'sim_paused','sim_failed','stop_requested','stop_request_failed','stopping'}

# Context is retained even when the spoken wording is natural and mode-neutral.
# A simulation alias must not imply acknowledgement from physical actuators.
SIMULATION_WORDING = {
    'execution_finished': '本次任务已完成。',
    'execution_aborted': '本次任务已中止。',
    'facility_completed': '本次任务已完成。',
    'facility_cancelled': '本次任务已取消。',
    'stop_confirmed': '本次任务已停止。',
    'stop_unconfirmed': '停止状态未确认，请查看界面。',
    'stop_request_failed': '停止请求未获确认，请查看界面。',
    'feedback_lost': '执行反馈中断，请查看界面。',
    'execution_fault': '执行异常，请查看界面原因。',
}


def progress_phrase(key, details, context):
    """Bounded numeric facts and enums only; no generated/free-form speech."""
    details = details if isinstance(details,dict) else {}
    if context not in ('simulation','physical') or details.get('source') != context:
        return None
    simulation = context == 'simulation'
    if key == 'walking_comment':
        moving = (details.get('state') == 'running' and details.get('stage') == 'navigate'
                  if simulation else details.get('state') in ('running','executing') and
                  details.get('stage') in ('executing_segment','base_only_continuing'))
        if not moving:
            return None
        sentence = {'continuing':'我继续沿当前路线前往目标，到达后会告诉你。',
                    'monitoring':'你可以查看地图上的当前位置，我会在阶段变化时提醒你。'}.get(details.get('variant'))
        return sentence
    state = details.get('state')
    stage = details.get('stage')
    states = {'idle':'当前待命', 'ready':'等待执行', 'preparing':'正在准备任务',
              'running':'正在执行任务', 'executing':'正在执行任务', 'paused':'任务已暂停',
              'blocked':'正在等待处理', 'completed':'任务已完成', 'finished':'执行流程已结束',
              'stopped':'任务已停止', 'aborted':'执行流程已中止', 'failed':'任务未完成',
              'stopping':'正在等待停止确认'}
    stages = {'navigate':'正在行走', 'door_open':'正在开门', 'door_close':'正在关门',
              'observe':'正在观察目标', 'gesture':'正在执行交互动作', 'aim':'正在调整观察方向',
              'settle':'正在等待稳定', 'executing_segment':'正在执行路线',
              'range_wait':'正在等待测距反馈', 'obstacle_paused':'正在处理障碍',
              'local_recovery_planning':'正在规划绕行', 'local_recovery_moving':'正在绕行',
              'local_recovery_rejoining':'正在接回路线', 'base_only_continuing':'底盘继续执行，臂手动作已跳过'}
    if key == 'robot_status' and details.get('available') is not True:
        return '当前状态暂不可用，请查看界面。'
    value = details.get('distance_m')
    valid_distance = (details.get('distance_complete') is True and type(value) in (int,float)
                      and math.isfinite(value) and 0 <= value <= 100000.)
    if key in ('journey_progress','journey_summary') and not valid_distance:
        return None
    number = f'{value:.1f}' if valid_distance else ''
    distance = (f'累计行走约{number}米' if simulation else f'本段里程计估计行走约{number}米')
    if key == 'journey_summary':
        return ('本次' if simulation else '')+distance+'。'
    if key == 'journey_progress':
        progress = details.get('progress')
        percent = (f'，任务进度约百分之{round(progress*100)}'
                   if simulation and type(progress) in (int,float) and math.isfinite(progress) and 0 <= progress <= 1 else '')
        return distance+percent+'。'
    status = stages.get(stage) if state in ('running','executing') else None
    status = status or states.get(state)
    if status is None:
        return '当前状态暂不可用，请查看界面。'
    return status+'。'+(distance+'。' if valid_distance else '本次累计里程暂不可用。')


def _spoken_identifier(value):
    if not isinstance(value,str) or not re.fullmatch(r'[A-Za-z0-9]{1,12}',value):
        return ''
    return value.upper().translate(str.maketrans('0123456789','零一二三四五六七八九'))


def simulation_phrase(key, details):
    """Only bounded scene IDs and verified enum fields may fill templates."""
    details = details if isinstance(details,dict) else {}
    if key == 'sim_animal_visible' and (details.get('source') != 'simulation' or
            details.get('visible') is not True or details.get('evidence') != 'simulation_geometry'):
        return None
    if details.get('source') != 'simulation':
        return PHRASES[key][0]
    room = _spoken_identifier(details.get('room_id'))
    door = details.get('door_id')
    door_room = _spoken_identifier(door[2:]) if isinstance(door,str) and door.startswith('D-') else ''
    species = {'dog':'比格犬','monkey':'猕猴'}.get(details.get('scenario'),'目标动物')
    if key == 'sim_walking':
        destination = ('目标检查点' if details.get('scenario') == 'lab' else
                       '目标笼位' if details.get('scenario') in ('dog','monkey') else '目标位置')
        return '正在前往'+destination+'。'
    if key == 'sim_gesture' and details.get('scenario') == 'lab':
        return '正在执行交互动作。'
    if key == 'sim_observation_finished' and details.get('scenario') == 'lab':
        return '当前检查点观察完成。'
    if key in ('sim_door_open','sim_door_close') and door_room:
        return '正在'+('打开' if key=='sim_door_open' else '关闭')+door_room+'房门。'
    if key == 'sim_room_arrived' and room:
        return '已到达'+room+'房间。'
    if key == 'sim_cage_arrived':
        compartment = details.get('compartment_id')
        match = re.fullmatch(r'([A-Za-z0-9]{1,12})-([LR])-([UD])-(\d{1,2})',compartment) if isinstance(compartment,str) else None
        if match:
            side={'L':'左侧','R':'右侧'}[match[2]]
            tier={'U':'上层','D':'下层'}[match[3]]
            return '已到达'+side+tier+_spoken_identifier(match[4])+'号笼。'
    if key == 'sim_observing':
        return '正在观察'+species+'。'
    if key == 'sim_animal_visible':
        # A plan's candidate_view is not evidence. Require a live simulation
        # camera/frustum and first-hit ray test performed by the read-only probe.
        if details.get('visible') is not True or details.get('evidence') != 'simulation_geometry':
            return None
        species={'beagle':'比格犬','macaque':'猕猴'}.get(details.get('animal_label'),'动物')
        return '视野中发现'+species+'。'
    return PHRASES[key][0]


@dataclass(frozen=True)
class Announcement:
    key: str
    text: str
    priority: int
    created: float
    expires: float
    context: str = 'system'
    run_id: str = ''
    channel: str = 'state'


def announcement(key, *, context='system', run_id='', now=None, details=None):
    if key not in PHRASES:
        return None
    if key.startswith('sim_') and context != 'simulation':
        return None
    now = time.monotonic() if now is None else now
    text, priority, lifetime = PHRASES[key]
    if key in PROGRESS:
        text = progress_phrase(key,details,context)
        if text is None:
            return None
    if key in ACTIVITIES | MILESTONES:
        if context != 'simulation':
            return None
        text = simulation_phrase(key,details)
        if text is None:
            return None
    # Mode remains explicit in metadata and on screen, not spoken every time.
    if context == 'simulation':
        text = SIMULATION_WORDING.get(key,text)
    channel = ('journey_summary' if key == 'journey_summary' else 'progress' if key in PROGRESS else
               'activity' if key in ACTIVITIES else 'milestone' if key in MILESTONES else 'state')
    return Announcement(key, text, priority, now, now+lifetime, str(context)[:32], str(run_id)[:160],channel)


class AnnouncementQueue:
    """Short, priority-aware queue with expiration and transition coalescing."""
    def __init__(self, *, clock=time.monotonic, limit=5):
        self.clock = clock
        self.limit = limit
        self.items = []
        self.seen = OrderedDict()

    def offer(self, event):
        now = self.clock()
        if event is None or event.expires <= now:
            return False
        identity = (event.key, event.text, event.context, event.run_id)
        cooldown = 2. if event.key == 'test' else 7.
        if now-self.seen.get(identity, -math.inf) < cooldown:
            return False
        self.seen[identity] = now
        self.seen.move_to_end(identity)
        while len(self.seen) > 256:
            self.seen.popitem(last=False)
        self.items = [old for old in self.items if old.expires > now]
        # Only the latest task-state sentence is useful; never announce a
        # queued "start" after a stop or a paused state after a resumed state.
        clears_alert = event.key in {'stop_confirmed','execution_finished','execution_aborted',
                                     'facility_completed','facility_cancelled'}
        def keep(old):
            if old.priority >= 90 and event.priority < 90 and not clears_alert:
                return True
            same_run = old.context == event.context and (not old.run_id or not event.run_id or old.run_id==event.run_id)
            if not same_run:
                return True
            if event.key in INTERRUPTING:
                return False
            if old.channel == 'progress' and event.channel in ('state','activity','milestone'):
                return False
            if old.channel != event.channel:
                return True
            # Arrival and visibility are facts, not mutually exclusive states.
            if event.channel == 'milestone':
                return (old.key,old.text) != (event.key,event.text)
            return False
        self.items = [old for old in self.items if keep(old)]
        if event.priority >= 90:
            self.items = [old for old in self.items if old.priority >= 90]
        self.items.append(event)
        self.items.sort(key=lambda e: (-e.priority, e.created))
        self.items = self.items[:self.limit]
        return True

    def take(self):
        now = self.clock()
        self.items = [event for event in self.items if event.expires > now]
        return self.items.pop(0) if self.items else None

    def clear(self):
        self.items.clear()


def _dict(value):
    return value if isinstance(value, dict) else {}


class SpeechTransitions:
    """Observe existing status snapshots only; never poll a control client."""
    def __init__(self, *, clock=time.monotonic, boot_id=None):
        self.clock = clock
        self.boot_id = boot_id
        self.motion = None
        self.motion_lost = False
        self.facility = None

    def _emit(self, key, run_id, context='physical'):
        return announcement(key, context=context, run_id=run_id, now=self.clock())

    def observe_motion(self, view):
        view = _dict(view)
        state = _dict(view.get('state'))
        now = self.clock()
        stamp = state.get('monotonic_s')
        fresh = (view.get('connected') is True and type(stamp) in (int,float)
                 and math.isfinite(stamp) and 0 <= now-stamp <= .5
                 and (self.boot_id is None or state.get('boot_id') == self.boot_id))
        if not fresh:
            if self.motion and self.motion['active'] and not self.motion_lost:
                self.motion_lost = True
                return [self._emit('feedback_lost', self.motion['run_id'])]
            return []
        self.motion_lost = False
        phase, stage = state.get('phase'), state.get('stage')
        identity = (state.get('boot_id'), state.get('session_id'), state.get('request_id'))
        run_id = ':'.join(str(x or '') for x in identity)
        stopped = state.get('stop_confirmed') is True
        result = _dict(state.get('result'))
        recovery = _dict(state.get('local_recovery'))
        group = ('avoid' if str(stage).startswith('local_recovery') or recovery else
                 'obstacle' if stage in ('obstacle_paused','obstacle_held','obstacle_stop','obstacle_resuming') else
                 'range' if stage == 'range_wait' else 'normal')
        current = dict(identity=identity, run_id=run_id, phase=phase, stage=stage,
                       active=bool(state.get('request_id')) and
                              phase in ('preparing','running','executing','stopping') and not stopped,
                       stopped=stopped, group=group, fault=bool(state.get('fault_latched')))
        previous, self.motion = self.motion, current
        if previous is None or identity[:2] != previous['identity'][:2]:
            return []  # Starting a viewer is not a new robot action.
        keys = []
        changed = (identity,phase,stage,stopped,current['fault']) != (
            previous['identity'],previous['phase'],previous['stage'],previous['stopped'],previous['fault'])
        if not changed:
            return []
        if current['fault'] or stage == 'cleanup_fault':
            keys = ['stop_unconfirmed' if not stopped else 'execution_fault']
        elif phase in ('finished','aborted'):
            if not state.get('request_id') or identity != previous['identity']:
                return []  # A different terminal request is not our observed run.
            if not stopped:
                keys = ['stop_unconfirmed']
            elif phase == 'finished' and result.get('completed') is True:
                keys = ['execution_finished']
            elif phase == 'aborted':
                keys = ['execution_aborted']
            else:
                keys = ['stop_confirmed']
        elif stage in ('stopping','verifying_stopped'):
            if previous['stage'] not in ('stopping','verifying_stopped'):
                keys = ['stopping']
        elif stage == 'range_wait':
            keys = ['range_wait']
        elif stage in ('obstacle_paused','obstacle_held','obstacle_stop'):
            if previous['stage'] not in ('obstacle_paused','obstacle_held','obstacle_stop'):
                keys = ['obstacle_paused']
        elif stage == 'local_recovery_planning':
            keys = ['avoidance_planning']
        elif stage == 'local_recovery_moving':
            keys = ['obstacle_avoiding']
        elif stage in ('local_recovery_rejoining','obstacle_resuming'):
            keys = ['obstacle_rejoining']
        elif stage == 'base_only_continuing' and previous['stage'] != stage:
            keys = ['upper_skipped']
        elif phase == 'running' and stage in ('executing_segment','segment_preparing','finishing'):
            if previous['group'] in ('avoid','obstacle','range'):
                keys = ['obstacle_resuming']
            elif identity != previous['identity'] or previous['phase'] != 'running':
                keys = ['execution_started']
        elif stopped and not previous['stopped'] and previous['active']:
            keys = ['stop_confirmed']
        return [self._emit(key,run_id) for key in keys]

    def observe_facility(self, status):
        status = _dict(status)
        run_id = str(status.get('run_id') or '')
        if not run_id:
            return []
        current = (run_id,status.get('state'),status.get('stop_confirmed') is True)
        previous, self.facility = self.facility, current
        if previous is None or current == previous or current[0] != previous[0]:
            return []
        state, stopped = current[1:]
        key = None
        if state == 'completed':
            key = 'facility_completed' if stopped else 'stop_unconfirmed'
        elif state == 'cancelled':
            key = 'facility_cancelled' if stopped else 'stop_unconfirmed'
        elif state == 'requires_intervention':
            key = 'execution_fault' if stopped else 'stop_unconfirmed'
        elif state == 'stopping':
            key = 'stopping'
        elif state == 'paused_obstacle':
            key = 'obstacle_paused'
        elif state == 'recovering_obstacle':
            key = 'obstacle_avoiding'
        elif state == 'waiting_checkpoint':
            key = 'waiting_checkpoint'
        elif state == 'running':
            # Facility running can mean IPC receipt, not measured movement.
            key = ('facility_resuming' if previous[0] == run_id and previous[1] in
                   ('paused_obstacle','recovering_obstacle','waiting_checkpoint') else 'facility_submitted')
        return [self._emit(key,run_id)] if key else []
