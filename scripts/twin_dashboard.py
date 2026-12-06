#!/usr/bin/env python3
"""Single-window observation, compiled plan previews and explicit execution UI.

Qt and the MuJoCo renderer are constructed only by run_dashboard(), on its
calling thread. Physical requests use a separately arbitrated file protocol and
bind explicit execution to a prepared, previewed plan. No ROS/CAN, shell or API
is opened by this interface.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import re
import time
from viewer_performance import FrameTimings


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def number_text(value, digits=2, unit=''):
    return f'{value:.{digits}f}{unit}' if finite(value) else '—'


def angle_text(value):
    return number_text(math.degrees(value), 1, '°') if finite(value) else '—'


def dict_value(value):
    return value if isinstance(value, dict) else {}


def data_of(snapshot, name):
    return dict_value(dict_value(snapshot.get('modalities')).get(name))


def display_control_records(directory=Path('/run/svtrobo-control')):
    """Read existing gamepad status for display only; never create IPC files."""
    records = []
    for name in ('svtrobo-social-state.json', 'svtrobo-social-input.json'):
        try:
            with (Path(directory)/name).open() as stream:
                raw = stream.read(1_000_001)
            value = json.loads(raw) if len(raw) <= 1_000_000 else None
            records.append(value if isinstance(value, dict) else {})
        except (OSError, ValueError):
            records.append({})
    return records


def forward_trial_preview_plan():
    """Fixed FK illustration; never a source of physical execution parameters."""
    return {'schema_version':1,'intent_zh':'前进 20 厘米 · 仅模型预览',
            'steps':[{'duration_s':5.,'dx_m':.2,'dy_m':0.,'yaw_deg':0.,
                      'arm_cue':'none','elbow_delta_deg':0.,'hand_cue':'none','finger_raw_delta':0.}]}


def preset_proposal(preset):
    return {'schema_version':1,'kind':'motion_proposal',
            'source':{'type':'preset','id':preset['id'],'title':preset['title']},
            'motion':{'type':'semantic_steps','steps':copy.deepcopy(preset['plan']['steps'])}}


def waypoint_proposal(points,snapshot,*,source_type='waypoints',identifier='map_points',title='地图航点',speed=.12,upper_body_cue='none'):
    base=dict_value(snapshot.get('base_pose'));xyz=base.get('xyz');quat=base.get('quaternion_wxyz')
    reference=None
    if base.get('valid') is True and isinstance(xyz,list) and len(xyz)==3 and isinstance(quat,list) and len(quat)==4 and all(finite(v) for v in xyz+quat):
        w,x,y,z=quat;reference=[xyz[0],xyz[1],math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]
    return {'schema_version':1,'kind':'motion_proposal',
            'source':{'type':source_type,'id':identifier,'title':title},
            'motion':{'type':'waypoints','points_xy_m':[list(p) for p in points],
                      'heading_policy':'face_next_segment','speed_m_s':speed,'upper_body_cue':upper_body_cue,
                      'reference_odom_identity':copy.deepcopy(base.get('identity')),
                      'reference_pose_xyyaw':reference}}


def inspect_compiled_preview(program,sampler,known_joints=None):
    """Finite FK/keyframe inspection; this does not claim collision/dynamic safety."""
    segments=program.get('segments');duration=program.get('nominal_duration_s')
    if not isinstance(segments,list) or not 1<=len(segments)<=256 or not finite(duration) or duration<=0:raise ValueError('编译轨迹时长或分段无效')
    elapsed=0.;samples=[];trail=[]
    for segment in segments:
        length=segment.get('duration_s')
        if not finite(length) or length<=0:raise ValueError('编译轨迹分段时长无效')
        for factor in (0.,.25,.5,.75,1.):
            frame=sampler(program,min(duration,elapsed+length*factor));joints=frame.get('joints');base=frame.get('base_pose')
            if frame.get('preview_warnings'):raise ValueError('预览映射未完整：'+str(frame['preview_warnings'][0]))
            if not isinstance(joints,dict) or not all(isinstance(k,str) and finite(v) for k,v in joints.items()):raise ValueError('预览含未知或非有限关节值')
            if known_joints is not None and any(k not in known_joints for k in joints):raise ValueError('编译预览关节不属于当前模型')
            xyz=dict_value(base).get('xyz');quat=dict_value(base).get('quaternion_wxyz')
            if not isinstance(xyz,(list,tuple)) or len(xyz)!=3 or not isinstance(quat,(list,tuple)) or len(quat)!=4 or not all(finite(v) for v in list(xyz)+list(quat)) or abs(math.hypot(*quat)-1)>1e-5:raise ValueError('预览底座位置或姿态无效')
            samples.append(frame);point=tuple(xyz[:2])
            if not trail or math.dist(point,trail[-1])>.0001:trail.append(point)
        elapsed+=length
    return {'first_frame':samples[0],'last_frame':samples[-1],'samples':len(samples),'trail':trail,'duration_s':duration}


def control_message(message):
    text=str(message or '')
    speed=re.search(r'\bSpeed:\s*can([01]):([1-7])\b',text)
    if speed and '实测速度越过保持限值（原始故障：' not in text:
        side='左臂' if speed[1]=='0' else '右臂'
        text=f'{side} J{speed[2]} 实测速度越过保持限值（原始故障：{text}）'
    explanations={'stopped_outside_target_tolerance':'已停稳，但里程估计的到点误差超过本计划容差',
                  'Preparation wheel speed exceeds 1 RPM':'转舵准备时轮速超过 1 RPM，需暂停转舵并确认停稳',
                  'steering_preparation_held':'轮组暂未稳定，本次转舵已暂停，原路线保留',
                  'planned_start_position_mismatch':'当前里程位置与本段起点不一致',
                  'planned_start_yaw_mismatch':'当前里程朝向与本段起始朝向不一致',
                  'lateral_limit':'里程估计的横向偏差超过本段范围',
                  'yaw_limit':'里程估计的航向偏差超过本段范围',
                  'segment_progress_timeout':'持续输出后未检测到足够的里程进展',
                  'segment_deadline':'本段执行超时',
                  'five_near_samples':'连续 5 次测得障碍距离小于 20 cm',
                  'range_feedback_unavailable':'测距反馈缺失或过期',
                  'range_feedback_transient':'测距暂时缺失，等待有效反馈',
                  'range_feedback_timeout':'测距反馈持续缺失已达 1 秒',
                  'odometry_unavailable':'里程反馈不可用',
                  'obstacle_stop_latched':'障碍保护已停车，等待重新规划',
                  'sensor_directions_unverified':'测距方向尚未确认',
                  'near_sample_pending':'近距离读数确认中',
                  'five_near_samples_pause':'连续近障读数触发暂停，任务保留',
                  'predictive_braking_pause':'提前制动暂停，等待足够通行距离',
                  'waiting_for_obstacle_clearance':'等待障碍离开，任务保留',
                  'waiting_for_independent_stop_confirmation':'正在确认四轮停稳',
                  'predictive_braking_still_required':'制动距离尚不足，继续等待',
                  'new_near_range_before_release':'检测到其他近障，继续等待',
                  'obstacle_cleared_resume_same_target':'障碍已解除，准备继续原目标',
                  'obstacle_pause_timeout':'等待超时，任务保持；请改路或取消',
                  'total_obstacle_wait_limit':'累计等待已达上限，任务保持',
                  'repeated_obstacle_region':'同一区域反复遇障，等待改路或取消',
                  'pause_event_limit':'近障次数已达上限，任务保持',
                  'braking_release_distance_missing':'缺少制动恢复距离，请检查',
                  'release_distance_exceeds_sensor_range':'所需恢复距离超出测距范围，请调整速度'}
    for token,description in sorted(explanations.items(),key=lambda item:len(item[0]),reverse=True):text=text.replace(token,description)
    for token,description in {'front':'前侧','rear':'后侧','right':'右侧','left':'左侧'}.items():
        text=re.sub(r'\b'+token+r'\b',description,text)
    return text


MODEL_CAPABILITY_NOTE='模型能力：运动学轨迹与关节映射预览；碰撞与动力学未验证。执行条件单独检查。'


def motion_recovery_feedback(view,local_message):
    """Resolve missed terminal UI messages without granting execution authority."""
    state=dict_value(view.get('state'));message=str(local_message or '')
    settled=view.get('connected') is True and view.get('stop_confirmed') is True
    if settled and message.startswith(('停止请求','执行请求')):message=''
    notice='';summary=''
    last=dict_value(state.get('last_execution'));result=dict_value(last.get('result'))
    if (settled and not view.get('prepared') and not view.get('prepare_error')
            and state.get('stage') in ('idle','terminal') and last.get('stop_confirmed') is True
            and result.get('base_completed') is True and result.get('upper_body_skipped') is True
            and not result.get('error')):
        notice='上次结果：'+trial_result_summary(result)+'。新计划仍需重新预览并明确点击执行。'
        summary='上次底盘路线已完成\n臂手表达已中断/略过'
    if (settled and not view.get('prepared') and not view.get('prepare_error')
            and state.get('stage') in ('idle','terminal') and last.get('phase')=='aborted'
            and last.get('stop_confirmed') is True and result.get('error')):
        notice='上次计划已中止并停稳：'+control_message(result['error'])+'。可重新选择计划；路线请先点击“保留路线，从当前位置重新出发”，再预览校验。'
        speed=re.search(r'\bSpeed:\s*can([01]):([1-7])\b',str(result['error']))
        detail=(('左臂' if speed[1]=='0' else '右臂')+f' J{speed[2]} 速度保护') if speed else control_message(result['error'])[:120]
        summary='上次中止已停稳 · '+detail+'\n路线从当前位置重新出发，再预览校验'
    return {'local_message':message,'notice':notice,'summary':summary}


def upper_body_warning_display(view):
    """Show current advisory/degradation evidence without changing admission."""
    view=dict_value(view);state=dict_value(view.get('state'));prepared=dict_value(view.get('prepared'))
    empty={'summary':'','details':[],'scope':None}
    if view.get('connected') is not True:return empty
    phase,stage=state.get('phase'),state.get('stage')
    running=bool(state.get('request_id')) and phase in ('preparing','running')
    if running:
        record=state;scope='execution'
    elif prepared:
        record=prepared;scope='prepared'
    else:return empty  # Historical results belong to the explicitly labelled history.
    raw=record.get('warnings',[]);details=[];codes=set()
    for item in raw[:16] if isinstance(raw,list) else []:
        item=dict_value(item);message=item.get('message')
        if isinstance(message,str) and message.strip():
            text=control_message(message.strip())[:1000]
            if text not in details:details.append(text)
            if isinstance(item.get('code'),str):codes.add(item['code'])
    if running:
        warning=record.get('upper_body_warning')
        if isinstance(warning,str) and warning.strip():
            text=control_message(warning.strip())[:1000]
            if text not in details:details.append(text)
    skipped=record.get('upper_body_skipped') is True or 'upper_body_skipped' in codes
    if running and stage=='limbs_degrading':
        summary='警告：臂手异常，正在暂停并确认停稳'
        details.append('底盘任务保留；仅在上身和轮组停止确认通过后继续原路线，确认失败仍停止。')
    elif running and skipped:
        summary='警告：臂手表达已停止，仅继续底盘'
    elif not running and skipped:
        summary='提示：此计划仅执行底盘，臂手已略过'
        details.append('模型预览与本次执行都采用仅底盘计划；不会自动执行或重试臂手。')
    elif details:
        summary='提示：起始肘角与旧调试姿态不同' if 'arm_start_advisory' in codes else '提示：有非阻断警告，请查看执行详情'
    else:return empty
    return {'summary':summary,'details':details,'scope':scope}


def range_policy_display(view):
    """Describe the backend policy without modifying sensor quality or gates."""
    view=dict_value(view);state=dict_value(view.get('state'));prepared=dict_value(view.get('prepared'))
    if view.get('connected') is not True:
        return dict(policy=None,summary='测距：等待后台确认当前策略',
                    details='测距继续采集；当前执行策略尚未确认。近障停车不代表完整避障。')
    candidates=(state.get('range_policy'),prepared.get('range_policy'),
                dict_value(state.get('obstacle_guard')).get('missing_range_policy'))
    policy=next((p for p in candidates if p in ('required','skip_invalid')),'required')
    program=dict_value(prepared.get('program')) or dict_value(view.get('program'))
    recovery=dict_value(program.get('reference')).get('local_recovery_policy')
    if recovery or state.get('local_recovery_status'):
        return dict(policy=policy,summary='测距：路线已授权低速局部避障，原目标保留',
            details='正常巡航仍按所选测距策略运行；预测制动或连续近距触发后，先确认停车，再选择退离、侧移和接回原目标。\n'
                '恢复阶段的新方向必须有新鲜测距；每步≤20cm、速度≤0.05m/s、总恢复路径≤1m。臂手维持姿态，随后续接。\n'
                'Codex仅选择有限候选，超时由本地反馈规划；暂无合法路线时保留任务。四条射线不代表完整空间覆盖。')
    if policy=='skip_invalid':
        return dict(policy=policy,summary='测距：忽略无效样本，有效读数参与近障停车',
                    details='测距持续采集；无效、缺失或过期样本跳过，不因此阻断、暂停或中止路线。缺测时平移动态上限 0.10 m/s。\n同一方向连续 5 次新鲜有效读数低于 20 cm 时暂停；满足 35 cm / 3 次恢复条件并检查原目标后续行。\n会按距离和反馈可见性提前降速或暂停；此票据未启用主动侧绕。重新预览路线可核对局部恢复策略，不代表完整避障。')
    return dict(policy=policy,summary='测距：要求有效反馈，缺测时停车等待',
                details='测距保护：连续 5 次低于 20 cm 时暂停；满足 35 cm / 3 次恢复条件并检查原目标后续行。\n信号暂失立即停车等待；1 秒内连续收到 2 次新鲜有效读数后继续原路线，缺测达 1 秒则中止并保存剩余路线。\n会按距离和反馈可见性提前降速或暂停；此票据未启用主动侧绕，近障停车不代表完整避障。')


def route_speed_display(view,proposal=None):
    """Keep requested bounds, dynamic command limits and measured speed distinct."""
    view=dict_value(view);state=dict_value(view.get('state'));program=dict_value(view.get('program'))
    motion=dict_value(dict_value(proposal).get('motion'));requested=motion.get('speed_m_s') if motion.get('type')=='waypoints' else None
    segments=program.get('segments');segments=segments if isinstance(segments,list) else []
    translations=[s for s in segments if isinstance(s,dict) and s.get('base_type')=='translate']
    translation_limits=[s.get('speed_limit_m_s') for s in translations if finite(s.get('speed_limit_m_s'))]
    compiled=max(translation_limits) if translation_limits else dict_value(program.get('limits')).get('command_wheel_speed_m_s') if translations else None
    tracking=dict_value(state.get('tracking')) or dict_value(state.get('distance_control'))
    current=(view.get('connected') is True and bool(state.get('request_id'))
             and (state.get('phase') in ('preparing','running') or state.get('stage') in ('obstacle_paused','obstacle_resuming','obstacle_held')))
    dynamic=tracking.get('effective_speed_limit_m_s',tracking.get('speed_limit_m_s')) if current else None
    measured=tracking.get('measured_progress_speed') if current and tracking.get('valid') is not False else None
    return dict(requested_limit_m_s=requested if finite(requested) else None,
                compiled_translation_limit_m_s=compiled if finite(compiled) else None,
                effective_limit_m_s=dynamic if finite(dynamic) else None,
                measured_axis_speed_m_s=measured if finite(measured) else None)


def plan_readiness_display(view,local_preview_error=None):
    """Presentation only: distinguish model display from hardware admission."""
    view=dict_value(view);prepared=dict_value(view.get('prepared'));program=dict_value(view.get('program'))
    source=view.get('blockers',prepared.get('blockers',[]));messages=[]
    for blocker in source if isinstance(source,list) else []:
        item=dict_value(blocker);raw=str(item.get('message') or item.get('code') or blocker)
        text=control_message(raw)
        if item.get('code')=='range_feedback' and any(token in raw for token in ('range_feedback_transient','range_feedback_unavailable','range_feedback_timeout')):
            match=re.search(r'通道[:：]\s*([^;；\n]+)',raw)
            directions=re.findall(r'\b(front|right|rear|left)\b',match.group(1)) if match else []
            if directions:
                labels={'front':'前侧','right':'右侧','rear':'后侧','left':'左侧'}
                text='、'.join(labels[d] for d in dict.fromkeys(directions))+'测距反馈无效或过期。'
            else:text='测距反馈无效或过期。'
        messages.append(text)
    state=dict_value(view.get('state'));phase=state.get('phase');stage=state.get('stage')
    running=bool(state.get('request_id')) and (phase in ('preparing','running') or stage in ('stopping','verifying_stopped','resident_stopping','obstacle_stop','obstacle_paused','obstacle_resuming','obstacle_held'))
    if view.get('connected') is not True:
        preview='模型预览：接口断连，当前校验状态不可用'
    elif local_preview_error or str(view.get('reason','')).startswith('编译程序拒绝'):
        preview='模型预览：准备未完成' if str(local_preview_error).startswith('准备未完成') else '模型预览：本地校验未通过'
    elif program:
        preview='模型预览：已校验并显示' if view.get('preview_checked') is True else '模型预览：可用，等待显示校验'
    elif view.get('prepare_error'):
        preview='模型预览：尚未完成 · '+control_message(view['prepare_error'])
    else:preview='模型预览：请点击“预览并校验”'
    if view.get('connected') is not True:
        execution='真机执行：接口断连，当前执行状态待确认' if running else '真机执行：接口未就绪'
        messages=['执行接口未连接；缓存中的校验结果不能作为当前执行依据。']
    elif state.get('fault_latched') or state.get('recovery_required') or stage=='fault_latched':
        execution='真机执行：故障保持，需检查后恢复'
        reason=control_message(state.get('reason') or view.get('reason') or '请查看停止确认与设备反馈')
        messages=[reason]+messages
    elif running:
        titles={'range_wait':'暂停等待测距恢复','obstacle_stop':'测距保护停车中',
                'steering_settling':'转舵暂停，等待轮组稳定后继续',
                'local_recovery_steering_settling':'自主避障：等待轮组稳定后继续',
                'local_recovery_stopping':'自主避障：确认停稳',
                'local_recovery_planning':'自主避障：Codex 选择候选',
                'local_recovery_alignment':'自主避障：调整轮组',
                'local_recovery_moving':'自主避障：低速退离或侧移',
                'local_recovery_observing':'自主避障：重新测距与判断',
                'local_recovery_rejoining':'自主避障：接回未完成目标',
                'local_recovery_held':'任务保留：暂无可执行绕行',
                'obstacle_paused':'暂停等待障碍离开（任务保留）','obstacle_resuming':'正在恢复原路线',
                'obstacle_held':'保持等待，请改路或取消',
                'limbs_degrading':'暂停核验上身停止（任务保留）',
                'base_only_continuing':'仅底盘继续原路线',
                'stopping':'正在停止','resident_stopping':'正在停止','verifying_stopped':'正在确认停稳',
                'steering_alignment':'准备执行，轮组对齐','steering_release':'准备执行，轮组已对齐'}
        execution='真机执行：'+titles.get(stage,'执行中' if phase=='running' else '执行准备中')
        if stage=='range_wait':messages=['测距暂失，已停车等待有效反馈恢复。']
        else:messages=[]
        recovery=dict_value(state.get('local_recovery_status'))
        if stage and stage.startswith('local_recovery_') and recovery:
            candidate=dict_value(recovery.get('candidate'))
            selection=dict_value(recovery.get('selection'))
            if candidate:
                messages.append(f"恢复第 {recovery.get('step', 0)} 步 · {candidate.get('id', '')} · "
                    f"{float(candidate.get('distance_m', 0))*100:.0f} cm · 原路线目标保留")
            if selection:
                messages.append(('Codex 建议：' if selection.get('provider')=='codex' else '本地反馈规划：')
                                +str(selection.get('reason',''))[:240])
            messages.append('四路测距局部避障；尚无完整环境地图与扫掠空间验证。')
    elif local_preview_error:
        execution='真机执行未就绪 · 模型预览未通过'
        messages=[control_message(local_preview_error)]+messages
    elif messages:
        execution=f'真机执行未就绪 · {len(messages)} 项阻断'
    elif view.get('can_execute') is True:
        execution='真机执行：已就绪，等待明确点击执行'
    else:
        execution='真机执行：未就绪'
        reason=control_message(view.get('reason') or '等待模型预览和执行条件校验')
        messages=[reason]
    return dict(preview=preview,execution=execution,blockers=messages,
                ready=view.get('connected') is True and view.get('can_execute') is True and not messages and not local_preview_error and not running,
                model_capability=MODEL_CAPABILITY_NOTE)


def trial_result_summary(result):
    if not isinstance(result,dict):return str(result or '')[:120]
    if result.get('base_completed') is True and result.get('upper_body_skipped') is True:
        text='底盘路线完成，臂手表达已中断/略过'
        if result.get('error'):return text+'；异常：'+control_message(result['error'])[:100]
        return text+('；四轮停车已确认' if result.get('stop_confirmed') is True else '；停车仍待确认')
    if result.get('completed') is True:
        return '已完成，四轮停车已确认' if result.get('stop_confirmed') is True else '流程结束，仍需停车确认'
    if result.get('error'):return '已中止：'+control_message(result['error'])[:100]
    return '已停止，四轮停车已确认' if result.get('stop_confirmed') is True else '试走尚未完成'


def historical_trial_result(state,owned_request,inputs,*,boot_id,now):
    """Recognize a completed historical record, never grant current execution."""
    state=dict_value(state);owned_request=dict_value(owned_request);inputs=dict_value(inputs)
    kind=state.get('kind');input_kind='gui_motion_plan_input_v1' if kind=='gui_motion_plan_v1' else 'gui_base_trial_input_v1'
    if (type(state.get('schema_version')) is not int or state.get('schema_version')!=1
            or kind not in ('gui_base_trial_v1','gui_motion_plan_v1') or state.get('boot_id')!=boot_id
            or state.get('phase') not in ('finished','aborted') or state.get('stage')!='terminal'
            or state.get('stop_confirmed') is not True or state.get('can_execute') is not False):return None
    stamp=state.get('monotonic_s')
    if not finite(now) or not finite(stamp) or now-stamp<=.25:return None
    result=dict_value(state.get('result'))
    if any(record.get(key) for record in (state,result) for key in ('fault','fault_latched','recovery','recovery_required')):return None
    keys=('session_id','request_id')
    if any(not isinstance(state.get(key),str) or not state[key] for key in keys):return None
    owned=(owned_request.get('boot_id')==boot_id and owned_request.get('action')==('execute' if kind=='gui_motion_plan_v1' else 'execute_once')
           and all(owned_request.get(key)==state[key] for key in keys))
    input_stamp=inputs.get('monotonic_s')
    idle_match=(type(inputs.get('schema_version')) is int and inputs.get('schema_version')==1
                and inputs.get('kind')==input_kind and inputs.get('boot_id')==boot_id
                and finite(input_stamp) and 0<=now-input_stamp<=.25
                and all(inputs.get(key)==state[key] for key in keys)
                and all(inputs.get(key) is False for key in ('active','awaiting_terminal','execution_enabled')))
    if not owned and not idle_match:return None
    outcome='已完成' if state['phase']=='finished' else '已中止'
    title=('本次'+outcome+' · 执行接口已结束') if owned else ('上次试走结果（非实时）· '+outcome+'，执行接口已结束')
    return {'historical_terminal':True,'scope':'this_window' if owned else 'previous_trial',
            'title':title,'reason':trial_result_summary(result),
            'progress_m':dict_value(state.get('distance_control')).get('progress_m')}


def invalid_display_snapshot(snapshot, reason):
    """Invalidate presentation without restamping or changing cached measurements."""
    result = copy.deepcopy(snapshot) if isinstance(snapshot, dict) else {'modalities': {}}
    for source in dict_value(result.get('modalities')).values():
        if isinstance(source, dict):
            source.update(valid=False, fresh=False, reason=reason)
            if 'yaw_valid' in source:source['yaw_valid'] = False
    result['base_pose'] = dict(dict_value(result.get('base_pose')), valid=False, reason=reason)
    result['joint_positions_rad_m'] = {}
    result['presentation_error'] = reason
    return result


def grid_step(transform, width, height):
    """Choose metric grid spacing with fewer than 100 lines even after odom jumps."""
    span=max(width,height)/max(1e-12,transform[2])
    target=max(.1,48/max(1e-12,transform[2]),span/40)
    power=10**math.floor(math.log10(target))
    return next(v*power for v in (1,2,5,10) if v*power>=target)


def grid_indices(low, high, step):
    """Hard bound independent of source magnitudes, including extreme finite jumps."""
    if not all(finite(v) for v in (low,high,step)) or step<=0:return ()
    begin,end=math.floor(low/step),math.ceil(high/step)
    return range(begin,end+1) if 0<=end-begin<60 else ()


def range_summary(source):
    channels = dict_value(source.get('channels'))
    rows = []
    for name, title in [('front', '前'), ('right', '右'), ('rear', '后'), ('left', '左')]:
        item = dict_value(channels.get(name))
        valid = source.get('valid') is True and item.get('valid') is True
        address = item.get('address')
        label = title+(f' · 0x{address:02X}' if type(address) is int else '')
        reason = str(item.get('reason') or source.get('reason') or '暂无读数')
        display = number_text(item.get('distance_m'), 3, ' m') if valid else ('信号不足' if reason == 'signal_fail' else '不可用')
        rows.append((label, display, valid))
    verified = (dict_value(source.get('data')).get('direction_mapping_verified') is True
                and all(dict_value(channels.get(n)).get('direction_verified') is True for n in ('front', 'right', 'rear', 'left')))
    return {'count': sum(row[2] for row in rows), 'rows': rows,
            'direction_label': '方向已确认' if verified else '方向未确认 · 沿用旧标签'}


def lift_summary(source):
    raw = source.get('raw_motor_turns', dict_value(source.get('data')).get('raw_motor_turns'))
    return {'value': number_text(raw, 2, ' 圈') if source.get('valid') is True else '—',
            'label': '原始电机转数', 'note': '高度未标定 · 仅 ROS 接收时刻'}


def arm_feedback_summary(source):
    """A fresh motor reply is distinct from the drive's enabled status."""
    arms=dict_value(dict_value(source.get('data')).get('arms'))
    motors=[dict_value(m) for arm in arms.values() if isinstance(arm,dict) for m in arm.values()]
    fresh=[m for m in motors if source.get('valid') is True and m.get('valid') is True]
    disabled=sum(m.get('status_nibble')==0 for m in fresh)
    enabled=sum(m.get('status_nibble')==1 for m in fresh)
    other=len(fresh)-disabled-enabled
    temperatures=[m.get('mos_temperature_C') for m in fresh if finite(m.get('mos_temperature_C'))]
    return {'fresh':len(fresh),'enabled':enabled,'disabled':disabled,'other_status':other,
            'max_temperature_C':max(temperatures) if temperatures else None}


def plot_transform(points, width, height):
    """Equal metric scale on both axes; one-metre minimum fits short trials."""
    points = [(float(x), float(y)) for x, y in points if finite(x) and finite(y)] or [(0., 0.)]
    lo_x, hi_x = min(p[0] for p in points), max(p[0] for p in points)
    lo_y, hi_y = min(p[1] for p in points), max(p[1] for p in points)
    cx, cy = (lo_x+hi_x)/2, (lo_y+hi_y)/2
    scale = min(max(1., width-70)/max(1., (hi_x-lo_x)*1.3),
                max(1., height-46)/max(1., (hi_y-lo_y)*1.3))
    return cx, cy, scale


def world_to_pixel(x, y, transform, width, height):
    cx, cy, scale = transform
    return width/2+(x-cx)*scale, height/2-(y-cy)*scale


def pixel_to_world(x, y, transform, width, height):
    cx, cy, scale = transform
    return cx+(x-width/2)/scale, cy-(y-height/2)/scale


STYLE = '''
QMainWindow, QWidget#workspace { background: #FEF7E9; color: #28231F; }
QWidget { font-family: 'Work Sans', 'DejaVu Sans'; font-size: 12px; }
QFrame#topbar { background: #FFFEF4; border: 0; border-bottom: 1px solid #DFD1BE; }
QFrame#rail { background: #F5EDDF; border: 0; border-right: 1px solid #DFD1BE; }
QLabel#brand { color: #28231F; font-size: 25px; font-weight: 500; }
QLabel#topSub { color: #8A7564; font-size: 10px; letter-spacing: 1px; }
QFrame#topbar QLabel#topSub, QFrame#rail QLabel#topSub { color: #817466; }
QLabel#logo { background: transparent; }
QLabel#pill { color: #3E628C; background: #E8EDF5; padding: 8px 12px; border-radius: 14px; font-size: 11px; }
QPushButton { min-height: 28px; color: #40352E; background: #FFFEF4; border: 1px solid #D9CBB5; border-radius: 12px; padding: 8px 12px; font-weight: 500; }
QPushButton:hover { background: #F3E6D0; border-color: #B89D81; }
QPushButton:pressed { background: #EBDDCA; }
QPushButton:disabled { color: #A59687; background: #F4EDE1; border-color: #E3D8C8; }
QPushButton#primary { background: #CA0000; color: #FFFEF4; border-color: #CA0000; font-weight: 600; }
QPushButton#primary:hover { background: #AF0000; border-color: #AF0000; }
QPushButton#executeOnce { background: #28231F; color: #FFFEF4; border-color: #28231F; font-weight: 600; }
QPushButton#executeOnce:hover { background: #4C3C32; }
QPushButton#executeOnce:disabled { background: #EEE5D7; border-color: #DDD0BD; color: #A59687; }
QPushButton#stopTrial { background: #FFFEF4; color: #A50000; border: 2px solid #B70000; font-weight: 700; }
QPushButton#stopTrial:hover { background: #FBE5DD; }
QPushButton#stopTrial:disabled { background: #F4EDE1; border: 1px solid #E2D4C2; color: #B6A193; }
QPushButton#routeTile { min-height: 46px; text-align: left; padding: 8px 11px; font-size: 13px; }
QPushButton#routeTile:checked { background: #F8E4D6; border: 2px solid #CA0000; color: #A10000; font-weight: 600; }
QPushButton#mode { background: transparent; color: #6A584B; border: 1px solid #D9CBB5; border-radius: 18px; padding: 8px 15px; }
QPushButton#mode:checked { color: #FFFEF4; background: #CA0000; border-color: #CA0000; }
QToolButton#railButton { background: transparent; border: 0; color: #8A7564; border-radius: 16px; padding: 10px 3px; font-size: 11px; }
QToolButton#railButton { color: #716356; }
QToolButton#railButton:hover { background: #EDE0CD; }
QToolButton#railButton:checked { color: #B00000; background: #F8E1D5; border-left: 3px solid #CA0000; }
QFrame#topbar QPushButton#mode { color: #40352E; border-color: #D9CBB5; }
QFrame#topbar QPushButton#mode:checked { color: #FFFFFF; }
QFrame#topbar QPushButton#mode:hover { background: #EDE0CD; }
QFrame#topbar QPushButton#mode:checked:hover { background: #AF0000; }
QFrame#panel, QFrame#card { background: #FFFEF4; border: 1px solid #DFD1BE; border-radius: 18px; }
QFrame#stagePanel { background: #FFFEF4; border: 1px solid #DFD1BE; border-radius: 15px; }
QFrame#mapPanel, QFrame#metricPanel { background: #0B0D11; border: 1px solid #30343C; border-radius: 15px; }
QFrame#mapPanel QLabel#section { font-size:12px; }
QFrame#stagePanel QLabel#section { color:#28231F; }
QFrame#mapPanel QLabel#section, QFrame#metricPanel QLabel#section,
QFrame#metricPanel QLabel#metric { color: #F7F4ED; }
QFrame#metricPanel QLabel#metric { font-size: 21px; }
QFrame#stagePanel QLabel#subtle { color:#817466; }
QFrame#mapPanel QLabel#subtle,
QFrame#metricPanel QLabel#subtle { color: #ACB4C1; }
QFrame#stagePanel QCheckBox { color: #6B5849; }
QLabel#section { font-size: 17px; font-weight: 500; color: #28231F; }
QLabel#subtle { color: #8A7564; font-size: 11px; }
QLabel#value { color: #40352E; font-size: 13px; font-weight: 600; }
QLabel#metric { color: #28231F; font-size: 25px; font-weight: 500; }
QLabel#warning { color: #805F2F; background: #F6EBD2; border-radius: 10px; padding: 7px 10px; }
QLabel#previewReadiness { color: #7A5143; font-size: 12px; font-weight: 500; }
QLabel#executionReadiness { color: #805329; font-size: 12px; font-weight: 600; }
QPlainTextEdit#executionBlockers { color: #82422C; background: #F8E8DA; border: 1px solid #E4C6AC; border-radius: 10px; font-family: 'Work Sans'; font-size: 12px; padding: 5px; }
QLabel#stageTag { color: #3E628C; background: #E8EDF5; border-radius: 9px; padding: 5px 9px; font-size: 10px; }
QLabel#simTag { color: #9B531E; background: #F7E6BD; border-radius: 9px; padding: 5px 9px; font-size: 10px; }
QToolButton#cardHeader { border: 0; color: #40352E; background: transparent; font-size: 14px; font-weight: 600; padding: 6px 0; text-align: left; }
QScrollArea { background: transparent; border: 0; }
QScrollArea > QWidget > QWidget { background: transparent; }
QScrollBar:vertical { background: #F5EDDF; width: 14px; margin: 0; }
QScrollBar::handle:vertical { background: #D4BFA4; border-radius: 5px; min-height: 30px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QTabWidget::pane { border: 0; background: transparent; }
QTabBar::tab { color: #8A7564; background: transparent; min-height: 28px; padding: 8px 15px; border-bottom: 2px solid transparent; }
QTabBar::tab:selected { color: #CA0000; border-bottom: 2px solid #CA0000; font-weight: 600; }
QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit { background: #FFFEF4; color: #40352E; border: 1px solid #D9CBB5; border-radius: 10px; min-height: 28px; padding: 6px 8px; }
QComboBox QAbstractItemView { background: #171A20; color: #F5F2E9; selection-background-color: #B90000; selection-color: #FFFFFF; border: 1px solid #505765; outline: 0; }
QComboBox QAbstractItemView::item { min-height: 28px; padding: 5px 8px; color: #F5F2E9; background: #171A20; }
QComboBox QAbstractItemView::item:selected { background: #B90000; color: #FFFFFF; }
QComboBox QAbstractItemView::item:disabled { color: #929AA7; }
QListWidget { border: 1px solid #DFD1BE; border-radius: 12px; background: #FCF7EB; color: #5C493C; }
QListWidget::item { padding: 8px; border-bottom: 1px solid #E8DCCB; }
QListWidget::item:selected { color: #A70000; background: #F7DECD; }
QProgressBar { border: 0; border-radius: 3px; background: #EDE0CB; max-height: 5px; }
QProgressBar::chunk { background: #CA0000; border-radius: 3px; }
QPlainTextEdit { border: 1px solid #DFD1BE; border-radius: 10px; background: #FCF7EB; color: #7D6958; font-family: 'DejaVu Sans Mono'; font-size: 10px; }
QStatusBar { background: #F1E6D3; color: #907A65; border: 0; font-size: 10px; }
QCheckBox { color: #6B5849; spacing: 7px; }
QCheckBox::indicator { width: 15px; height: 15px; border: 1px solid #BEA68C; border-radius: 4px; background: #FFFEF4; }
QCheckBox::indicator:checked { background: #CA0000; border: 1px solid #CA0000; }
'''


def run_dashboard(args, pose, buffer, read_snapshot, start, *, helpers=None):
    """Run one Qt window. Only the root caller should launch this on the desktop."""
    from PySide6.QtCore import Qt, QTimer, QPointF, Signal, QRectF, QSettings, QSize
    from PySide6.QtGui import QImage, QPixmap, QPainter, QColor, QPen, QPainterPath, QFont, QPolygonF, QShortcut, QKeySequence
    from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QFrame, QLabel,
        QPushButton, QToolButton, QVBoxLayout, QHBoxLayout, QGridLayout, QScrollArea,
        QTabWidget, QComboBox, QSpinBox, QDoubleSpinBox, QListWidget, QProgressBar,
        QPlainTextEdit, QFileDialog, QCheckBox, QDialog, QSizePolicy, QStackedWidget, QLineEdit)
    from twin_motion_plan import sample_plan, plan_summary
    from twin_presets import PRESETS, ROUTES, get_preset, make_route_waypoints, RoutePreview
    from twin_odometry_view import OdometryTrail
    from twin_motion_client import MotionPlanClient
    from twin_route_library import (reference_pose, make_route_record, place_route_record,
                                    save_route, load_route, list_routes, load_interrupted_route)
    from twin_display_mode import RobotDisplay, DepthLegend
    from twin_image_presentation import rotate_image
    from twin_modality_strip import ModalityCards
    from twin_display_state import build_display_state, thermal_summary, depth_summary
    from dengo_theme import install_fonts, install_combo_palette, icon as dengo_icon, brand_pixmap
    from dengo_ui_text import ui_text, ui_title

    helpers = helpers or {}
    required = ('PlanPlayback', 'read_image_bytes', 'report_state', 'save_report')
    if any(key not in helpers for key in required):
        raise ValueError('Dashboard requires pose/report/image helpers from digital_twin_viewer')
    app = QApplication.instance() or QApplication([])
    app.setApplicationName('Dengo Robot Studio')
    install_fonts(app)
    app.setFont(QFont('Work Sans', 10))
    app.setWindowIcon(dengo_icon('dengo', 64))
    app.setStyleSheet(STYLE)
    install_combo_palette(app)

    # Presentation-only adapters. Legacy control messages retain their original
    # values so protocol checks and saved plan identities are never translated.
    class DisplayLabel(QLabel):
        def __init__(self, text='', *args):
            super().__init__(ui_text(text), *args)
        def setText(self, text):super().setText(ui_text(text))
        def setUserText(self, text):super().setText(ui_title(text))
        def setToolTip(self, text):super().setToolTip(ui_text(text))

    class DisplayButton(QPushButton):
        def __init__(self, text='', *args):super().__init__(ui_text(text).replace('&','&&'), *args)
        def setText(self, text):super().setText(ui_text(text).replace('&','&&'))
        def setToolTip(self, text):super().setToolTip(ui_text(text))

    class DisplayToolButton(QToolButton):
        def setText(self, text):super().setText(ui_text(text).replace('&','&&'))

    class DisplayComboBox(QComboBox):
        def addItem(self, text, userData=None):super().addItem(ui_text(text), userData)

    class DisplayCheckBox(QCheckBox):
        def __init__(self, text='', *args):super().__init__(ui_text(text).replace('&','&&'), *args)
        def setToolTip(self, text):super().setToolTip(ui_text(text))

    class DisplayTextEdit(QPlainTextEdit):
        def setPlainText(self, text):super().setPlainText(ui_text(text))

    def label(text='', name=None, wrap=False):
        item = DisplayLabel(text); item.setTextFormat(Qt.TextFormat.PlainText)
        if name:item.setObjectName(name)
        item.setWordWrap(wrap)
        return item

    def button(text, callback=None, name=None):
        item = DisplayButton(text)
        if name:item.setObjectName(name)
        if callback:item.clicked.connect(callback)
        return item

    class ModePages(QStackedWidget):
        def minimumSizeHint(self):
            # The hidden control sidebar must not force a tall fullscreen page.
            current=self.currentWidget()
            return current.minimumSizeHint() if current is not None else super().minimumSizeHint()

    class Card(QFrame):
        def __init__(self, title, note='', expanded=True):
            super().__init__(); self.setObjectName('card')
            layout=QVBoxLayout(self);layout.setContentsMargins(14,9,14,12);layout.setSpacing(8)
            self.header=DisplayToolButton();self.header.setObjectName('cardHeader');self.header.setText(title)
            self.header.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            self.header.setCheckable(True);self.header.setChecked(expanded)
            self.header.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
            self.header.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Fixed)
            layout.addWidget(self.header)
            self.body=QWidget();self.body_layout=QVBoxLayout(self.body);self.body_layout.setContentsMargins(0,0,0,0);self.body_layout.setSpacing(7)
            self.rows=QGridLayout();self.rows.setHorizontalSpacing(10);self.rows.setVerticalSpacing(7);self.body_layout.addLayout(self.rows)
            self.cells=[]
            self.note=label(note,'subtle',True);self.body_layout.addWidget(self.note)
            layout.addWidget(self.body);self.body.setVisible(expanded)
            self.header.toggled.connect(self.toggle)
        def toggle(self, checked):
            self.body.setVisible(checked);self.header.setArrowType(Qt.ArrowType.DownArrow if checked else Qt.ArrowType.RightArrow)
        def update_rows(self, rows):
            while len(self.cells)<len(rows):
                a,b=label('','subtle'),label('','value');b.setAlignment(Qt.AlignmentFlag.AlignRight|Qt.AlignmentFlag.AlignVCenter)
                row=len(self.cells);self.rows.addWidget(a,row,0);self.rows.addWidget(b,row,1);self.cells.append((a,b))
            for i,(a,b) in enumerate(self.cells):
                visible=i<len(rows);a.setVisible(visible);b.setVisible(visible)
                if visible:
                    row=rows[i];a.setText(str(row[0]));b.setText(str(row[1]));b.setStyleSheet('color: '+('#9B6C31' if len(row)>2 and row[2] is False else '#40352E')+';')

    class Viewport(QLabel):
        changed=Signal()
        def __init__(self, camera):
            super().__init__();self.camera=camera;self.last=None;self.image=None
            self.setAlignment(Qt.AlignmentFlag.AlignCenter);self.setMinimumSize(280,80)
            self.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Expanding)
            self.setStyleSheet('background:#000000;color:#CED4DF;border:0;')
        def show_image(self, image):
            self.image=QImage(image);self.update()
        def clear(self):
            self.image=None;super().clear();self.update()
        def paintEvent(self,event):
            if self.image is None or self.image.isNull():
                return super().paintEvent(event)
            painter=QPainter(self);painter.fillRect(self.rect(),QColor('#000000'))
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            iw,ih=self.image.width(),self.image.height()
            scale=max(self.width()/iw,self.height()/ih)
            sw,sh=self.width()/scale,self.height()/scale
            painter.drawImage(QRectF(self.rect()),self.image,QRectF((iw-sw)/2.,(ih-sh)/2.,sw,sh))
            painter.end()
        def resizeEvent(self,event):
            super().resizeEvent(event)
            self.update()
        def mousePressEvent(self,event):self.last=event.position()
        def mouseReleaseEvent(self,event):self.last=None
        def mouseMoveEvent(self,event):
            if self.last is None:return
            point=event.position();dx,dy=point.x()-self.last.x(),point.y()-self.last.y();self.last=point
            pan=(event.buttons()&Qt.MouseButton.RightButton or event.modifiers()&Qt.KeyboardModifier.ShiftModifier)
            if pan:
                angle=math.radians(self.camera.azimuth);scale=self.camera.distance/max(1,self.height())
                self.camera.lookat[0] -= dx*scale*math.sin(angle)
                self.camera.lookat[1] += dx*scale*math.cos(angle)
                self.camera.lookat[2] += dy*scale
            else:
                self.camera.azimuth-=dx*.3;self.camera.elevation=max(-85.,min(85.,self.camera.elevation-dy*.25))
            self.changed.emit()
        def wheelEvent(self,event):
            self.camera.distance=max(.7,min(50.,self.camera.distance*math.exp(-event.angleDelta().y()/1200.)))
            self.changed.emit();event.accept()

    class ImageTile(DisplayLabel):
        clicked=Signal()
        def __init__(self,title):
            super().__init__(title);self.setAlignment(Qt.AlignmentFlag.AlignCenter);self.setMinimumHeight(88)
            self.setStyleSheet('background:#F1E6D3;color:#8A7564;border-radius:6px;')
            self.setCursor(Qt.CursorShape.PointingHandCursor);self.full_image=None
        def mousePressEvent(self,event):self.clicked.emit()

    class TrailCanvas(QWidget):
        goal=Signal(float,float)
        def __init__(self):
            super().__init__();self.setMinimumHeight(100);self.live={};self.sim=[];self.goals=[];self.editable=False;self.current_sim=None
            self.transform=(0,0,60);self.zoom=1.;self.center_override=None;self.pan_last=None;self.route_origin=None;self.setCursor(Qt.CursorShape.CrossCursor)
        def points(self):
            points=[(p['x_m'],p['y_m']) for seg in self.live.get('segments',[]) for p in seg['points']]
            return points+list(self.sim)+list(self.goals)+([self.route_origin] if self.route_origin else [])
        def xy(self,x,y):
            a,b=world_to_pixel(x,y,self.transform,self.width(),self.height());return QPointF(a,b)
        def paintEvent(self,event):
            painter=QPainter(self);painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.fillRect(self.rect(),QColor('#11151B'));cx,cy,scale=plot_transform(self.points(),self.width(),self.height())
            if self.center_override is not None:
                cx,cy=self.center_override;scale=max(1.,min((self.width()-70)/2.,(self.height()-46)/2.))
            self.transform=(cx,cy,scale*self.zoom)
            cx,cy,scale=self.transform;step=grid_step(self.transform,self.width(),self.height())
            left,bottom=pixel_to_world(0,self.height(),self.transform,self.width(),self.height())
            right,top=pixel_to_world(self.width(),0,self.transform,self.width(),self.height())
            painter.setPen(QPen(QColor('#29313D'),1))
            for i in grid_indices(left,right,step):painter.drawLine(self.xy(i*step,bottom),self.xy(i*step,top))
            for i in grid_indices(bottom,top,step):painter.drawLine(self.xy(left,i*step),self.xy(right,i*step))
            def line(points,color,width=2):
                if not points:return
                path=QPainterPath(self.xy(*points[0]))
                for p in points[1:]:path.lineTo(self.xy(*p))
                painter.setPen(QPen(QColor(color),width));painter.drawPath(path)
            for seg in self.live.get('segments',[]):line([(p['x_m'],p['y_m']) for p in seg['points']],'#86ADDF',2.2)
            line(self.sim,'#FFD166',2.5)
            if self.goals:
                route=([self.route_origin] if self.route_origin else [])+list(self.goals)
                painter.setPen(QPen(QColor('#FFD166'),1.5,Qt.PenStyle.DashLine));path=QPainterPath(self.xy(*route[0]))
                for p in route[1:]:path.lineTo(self.xy(*p))
                painter.drawPath(path)
                for i,p in enumerate(self.goals):
                    pos=self.xy(*p);painter.setPen(QPen(QColor('#CA0000'),1));painter.setBrush(QColor('#F7E2D3'));painter.drawEllipse(pos,8,8)
                    painter.setPen(QColor('#B30000'));painter.drawText(QRectF(pos.x()-8,pos.y()-8,16,16),Qt.AlignmentFlag.AlignCenter,str(i+1))
            def robot(current,color):
                if not current:return
                p=self.xy(current['x_m'],current['y_m']);yaw=current.get('yaw_rad',0.)
                painter.setBrush(QColor(color));painter.setPen(QPen(QColor('#ffffff'),1.5))
                coords=[(12,0),(-8,7),(-5,0),(-8,-7)]
                points=[QPointF(p.x()+x*math.cos(yaw)+y*math.sin(yaw),p.y()-x*math.sin(yaw)+y*math.cos(yaw)) for x,y in coords]
                painter.drawPolygon(QPolygonF(points))
            robot(self.live.get('current'),'#86ADDF');robot(self.current_sim,'#FFD166')
            painter.setPen(QColor('#AEB9C9'));painter.setFont(QFont('Work Sans',9))
            painter.drawText(10,self.height()-9,f'GRID {step:g} m  ·  LOCAL X / Y')
            if self.editable:painter.drawText(10,18,'CLICK TO ADD WAYPOINTS · LOCAL PREVIEW ONLY')
            painter.end()
        def mousePressEvent(self,event):
            if event.button() in (Qt.MouseButton.RightButton,Qt.MouseButton.MiddleButton) or (event.button()==Qt.MouseButton.LeftButton and not self.editable):
                self.freeze_view();self.pan_last=event.position()
            elif self.editable and event.button()==Qt.MouseButton.LeftButton:
                x,y=pixel_to_world(event.position().x(),event.position().y(),self.transform,self.width(),self.height());self.goal.emit(x,y)
        def mouseMoveEvent(self,event):
            if self.pan_last is not None:
                point=event.position();dx,dy=point.x()-self.pan_last.x(),point.y()-self.pan_last.y();self.pan_last=point
                cx,cy=self.center_override;scale=max(1e-9,self.transform[2]);self.center_override=(cx-dx/scale,cy+dy/scale);self.update()
        def mouseReleaseEvent(self,event):self.pan_last=None
        def wheelEvent(self,event):
            self.zoom_by(math.exp(event.angleDelta().y()/600.),event.position());event.accept()
        def freeze_view(self):
            if self.center_override is None:
                cx,cy,scale=self.transform;self.center_override=(cx,cy)
                base=max(1.,min((self.width()-70)/2.,(self.height()-46)/2.))
                self.zoom=scale/base
        def zoom_by(self,factor,anchor=None):
            self.freeze_view()
            if anchor is None:anchor=QPointF(self.width()/2.,self.height()/2.)
            base=max(1.,min((self.width()-70)/2.,(self.height()-46)/2.))
            old_scale=max(1e-9,base*self.zoom);old_zoom=self.zoom
            self.zoom=max(.02,min(40.,old_zoom*factor));new_scale=base*self.zoom
            dx,dy=anchor.x()-self.width()/2.,anchor.y()-self.height()/2.
            cx,cy=self.center_override
            self.center_override=(cx+dx/old_scale-dx/new_scale,cy-dy/old_scale+dy/new_scale)
            self.update()
        def focus_current(self):
            current=self.current_sim or self.live.get('current') or {}
            if finite(current.get('x_m')) and finite(current.get('y_m')):
                self.center_override=(current['x_m'],current['y_m']);self.zoom=1.;self.update()
        def fit(self):
            self.center_override=None;self.zoom=1.;self.update()
        def fit_route(self):
            points=(([self.route_origin] if self.route_origin else [])+list(self.goals)) if self.goals else list(self.sim)
            if not points:
                self.focus_current();return
            cx,cy,scale=plot_transform(points,self.width(),self.height())
            self.center_override=(cx,cy)
            self.zoom=scale/max(1.,min((self.width()-70)/2.,(self.height()-46)/2.))
            self.update()

    class Window(QMainWindow):
        def __init__(self):
            super().__init__();self.setWindowTitle(ui_text('Dengo · Robot Studio'))
            rect=app.primaryScreen().availableGeometry();self.resize(min(1760,rect.width()-50),min(970,rect.height()-50));self.setMinimumSize(960,600)
            self.mode='live';self.snapshot=None;self.last_status={};self.outside=[];self.outside_seen=set();self.count=0;self.last_read=0.;self.last_cards=0.;self.last_render=0.;self.last_tick=time.monotonic()
            self.preview_kind=None;self.preview_elapsed=0.;self.preview_playing=False;self.preview_plan=None;self.plan_loader=None;self.route=None;self.frozen_snapshot=None;self.frozen_mapping=None;self.sim_frame=buffer.frame();self.sim_trace=[];self.goals=[];self.error=None;self.closed=False;self.image_versions={};self.image_cache={};self.screenshot_done=False;self.preview_reference_observed=False
            self.trail=OdometryTrail(max_points=1200);self.odom=self.trail.summary()
            self.camera=pose.mj.MjvCamera();self.camera.lookat[:]=[0,0,.88];self.camera.distance=2.85;self.camera.azimuth=135;self.camera.elevation=-12
            self.option=pose.mj.MjvOption();self.option.geomgroup[3]=0
            self.renderer=None
            self.last_pose_frame=None;self.pose_render_pending=True
            self.performance=FrameTimings()
            self.facility=None
            self.welfare=None;self.welfare_tab_index=None;self.welfare_error=None
            self.welfare_display_active=False;self.welfare_display_restore=None
            self.display_active=False;self.previous_geometry=None;self.previous_maximized=False
            settings_path=helpers.get('display_settings_path',Path.home()/'.config/svtrobo/twin-display.ini')
            self.display_settings=QSettings(str(settings_path),QSettings.Format.IniFormat)
            self.camera_preview_enabled=self.display_settings.value('camera/preview_enabled',True,type=bool)
            self.social_state={};self.social_input={};self.display_state={}
            self.display_camera=pose.mj.MjvCamera();self.display_camera.lookat[:]=[0,0,.88]
            self.display_camera.distance=2.85;self.display_camera.azimuth=135;self.display_camera.elevation=-12
            self.trial_client=helpers.get('motion_client') if 'motion_client' in helpers else MotionPlanClient()
            self.trial_status={};self.trial_local_message='';self.trial_requests=[];self.last_trial_read=0.
            self.current_proposal=None;self.compiled_program=None;self.compiled_key=None;self.await_preview_render=None;self.program_sampler=helpers.get('preview_program')
            self.route_reference_snapshot=None;self.route_template_id=None;self.ui_ready=False;self.last_execution_history=None;self.program_planned_trace=[]
            self.route_library_dir=Path(helpers.get('route_library_dir',Path.home()/'.local/share/svtrobo/routes'))
            self.engineer_voice=None;self.engineer_voice_error=None
            self._voice_preview_id=''
            self._voice_preview_failure_id=None
            try:
                if 'engineer_voice_factory' in helpers:
                    voice_factory=helpers['engineer_voice_factory']
                else:
                    from engineer_voice import EngineerVoice
                    voice_factory=EngineerVoice
                if voice_factory is not None:
                    self.engineer_voice=voice_factory(self,
                        settings_path=helpers.get('engineer_voice_settings_path'),
                        enabled_default=helpers.get('engineer_voice_enabled',True))
            except Exception as exc:self.engineer_voice_error=str(exc)[:200]
            self.build_ui()
            self.fullscreen_shortcut=QShortcut(QKeySequence('F11'),self)
            self.fullscreen_shortcut.activated.connect(self.toggle_selected_display)
            self.exit_display_shortcut=QShortcut(QKeySequence('Escape'),self)
            self.exit_display_shortcut.activated.connect(self.exit_selected_display)
            self.ui_ready=True
            # Fixed render size; resizing the Qt window never recompiles a model/context.
            pose.model.vis.global_.offwidth=960
            pose.model.vis.global_.offheight=640
            pose.model.vis.quality.shadowsize=1024
            # Facility has its own large CAD scene. Never upload both meshes to
            # two GL contexts when only one can be displayed.
            if getattr(args,'scenario','studio')=='studio':self.ensure_studio_renderer()
            from animalroom_workspace import FacilityWorkspace
            self.facility=FacilityWorkspace(self,pose,loader=helpers.get('facility_loader'),
                planner=helpers.get('facility_planner'),result_dir=helpers.get('facility_results'),
                snapshot_reader=lambda:read_snapshot(args.telemetry_dir,args.mapping),
                image_reader=helpers.get('read_image_bytes'),telemetry_dir=args.telemetry_dir)
            self.set_camera_preview(self.camera_preview_enabled,persist=False)
            # Append after Facility so existing navigation indices remain stable.
            # Welfare receives no motion client or mission callbacks. The mirror
            # reads only existing thermal telemetry, never a camera/control handle.
            welfare_page=QWidget();welfare_layout=QVBoxLayout(welfare_page)
            welfare_layout.setContentsMargins(0,0,0,0);welfare_layout.setSpacing(6)
            welfare_scroll=QScrollArea();welfare_scroll.setWidgetResizable(True)
            welfare_layout.addWidget(welfare_scroll,1)
            try:
                from welfare_media_ui import WelfarePanel
                self.welfare=WelfarePanel(self,session=helpers.get('welfare_session'),
                    state_dir=helpers.get('welfare_state_dir'),
                    backend_factory=helpers.get('welfare_backend_factory'),
                    telemetry_dir=args.telemetry_dir,
                    mirror_factory=helpers.get('welfare_mirror_factory'))
                welfare_scroll.setWidget(self.welfare)
                welfare_layout.addWidget(self.welfare.take_transport())
                self.pages.addWidget(self.welfare.presentation)
                self.welfare.presentation_requested.connect(lambda:self.set_welfare_presentation(True))
                self.welfare.presentation.exit_requested.connect(lambda:self.set_welfare_presentation(False))
            except Exception as exc:
                self.welfare_error=str(exc)
                unavailable=QLabel('Welfare player unavailable\n'+str(exc))
                unavailable.setWordWrap(True);welfare_scroll.setWidget(unavailable)
            self.welfare_tab_index=self.tabs.addTab(welfare_page,'Welfare')
            self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(30)
            scenario=getattr(args,'scenario','studio')
            if scenario!='studio':QTimer.singleShot(0,lambda:self.facility.select_scene(scenario))
            if getattr(args,'welfare',False):QTimer.singleShot(0,lambda:self.select_tab(4))
            if helpers.get('on_window_ready'):QTimer.singleShot(0,lambda:helpers['on_window_ready'](self))
            if args.duration_s:QTimer.singleShot(max(1,int(args.duration_s*1000)),self.close)
        def _voice_call(self, method, *values, **fields):
            """Optional, output-only UI observer; failure cannot change execution."""
            if getattr(self,'engineer_voice',None) is None:return None
            try:return getattr(self.engineer_voice,method)(*values,**fields)
            except Exception as exc:
                self.engineer_voice_error=str(exc)[:200]
                return None
        @staticmethod
        def _voice_execution_id(request):
            request=dict_value(request)
            return ':'.join(str(value or '') for value in (
                request.get('boot_id'),request.get('session_id'),
                request.get('target_request_id') or request.get('request_id')))
        def _voice_preview_failed(self, run_id=None):
            run_id=self._voice_preview_id if run_id is None else str(run_id)
            if run_id==self._voice_preview_failure_id:return
            self._voice_preview_failure_id=run_id
            self._voice_call('notify','preview_failed',context='planning',run_id=run_id)
        def build_ui(self):
            self.pages=ModePages();self.setCentralWidget(self.pages)
            workspace=QWidget();workspace.setObjectName('workspace');self.pages.addWidget(workspace)
            self.robot_display=RobotDisplay();self.pages.addWidget(self.robot_display)
            self.robot_display.exit_requested.connect(lambda:self.set_presentation(False))
            self.robot_display.stop_requested.connect(self.stop_current_plan)
            outer=QVBoxLayout(workspace);outer.setContentsMargins(0,0,0,0);outer.setSpacing(0)
            top=QFrame();top.setObjectName('topbar');top.setFixedHeight(86);bar=QHBoxLayout(top);bar.setContentsMargins(18,12,18,12);bar.setSpacing(18)
            logo=label('','logo');logo.setPixmap(brand_pixmap(132));logo.setFixedSize(132,54);bar.addWidget(logo)
            titles=QVBoxLayout();titles.setSpacing(3);titles.addWidget(label('Innostar Animal Care','brand'));titles.addWidget(label('Robot state · Route planning · Simulation','topSub'));bar.addLayout(titles);bar.addStretch()
            self.live_button=button('现场镜像',lambda:self.set_mode('live'),'mode');self.sim_button=button('仿真预览',lambda:self.set_mode('sim'),'mode')
            for b in (self.live_button,self.sim_button):b.setCheckable(True);bar.addWidget(b)
            self.fullscreen_button=button('Display  F11',self.show_selected_display,'mode');self.fullscreen_button.setIcon(dengo_icon('fullscreen',16,'ink'));bar.addWidget(self.fullscreen_button)
            self.live_button.setChecked(True);self.connection=label('等待数据','pill');bar.addWidget(self.connection);outer.addWidget(top)
            body=QHBoxLayout();body.setContentsMargins(0,0,0,0);body.setSpacing(0);outer.addLayout(body,1)
            rail=QFrame();rail.setObjectName('rail');rail.setFixedWidth(92);rl=QVBoxLayout(rail);rl.setContentsMargins(8,20,8,16);rl.setSpacing(12)
            self.nav_buttons=[]
            for index,(title,symbol) in enumerate((('Plan','route'),('Observe','activity'),('Actions','hand'),('Facility','map'),('Welfare','play'))):
                b=DisplayToolButton();b.setText(title);b.setObjectName('railButton');b.setIcon(dengo_icon(symbol,26,'red'));b.setIconSize(QSize(26,26));b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon);b.setCheckable(True);b.setMinimumSize(74,72);b.clicked.connect(lambda checked=False,i=index:self.select_tab(i));rl.addWidget(b);self.nav_buttons.append(b)
            self.nav_buttons[0].setChecked(True);rl.addStretch();rail_note=label('ROBOT\nWORKSPACE','topSub');rail_note.setAlignment(Qt.AlignmentFlag.AlignCenter);rl.addWidget(rail_note);body.addWidget(rail)
            main=QHBoxLayout();main.setContentsMargins(18,17,18,16);main.setSpacing(16);body.addLayout(main,1)
            center=QVBoxLayout();center.setSpacing(13);main.addLayout(center,1)
            stage=QFrame();stage.setObjectName('stagePanel');sl=QVBoxLayout(stage);sl.setContentsMargins(0,0,0,0);sl.setSpacing(0)
            sh=QHBoxLayout();sh.setContentsMargins(14,10,14,10);sh.setSpacing(7);sh.addWidget(label('Robot pose','section'));self.stage_tag=label('实时镜像 · 候选映射','stageTag');sh.addWidget(self.stage_tag);sh.addStretch()
            self.facility_view=QComboBox()
            for title,key in (('Follow / inspect','auto'),('Orbit view','orbit'),('Robot camera','camera'),('Room overview','overview')):self.facility_view.addItem(title,key)
            self.facility_view.currentIndexChanged.connect(self.facility_camera_changed)
            self.facility_view.setToolTip('Simulation camera only; estimated CAD mounting')
            self.facility_view.setVisible(False);sh.addWidget(self.facility_view)
            self.camera_preview_toggle=DisplayCheckBox('Camera preview')
            self.camera_preview_toggle.setObjectName('cameraPreviewToggle')
            self.camera_preview_toggle.setChecked(self.camera_preview_enabled)
            self.camera_preview_toggle.setToolTip('Pause Studio RGB / depth / thermal previews and image decoding. Shared sensor acquisition, safety telemetry and Welfare remain active.')
            self.camera_preview_toggle.toggled.connect(self.set_camera_preview)
            sh.addWidget(self.camera_preview_toggle)
            self.follow=DisplayCheckBox('Follow');self.follow.setToolTip('Follow the robot with the camera');sh.addWidget(self.follow)
            for title,callback,symbol in (('Reset view',self.reset_camera,'reset'),('Capture',self.save_screenshot,'camera')):
                control=button('',callback);control.setIcon(dengo_icon(symbol,18));control.setToolTip(ui_text(title));control.setFixedWidth(42);sh.addWidget(control)
            sl.addLayout(sh)
            self.viewport=Viewport(self.camera);self.viewport.changed.connect(self.camera_changed);sl.addWidget(self.viewport,1)
            hint=QHBoxLayout();hint.addWidget(label('拖动旋转  ·  右键平移  ·  滚轮缩放','subtle'));hint.addStretch();self.pose_hint=label('等待关节数据','subtle');hint.addWidget(self.pose_hint);
            for i in range(hint.count()):
                if hint.itemAt(i).widget():hint.itemAt(i).widget().hide()
            deck=QHBoxLayout();deck.setContentsMargins(12,8,12,8);self.play_button=button('Preview',self.prepare_current_plan,'primary');self.play_button.setToolTip('Preview and validate the current plan');deck.addWidget(self.play_button);self.pause_button=button('Pause',self.pause_preview);deck.addWidget(self.pause_button);deck.addWidget(button('Live',lambda:self.set_mode('live')))
            for i in range(deck.count()):deck.itemAt(i).widget().setStyleSheet('min-height:18px;padding:7px 11px;font-size:11px;')
            self.progress=QProgressBar();self.progress.setRange(0,1000);self.progress.setTextVisible(False);deck.addWidget(self.progress,1);self.progress_label=label('未播放','subtle');deck.addWidget(self.progress_label);sl.addLayout(deck);center.addWidget(stage,1)
            bottom=QWidget();self.bottom_panel=bottom;bottom.setFixedHeight(self.strip_height())
            bottom_row=QHBoxLayout(bottom);bottom_row.setContentsMargins(0,0,0,0);bottom_row.setSpacing(8)
            self.modality_cards=ModalityCards(self)
            bottom_row.addWidget(self.modality_cards.rgb,1);bottom_row.addWidget(self.modality_cards.thermal,1)
            odom_frame=QFrame();odom_frame.setObjectName('mapPanel');odom_frame.setMinimumWidth(0);odom_frame.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Expanding)
            ol=QVBoxLayout(odom_frame);self.map_card_layout=ol;ol.setContentsMargins(7,7,7,7);ol.setSpacing(3)
            oh=QHBoxLayout();oh.setSpacing(3);oh.addWidget(label('Map & Route','section'));oh.addStretch()
            expand=button('',self.expand_map);expand.setIcon(dengo_icon('expand',14,'on_dark'));expand.setToolTip('Expand route map');expand.setFixedSize(24,23);expand.setStyleSheet('padding:0;min-height:0;background:#22262E;border:0;');oh.addWidget(expand);ol.addLayout(oh)
            self.odom_quality=label('等待数据','subtle');self.odom_quality.hide()
            self.map=TrailCanvas();self.map.setMinimumSize(60,50);self.map.goal.connect(self.add_goal)
            self.map_pages=QStackedWidget();self.map_pages.setMinimumSize(0,50);self.map_pages.addWidget(self.map);ol.addWidget(self.map_pages,1)
            self.map_placeholder=label('Map expanded','subtle');self.map_placeholder.setAlignment(Qt.AlignmentFlag.AlignCenter);self.map_placeholder.hide();ol.addWidget(self.map_placeholder,1)
            tools=QHBoxLayout();tools.setSpacing(3)
            for title,action,values in (('−','zoom_by',(.7,)),('+','zoom_by',(1/.7,)),('Route','fit_route',())):
                control=button(title,lambda checked=False,a=action,v=values:self.map_action(a,*v))
                control.setStyleSheet('min-height:15px;padding:3px 5px;font-size:10px;background:#22262E;color:#F5F2E9;border:1px solid #343A44;border-radius:5px;');tools.addWidget(control,1)
            ol.addLayout(tools)
            self.map_caption=label('Waiting for pose','subtle',True);self.map_caption.setStyleSheet('font-size:9px;color:#ACB4C1;');self.map_caption.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Preferred);ol.addWidget(self.map_caption)
            self.metrics={}
            for key in ('x','y','yaw','path'):
                value=label('—','metric');value.setParent(odom_frame);value.hide();self.metrics[key]=value
            self.sim_metric=label('现场里程是局部估计\n不等于世界定位','subtle');self.sim_metric.setParent(odom_frame);self.sim_metric.hide()
            self.map_dialog=None;self.last_strip_refresh=0.
            bottom_row.addWidget(odom_frame,1);bottom_row.addWidget(self.modality_cards.depth,1);bottom_row.addWidget(self.modality_cards.ranges,1)
            center.addWidget(bottom,0)
            side=QWidget();side.setFixedWidth(420);side_layout=QVBoxLayout(side);side_layout.setContentsMargins(0,0,0,0);side_layout.setSpacing(8)
            self.build_operator_deck(side_layout)
            self.tabs=QTabWidget();self.tabs.currentChanged.connect(self.tab_changed);side_layout.addWidget(self.tabs,1);main.addWidget(side)
            voice_panel=self._voice_call('panel')
            if voice_panel is not None:side_layout.addWidget(voice_panel)
            overview=QScrollArea();overview.setWidgetResizable(True);holder=QWidget();cards=QVBoxLayout(holder);cards.setContentsMargins(0,5,6,0);cards.setSpacing(10)
            self.build_trial_card(cards)
            self.arms=Card('双臂  /  14 关节','角度来自真机反馈；模型方向与零位仍有候选项。');cards.addWidget(self.arms)
            self.hands=Card('灵巧手  /  双 O6','0–255 为设备原始通道；可视化转换仍待实物标定。');cards.addWidget(self.hands)
            self.chassis=Card('底盘与升降','车轮相位未知；升降显示原始转数，不推算米。');cards.addWidget(self.chassis)
            self.vision=Card('RGB、深度与 IMU','深度为双目估计，未接入避障。');cards.addWidget(self.vision)
            images=QHBoxLayout();self.images={};self.vision_image_labels={}
            for eye,title in (('left','左眼 RGB'),('depth','深度 · CPU')):
                cell=QVBoxLayout();caption=label(title,'subtle');cell.addWidget(caption);self.vision_image_labels[eye]=caption
                tile=ImageTile(title);tile.clicked.connect(lambda e=eye:self.show_camera(e));cell.addWidget(tile);self.images[eye]=tile
                if eye=='depth':
                    self.depth_legend=DepthLegend();cell.addWidget(self.depth_legend)
                else:cell.addSpacing(28)
                images.addLayout(cell,1)
            self.vision.body_layout.insertLayout(0,images)
            self.thermal=Card('热红外  /  Tiny-1C','等待热像与设备温度反馈');cards.addWidget(self.thermal)
            tile=ImageTile('等待热红外图像');tile.clicked.connect(lambda:self.show_camera('thermal'))
            tile.setMinimumHeight(150);self.images['thermal']=tile;self.thermal.body_layout.insertWidget(0,tile)
            self.ranges=Card('四向测距','方向未确认 · 不作为已验证避障依据');cards.addWidget(self.ranges)
            self.raw=Card('高级数据与来源',expanded=False);self.raw_text=QPlainTextEdit();self.raw_text.setReadOnly(True);self.raw_text.setMinimumHeight(240);self.raw.body_layout.addWidget(self.raw_text);cards.addWidget(self.raw);cards.addStretch();overview.setWidget(holder);self.tabs.addTab(overview,'Overview')
            self.build_actions();self.build_routes()
            self.tabs.blockSignals(True)
            home=self.tabs.widget(2);self.tabs.removeTab(2);self.tabs.insertTab(0,home,'Plan')
            self.tabs.setCurrentIndex(0);self.tabs.blockSignals(False);self.tab_changed(0)
            self.notice=label('模型动画不会自动执行；真机仅执行上方同一哈希、通过后台校验的当前计划。','warning',True);self.notice.setMaximumHeight(44);self.operator_layout.addWidget(self.notice)
            self.statusBar().showMessage(ui_text('DENGO  /  Live telemetry · Whole-body model · Waiting for fresh feedback'))
        def show_selected_display(self):
            if self.welfare is not None and self.tabs.currentIndex()==self.welfare_tab_index:
                self.set_welfare_presentation(True)
            else:self.set_presentation(True)
        def toggle_selected_display(self):
            if self.welfare_display_active:self.set_welfare_presentation(False)
            elif self.display_active:self.set_presentation(False)
            else:self.show_selected_display()
        def exit_selected_display(self):
            if self.welfare_display_active:self.set_welfare_presentation(False)
            elif self.display_active:self.set_presentation(False)
        def set_welfare_presentation(self,enabled):
            """Media in this Studio window; never change robot/preview authority."""
            enabled=bool(enabled)
            if self.welfare is None or enabled==self.welfare_display_active:return
            if enabled:
                if self.map_dialog is not None:self.map_dialog.close()
                self.welfare_display_restore=(self.pages.currentWidget(),self.saveGeometry(),
                    self.isMaximized(),self.isFullScreen(),self.statusBar().isVisible())
                self.welfare.set_presentation_active(True)
                self.welfare_display_active=True
                self.pages.setCurrentWidget(self.welfare.presentation)
                self.statusBar().hide();self.showFullScreen();self.welfare.presentation.setFocus()
            else:
                # Clear first so an optional player's exit signal cannot recurse.
                self.welfare_display_active=False
                try:self.welfare.stop('presentation_exit')
                except Exception as exc:self.welfare_error='Player exit: '+str(exc)
                previous,geometry,maximized,fullscreen,status_visible=self.welfare_display_restore
                self.pages.setCurrentWidget(previous)
                self.welfare.set_presentation_active(False)
                self.statusBar().setVisible(status_visible)
                if fullscreen:self.showFullScreen()
                else:
                    self.showNormal();self.restoreGeometry(geometry)
                    if maximized:self.showMaximized()
                self.welfare_display_restore=None
                self.last_render=0.
                if self.facility is not None:self.facility.last_render=0.
        def set_presentation(self,enabled,*,persist=True):
            """Switch presentation only. No prepare/execute/stop request is sent."""
            if self.welfare_display_active:
                self.set_welfare_presentation(False)
                if not enabled:return
            facility_active=self.facility is not None and self.facility.active
            enabled=bool(enabled)
            if enabled==self.display_active:return
            if enabled:
                if self.map_dialog is not None:self.map_dialog.close()
                self.previous_geometry=self.saveGeometry();self.previous_maximized=self.isMaximized()
                if self.await_preview_render is not None:
                    self.compiled_key=None;self.await_preview_render=None
                if not facility_active:self.set_mode('live')
                self.display_active=True;self.pages.setCurrentWidget(self.robot_display)
                self.setMinimumSize(960,600);self.pages.updateGeometry()
                self.statusBar().hide();self.showFullScreen()
                self.refresh_display();self.robot_display.setFocus()
            else:
                self.display_active=False;self.pages.setCurrentIndex(0)
                self.statusBar().show();self.showNormal()
                if self.previous_geometry is not None:self.restoreGeometry(self.previous_geometry)
                if self.previous_maximized:self.showMaximized()
                if not facility_active:self.set_mode('live')
                else:self.facility.last_render=0.
            self.last_render=0.
            if persist:
                self.display_settings.setValue('display/fullscreen',enabled);self.display_settings.sync()
        def resizeEvent(self,event):
            super().resizeEvent(event)
            if hasattr(self,'bottom_panel'):
                self.bottom_panel.setFixedHeight(self.strip_height())
        def strip_height(self):
            return max(180,min(260,round((self.width()-596)/5.+18)))
        def measured_strip_visible(self):
            return bool(not self.display_active and not self.isMinimized() and self.bottom_panel.isVisible())
        def update_measured_strip(self,snapshot,images):
            self.modality_cards.set_measured(snapshot,images if self.camera_preview_enabled else {})
        def set_camera_preview(self,enabled,*,persist=True):
            """Local display policy; no camera handles, services or robot writes."""
            self.camera_preview_enabled=bool(enabled)
            self.camera_preview_toggle.blockSignals(True)
            self.camera_preview_toggle.setChecked(self.camera_preview_enabled)
            self.camera_preview_toggle.blockSignals(False)
            self.image_cache,self.image_versions={},{}
            self.modality_cards.set_camera_preview(self.camera_preview_enabled)
            self.robot_display.set_camera_preview(self.camera_preview_enabled)
            for tile in self.images.values():
                tile.full_image=None;tile.clear();tile.setEnabled(self.camera_preview_enabled)
                tile.setText('Waiting for current frame' if self.camera_preview_enabled else 'Camera preview off')
            self.vision_image_labels['left'].setText('MONO RGB' if self.camera_preview_enabled else 'MONO RGB · PREVIEW OFF')
            self.vision_image_labels['depth'].setText('DEPTH' if self.camera_preview_enabled else 'DEPTH · PREVIEW OFF')
            item=self.facility_view.model().item(self.facility_view.findData('camera'))
            if item is not None:item.setEnabled(self.camera_preview_enabled)
            if not self.camera_preview_enabled and self.facility_view.currentData()=='camera':
                self.facility_view.setCurrentIndex(self.facility_view.findData('orbit'))
            if self.facility is not None:self.facility.set_camera_preview(self.camera_preview_enabled)
            self.last_render=0.;self.last_strip_refresh=0.
            if persist:
                self.display_settings.setValue('camera/preview_enabled',self.camera_preview_enabled)
                self.display_settings.sync()
        def refresh_map_caption(self):
            measured_facility=(self.facility is not None and self.facility.active and
                               self.facility.execution.physical_display)
            source=('ALIGNED ODOM' if measured_facility else
                    'SIM' if self.facility is not None and self.facility.active or self.mode=='sim' else 'LOCAL ODOM')
            caption=f"{source} · {self.metrics['path'].text()} m\nX {self.metrics['x'].text()} / Y {self.metrics['y'].text()}"
            if self.map_caption.text()!=caption:self.map_caption.setText(caption)
            details=f"{self.sim_metric.text()}\nHeading {self.metrics['yaw'].text()}° · Travel {self.metrics['path'].text()} m"
            if source=='LOCAL ODOM':details+='\n'+self.odom_quality.text()
            if self.map_caption.toolTip()!=details:self.map_caption.setToolTip(details)
            if self.map_dialog is not None and self.map_dialog_note.text()!=details:self.map_dialog_note.setText(details)
        def expand_map(self):
            if self.map_dialog is not None:
                self.map_dialog.raise_();self.map_dialog.activateWindow();return
            dialog=QDialog(self);self.map_dialog=dialog;dialog.setWindowTitle('Odometry & Route');dialog.resize(780,680)
            dialog.setStyleSheet('QDialog { background:#101419; } QLabel { color:#E8EEF6; }')
            layout=QVBoxLayout(dialog);row=QHBoxLayout();row.addWidget(label('Odometry & Route','section'));row.addStretch()
            for title,action,values in (('−','zoom_by',(.7,)),('+','zoom_by',(1/.7,)),('Route','fit_route',()),('Robot','focus_current',()),('All','fit_view',())):
                row.addWidget(button(title,lambda checked=False,a=action,v=values:self.map_action(a,*v)))
            layout.addLayout(row);layout.addWidget(self.map_pages,1);self.map_placeholder.show()
            self.map_dialog_note=label('','subtle',True);layout.addWidget(self.map_dialog_note);layout.addWidget(button('Close',dialog.close))
            def restore_map(*_):
                self.map_card_layout.insertWidget(1,self.map_pages,1);self.map_placeholder.hide();self.map_dialog=None;dialog.deleteLater()
            dialog.finished.connect(restore_map);self.refresh_map_caption();dialog.show()
        def refresh_display(self):
            if self.facility is not None and self.facility.active:
                return self.facility.refresh_presentation()
            self.display_state=build_display_state(self.snapshot or {},self.odom,
                self.trial_status,self.current_proposal,self.social_state,self.social_input)
            self.robot_display.set_data(self.display_state,
                images=self.image_cache)
        def build_operator_deck(self,layout):
            panel=QFrame();self.operator_panel=panel;panel.setObjectName('panel');deck=QVBoxLayout(panel);deck.setContentsMargins(12,10,12,10);deck.setSpacing(6)
            self.plan_title=label('请选择动作或路线','section',True);self.plan_title.setFixedHeight(40);self.plan_title.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Fixed);deck.addWidget(self.plan_title)
            self.trial_preview_status=label('模型预览：等待当前计划','previewReadiness',True);deck.addWidget(self.trial_preview_status)
            self.trial_execution_status=label('真机执行：接口未就绪','executionReadiness',True);self.trial_execution_status.setFixedHeight(38);self.trial_execution_status.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Fixed);deck.addWidget(self.trial_execution_status)
            row=QHBoxLayout();self.trial_preview_button=button('预览校验',self.prepare_current_plan,'primary');row.addWidget(self.trial_preview_button)
            self.trial_execute_button=button('真机执行',self.execute_current_plan,'executeOnce');self.trial_execute_button.setEnabled(False);row.addWidget(self.trial_execute_button)
            self.trial_stop_button=button('停止计划',self.stop_current_plan,'stopTrial');row.addWidget(self.trial_stop_button)
            for control,symbol,color in ((self.trial_preview_button,'eye','surface'),(self.trial_execute_button,'play','surface'),(self.trial_stop_button,'stop','red')):
                control.setIcon(dengo_icon(symbol,17,color));control.setIconSize(QSize(17,17))
            for b in (self.trial_preview_button,self.trial_execute_button,self.trial_stop_button):b.setMinimumHeight(52);b.setStyleSheet('min-height:36px;font-size:15px;')
            deck.addLayout(row);self.operator_layout=deck;layout.addWidget(panel)
        def refresh_route_tiles(self):
            while self.route_tile_layout.count():
                item=self.route_tile_layout.takeAt(0)
                if item.widget():item.widget().hide();item.widget().deleteLater()
            self.route_tiles={}
            entries=[(('template',r['id']),r['title']) for r in ROUTES]
            entries += [(('saved',str(path)),name) for name,path in list_routes(self.route_library_dir)]
            for index,(key,title) in enumerate(entries):
                shown=ui_title(title) if key[0]=='template' else title
                short=shown if len(shown)<=24 else shown[:23]+'…'
                tile=button('',
                    lambda checked=False,k=key:self.select_route_tile(k),'routeTile')
                QPushButton.setText(tile,('TEMPLATE\n' if key[0]=='template' else 'SAVED\n')+short.replace('&','&&'))
                QPushButton.setToolTip(tile,shown);tile.setCheckable(True);tile.setChecked(key==self.selected_route_tile)
                tile.setMinimumSize(0,64);tile.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Fixed)
                self.route_tile_layout.addWidget(tile,index//2,index%2);self.route_tiles[key]=tile
        def select_route_tile(self,key):
            try:
                self.route_edit_ready()
                kind,value=key
                if kind=='template':
                    self.route_combo.setCurrentIndex(self.route_combo.findData(value))
                    accepted=self.make_route()
                else:
                    self.saved_routes.setCurrentIndex(self.saved_routes.findData(value))
                    accepted=self.load_saved_route()
                if accepted:self.selected_route_tile=key
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
            finally:
                for candidate,tile in self.route_tiles.items():tile.setChecked(candidate==self.selected_route_tile)
        def refresh_map_editable(self):
            self.map.editable=(self.mode=='sim' and self.tabs.currentIndex()==0
                               and self.route_editor.header.isChecked())
            self.map.update()
        def build_trial_card(self,layout):
            self.trial_card=Card('执行详情与校验原因',expanded=False)
            self.trial_blocker_text=DisplayTextEdit();self.trial_blocker_text.setObjectName('executionBlockers');self.trial_blocker_text.setReadOnly(True);self.trial_blocker_text.setFixedHeight(64);self.trial_blocker_text.setVisible(False);self.trial_card.body_layout.insertWidget(0,self.trial_blocker_text)
            self.trial_state_label=label('后台未连接','subtle',True);self.trial_card.body_layout.insertWidget(1,self.trial_state_label)
            self.trial_range_policy=label(range_policy_display({})['summary'],'subtle',True);self.trial_card.body_layout.insertWidget(2,self.trial_range_policy)
            self.trial_progress=QProgressBar();self.trial_progress.setRange(0,1000);self.trial_progress.setTextVisible(False);self.trial_card.body_layout.addWidget(self.trial_progress)
            self.trial_model_capability=label(MODEL_CAPABILITY_NOTE,'subtle',True);self.trial_card.body_layout.addWidget(self.trial_model_capability);layout.addWidget(self.trial_card)
        def select_current_proposal(self,proposal):
            try:
                if self.trial_client:self.trial_client.select(proposal)
                self.current_proposal=copy.deepcopy(proposal);self.compiled_program=None;self.compiled_key=None;self.await_preview_render=None;self.program_planned_trace=[]
                self.stop_preview();self.plan_title.setUserText(proposal['source']['title']);self.trial_local_message='计划已更新，请预览并校验。';self.trial_execute_button.setEnabled(False)
                self.notice.setText('当前计划已变化，旧执行票据已撤销；尚未提交真机执行。')
                return True
            except (OSError,ValueError,TypeError,KeyError) as exc:self.show_error(exc);return False
        def invalidate_program_preview(self,*,invalidate_client=True):
            if self.trial_client and invalidate_client:self.trial_client.invalidate_preview()
            self.compiled_program=None;self.compiled_key=None;self.await_preview_render=None;self.program_planned_trace=[];self.trial_execute_button.setEnabled(False)
        def prepare_current_plan(self):
            if self.facility is not None and self.facility.active:return self.facility.preview()
            if self.trial_client is None:return self.show_error('计划后台未连接；可以选择仅模型演示。')
            previous_prepare=dict_value(self.trial_client.pending_prepare).get('request_id')
            try:
                if self.current_proposal is None:raise ValueError('请先选择动作或生成路线')
                if self.current_proposal.get('motion',{}).get('type')=='waypoints' and self.goals:
                    if not self.route_origin_current():raise ValueError('机器人已离开旧路线起点，请点击路线区“保留路线，从当前位置重新出发”，再预览校验；不会自动执行')
                    if not self.update_route_proposal():return
                self.trial_client.select(self.current_proposal);request=self.trial_client.prepare();self.trial_requests.append(request)
                self._voice_preview_id=request.get('request_id','')
                self._voice_preview_failure_id=None
                self._voice_call('notify','preview_started',context='planning',run_id=self._voice_preview_id)
                self.compiled_program=None;self.compiled_key=None;self.await_preview_render=None;self.trial_execute_button.setEnabled(False)
                self.trial_local_message='已提交只读编译校验；准备过程不会使能或转舵。';self.notice.setText(self.trial_local_message)
            except (OSError,ValueError,TypeError,KeyError) as exc:
                pending=dict_value(self.trial_client.pending_prepare).get('request_id')
                # An uncertain file write may already have submitted a new
                # read-only request. Keep its identity to consume the reply.
                self.invalidate_program_preview(invalidate_client=not (pending and pending!=previous_prepare));self.stop_preview()
                self.trial_local_message='准备未完成：'+str(exc);self.notice.setText(self.trial_local_message)
                self._voice_preview_failed(pending or previous_prepare or '')
            self.refresh_trial()
        def load_compiled_preview(self,view):
            if self.display_active:return
            program=view.get('program');prepared=dict_value(view.get('prepared'));state=dict_value(view.get('state'))
            if not isinstance(program,dict):return
            key=(state.get('session_id'),prepared.get('ticket_id'),program.get('plan_hash'))
            if key==self.compiled_key:return
            if self.program_sampler is None:
                from motion_program import preview_program
                self.program_sampler=preview_program
            checked=inspect_compiled_preview(program,self.program_sampler,set(pose.joints))
            self.stop_preview();self.set_mode('sim');self.compiled_program=copy.deepcopy(program);self.compiled_key=key
            self.preview_kind='compiled';self.preview_elapsed=0.;self.preview_playing=True;self.preview_reference_observed=True
            self.sim_frame=checked['first_frame'];self.sim_trace=[];self.program_planned_trace=checked['trail'];self.await_preview_render=key
            self.stage_tag.setText('编译计划预览 · 尚未执行');self.trial_local_message='整段关键帧已采样校验；等待首帧显示确认。'
            self.notice.setText('模型预览已加载；真机能否执行，请看“当前计划”顶部的执行状态与具体原因。')
        def execute_current_plan(self):
            if self.facility is not None and self.facility.active:
                self.facility.execution_assist.execute_physical()
                return
            if self.trial_client is None:return
            self.trial_execute_button.setEnabled(False)
            try:
                self.set_mode('live');request=self.trial_client.execute();self.trial_requests.append(request)
                self._voice_call('notify','execution_requested',context='physical',run_id=self._voice_execution_id(request))
                self.trial_local_message='执行请求已提交 · 等待仲裁确认；不会自动重复。'
                self.notice.setText('现场镜像：绿色为实测，蓝色为已编译计划。停止按钮、手柄 B 或实体急停可中止。')
            except (OSError,ValueError,TypeError,KeyError) as exc:
                self.trial_local_message='本次点击未新增执行：'+str(exc)
                self._voice_call('notify','execution_rejected',context='physical',
                    run_id=self._voice_execution_id(getattr(self.trial_client,'last_owned_execution',None)))
            self.refresh_trial()
        def stop_current_plan(self):
            if self.facility is not None and self.facility.active:return self.facility.stop()
            self.stop_preview()
            if self.trial_client is None:return
            try:
                request=self.trial_client.stop()
                if request:
                    self.trial_requests.append(request)
                    self._voice_call('notify','stop_requested',context='physical',run_id=self._voice_execution_id(request))
                self.trial_local_message=('停止请求已提交 · 等待底盘与上身停止/保持确认。' if request else '执行器已确认停止，可选择并预览下一计划。')
            except (OSError,ValueError,TypeError,KeyError) as exc:
                self.trial_local_message='停止请求未确认：'+str(exc)+'；必要时使用实体急停或手柄 B。'
                self._voice_call('notify','stop_request_failed',context='physical',
                    run_id=self._voice_execution_id(dict_value(getattr(self.trial_client,'state',None))))
            self.robot_display.stop_button.setToolTip(ui_text(self.trial_local_message))
            self.robot_display.stop_status.setText(ui_text(self.trial_local_message))
            self.refresh_trial()
        def refresh_trial(self):
            if self.facility is not None and self.facility.active:return
            if self.trial_client is None:return
            try:view=self.trial_client.poll()
            except (OSError,ValueError,TypeError,KeyError) as exc:
                self._voice_call('observe_motion',{'connected':False,'input_connected':False,'state':{}})
                self._voice_call('observe_physical_progress',{'connected':False,'state':{}},{})
                self.trial_execute_button.setEnabled(False);self.trial_preview_button.setEnabled(False);self.trial_state_label.setText('计划接口不可用：'+str(exc))
                self.trial_preview_status.setText('模型预览：接口不可用，当前校验状态未知');self.trial_execution_status.setText('真机执行：接口未就绪');self.trial_blocker_text.setPlainText(str(exc));self.trial_blocker_text.setVisible(True)
                policy=range_policy_display({});self.trial_range_policy.setText(policy['summary']);self.route_policy_note.setText(policy['details']);return
            self.trial_status=view;self._voice_call('observe_motion',view)
            self._voice_call('observe_physical_progress',view,self.odom)
            state=dict_value(view.get('state'));inputs=dict_value(view.get('inputs'));phase=state.get('phase');stage=state.get('stage')
            prepared=dict_value(view.get('prepared'));program=dict_value(view.get('program'))
            if (view.get('connected') is True and self._voice_preview_id and
                    (view.get('prepare_error') or
                     prepared.get('prepare_request_id')==self._voice_preview_id and prepared.get('eligible') is False)):
                self._voice_preview_failed()
            if not program and self.compiled_program is not None:
                # A retired backend session must not leave a checked preview
                # animating in this window. Preserve the user's route draft.
                self.stop_preview();self.compiled_program=None;self.compiled_key=None
                self.await_preview_render=None;self.program_planned_trace=[]
            try:self.load_compiled_preview(view)
            except (ImportError,OSError,ValueError,TypeError,KeyError) as exc:
                self.trial_local_message='本地预览拒绝：'+str(exc);self.await_preview_render=None;self.trial_execute_button.setEnabled(False)
                self._voice_preview_failed()
            self.trial_preview_button.setEnabled(view.get('can_prepare') is True);self.play_button.setEnabled(view.get('can_prepare') is True)
            current_key=(state.get('session_id'),prepared.get('ticket_id'),prepared.get('plan_hash'))
            self.trial_execute_button.setEnabled(view.get('can_execute') is True and self.compiled_key==current_key and self.await_preview_render is None)
            self.trial_stop_button.setEnabled(view.get('can_stop') is True);self.robot_display.stop_button.setEnabled(view.get('can_stop') is True)
            recovery=motion_recovery_feedback(view,self.trial_local_message);self.trial_local_message=recovery['local_message']
            if view.get('stop_confirmed') is True:
                self.robot_display.stop_status.setText(ui_text('执行器已确认停止'))
                self.robot_display.stop_button.setToolTip(ui_text('执行器已确认停止'))
            elif view.get('connected') is not True or view.get('input_connected') is not True:
                self.robot_display.stop_status.setText(ui_text('停止状态待确认'))
                self.robot_display.stop_button.setToolTip(ui_text('反馈断连或过期，停止状态待确认'))
            stages={'idle':'可选择或准备下一计划','ready':'当前计划已准备','request_accepted':'执行请求已接受','steering_alignment':'调整轮组方向','steering_release':'轮组已对齐','running':'执行中','stopping':'正在停止','range_wait':'测距暂失，停车等待恢复','obstacle_stop':'测距保护停车','obstacle_paused':'暂停等待障碍离开（任务保留）','obstacle_resuming':'正在恢复原路线','obstacle_held':'保持等待，请改路或取消','verifying_stopped':'核验停止/保持','terminal':'本次已结束','fault_latched':'故障保持','validating':'只读校验中'}
            stages.update(limbs_degrading='暂停核验上身停止（底盘任务保留）',base_only_continuing='臂手表达已停止，底盘继续原路线')
            stages.update(local_recovery_stopping='自主避障：确认停稳',
                steering_settling='转舵暂停：等待轮组稳定后继续',
                local_recovery_steering_settling='自主避障：等待轮组稳定后继续',
                local_recovery_planning='自主避障：Codex 选择候选',
                local_recovery_alignment='自主避障：调整轮组',
                local_recovery_moving='自主避障：低速退离或侧移',
                local_recovery_observing='自主避障：重新观察',
                local_recovery_rejoining='自主避障：接回原目标',
                local_recovery_held='任务保留：暂无可执行绕行')
            display=stages.get(stage,str(stage or view.get('reason') or '计划后台未连接'))
            if not view.get('connected'):display='执行接口断连 · 等待停止确认' if phase in ('preparing','running') else view.get('reason','后台未连接')
            elif phase in ('finished','aborted') and stage in ('idle','ready'):display=view.get('reason',display)
            if state.get('request_id')==view.get('pending_request_id') and phase in ('preparing','running') and self.trial_local_message.startswith('执行请求'):self.trial_local_message=''
            if stage=='terminal' and view.get('stop_confirmed') is True:self.trial_local_message=''
            pending_execute=view.get('awaiting_submission_ack') is True
            if pending_execute:display=self.trial_local_message
            if self.trial_local_message.startswith(('停止请求','本地预览拒绝','准备未完成')):display+='\n'+self.trial_local_message
            self.trial_state_label.setText(control_message(display)+('\n'+recovery['notice'] if recovery['notice'] else ''))
            local_error=self.trial_local_message if self.trial_local_message.startswith(('本地预览拒绝','准备未完成')) else None
            readiness=plan_readiness_display(view,local_error)
            upper_warning=upper_body_warning_display(view)
            policy=range_policy_display(view);self.trial_range_policy.setText(policy['summary']);self.route_policy_note.setText(policy['details'])
            status=recovery['summary'] or readiness['execution'] + (' · '+readiness['blockers'][0] if readiness['blockers'] else '')
            if upper_warning['summary'] and not readiness['blockers'] and not recovery['summary']:status+='\n'+upper_warning['summary']
            details=list(readiness['blockers'])
            if upper_warning['details']:details+=['提示 / 警告（不单独阻断执行）：']+upper_warning['details']
            self.trial_preview_status.setText(readiness['preview']);self.trial_execution_status.setText(status)
            self.trial_execution_status.setToolTip(ui_text('\n'.join(([recovery['notice']] if recovery['notice'] else [])+details)))
            self.trial_execution_status.setStyleSheet('color: '+('#3E628C' if readiness['ready'] and not upper_warning['summary'] else '#9b6123')+';')
            self.trial_blocker_text.setPlainText('\n'.join(details))
            self.trial_blocker_text.setFixedHeight(min(138,max(48,34*len(details))))
            self.trial_blocker_text.setVisible(bool(details))
            executing=phase in ('preparing','running') and view.get('connected') and not pending_execute
            segment_index=state.get('active_segment_index') if executing else None;segment_count=state.get('segment_count',state.get('active_segment_count')) if executing else None
            if not isinstance(segment_count,int):segment_count=len(program.get('segments',[]))
            steps=f'{segment_index+1} / {segment_count}' if isinstance(segment_index,int) and segment_count>0 else f'共 {segment_count} 段' if segment_count else '—'
            control=dict_value(state.get('tracking')) or dict_value(state.get('distance_control'));valid=control.get('valid') is not False and executing
            progress=control.get('progress_m');remaining=control.get('remaining_m');yaw_progress=control.get('progress_rad')
            measured=number_text(progress,3,' m') if finite(progress) and valid else angle_text(yaw_progress) if finite(yaw_progress) and valid else '—'
            lateral=control.get('lateral_m',control.get('lateral_error_m',control.get('cross_track_m')));yaw_error=control.get('yaw_error_rad')
            errors=number_text(lateral*100,1,' cm')+' / '+angle_text(yaw_error) if finite(lateral) and valid else '— / '+(angle_text(yaw_error) if valid else '—')
            fraction=(progress/(progress+remaining)) if valid and finite(progress) and finite(remaining) and progress+remaining>0 else 0.
            self.trial_progress.setValue(int(max(0,min(1,fraction))*1000))
            plan_hash=str(prepared.get('plan_hash') or state.get('plan_hash') or '')
            speed_info=route_speed_display(view,self.current_proposal)
            requested_speed=number_text(speed_info['requested_limit_m_s'],2)+' / '+number_text(speed_info['compiled_translation_limit_m_s'],2)+' m/s'
            actual_speed=number_text(speed_info['effective_limit_m_s'],2)+' / '+number_text(speed_info['measured_axis_speed_m_s'],2)+' m/s'
            self.trial_card.update_rows([('计划版本',plan_hash[:12] or '尚未编译'),('当前步骤',steps),('本段实际进度',measured),('横向 / 航向偏差',errors),('请求 / 编译平移上限',requested_speed),('本段限速 / 实测轴向速度',actual_speed)])
            note='计划与模型预览绑定同一版本。'
            duration=program.get('nominal_duration_s')
            if finite(duration):note+='\n动作采样约 '+number_text(duration,1,' s')+'，另含对齐和反馈等待。速度为上限，会随距离、反馈、加减速和短段长度降低；旋转保持单独限速。'
            last=state.get('last_execution')
            if view.get('connected') and isinstance(last,dict) and last.get('stop_confirmed') is True and last.get('phase') in ('finished','aborted'):
                result=dict_value(last.get('result'))
                if not any(record.get(k) for record in (last,result) for k in ('fault','fault_latched','recovery','recovery_required')):self.last_execution_history=copy.deepcopy(last)
            if self.last_execution_history:note+='\n上次结果（非实时）：'+trial_result_summary(self.last_execution_history.get('result'))
            self.trial_card.note.setText(note)
        def build_actions(self):
            scroll=QScrollArea();scroll.setWidgetResizable(True);content=QWidget();layout=QVBoxLayout(content);layout.setContentsMargins(0,8,6,0);layout.setSpacing(10)
            layout.addWidget(label('动作与表达','section'));layout.addWidget(label('选择后进入上方当前计划。\n预览校验通过后，再明确点击执行。','subtle',True))
            self.preset_combo=DisplayComboBox()
            for item in PRESETS:self.preset_combo.addItem(item['title'],item['id'])
            layout.addWidget(self.preset_combo);self.preset_description=label('','subtle',True);layout.addWidget(self.preset_description)
            self.preset_combo.currentIndexChanged.connect(self.preset_changed)
            for item in PRESETS:
                box=QFrame();box.setObjectName('card');bl=QVBoxLayout(box);bl.setContentsMargins(12,10,12,10);bl.setSpacing(4)
                choose=button(item['title'],lambda checked=False,key=item['id']:self.select_preset(key));choose.setStyleSheet('text-align:left;border:0;padding:3px;font-weight:600;')
                bl.addWidget(choose);bl.addWidget(label(item.get('subtitle',''),'subtle',True));layout.addWidget(box)
            layout.addWidget(button('加载 GPT / 语义规划 JSON',self.load_plan));layout.addWidget(button('仅模型演示（不执行）',self.play_selected));layout.addStretch();scroll.setWidget(content);self.tabs.addTab(scroll,'Actions');self.preset_changed()
        def build_routes(self):
            scroll=QScrollArea();scroll.setWidgetResizable(True);content=QWidget();layout=QVBoxLayout(content);layout.setContentsMargins(0,8,6,0);layout.setSpacing(12)
            layout.addWidget(label('路线工作区','section'))
            layout.addWidget(label('点选路线 → 上方预览校验 → 真机执行','subtle',True))
            self.selected_route_tile=None;self.saved_route_path=None;self.route_tiles={}
            self.route_tile_layout=QGridLayout();self.route_tile_layout.setSpacing(8);layout.addLayout(self.route_tile_layout)
            self.route_status=label('等待路点','subtle',True);self.route_status.setFixedHeight(38);self.route_status.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Fixed);layout.addWidget(self.route_status)
            layout.addWidget(button('保留路线，从当前位置重新出发',self.reanchor_route,'primary'))
            self.route_cue=DisplayCheckBox('臂手表达：左右交替招引');self.route_cue.setChecked(True);layout.addWidget(self.route_cue)
            layout.addWidget(label('臂手起始姿态不符合时，可取消此项并重新预览，仅执行底盘路线。','subtle',True))
            self.route_editor=Card('编辑 / 新建自定义路线',expanded=False);layout.addWidget(self.route_editor);layout.addStretch();scroll.setWidget(content);self.tabs.addTab(scroll,'Plan')
            self.route_editor.header.toggled.connect(self.refresh_map_editable)
            layout=self.route_editor.body_layout
            self.route_policy_note=label(range_policy_display({})['details'],'subtle',True);layout.addWidget(self.route_policy_note)
            layout.addWidget(button('从当前位置新建自定义路线',self.new_custom_route,'primary'))
            self.route_name=QLineEdit();self.route_name.setPlaceholderText('Route name');self.route_name.setMaxLength(80);self.route_name.setText('Custom route');layout.addWidget(self.route_name)
            self.route_combo=DisplayComboBox()
            for item in ROUTES:self.route_combo.addItem(item['title'],item['id'])
            settings=QGridLayout();settings.addWidget(label('循环次数','subtle'),0,0);self.cycles=QSpinBox();self.cycles.setRange(1,3);settings.addWidget(self.cycles,0,1)
            settings.addWidget(label('请求速度上限','subtle'),1,0);self.speed=QDoubleSpinBox();self.speed.setRange(.03,.5);self.speed.setSingleStep(.01);self.speed.setDecimals(2);self.speed.setValue(.12);self.speed.setSuffix(' m/s');self.speed.setToolTip(ui_text('平移请求上限 0.03–0.50 m/s；实际按距离、反馈与加减速降速，不是恒速。'));settings.addWidget(self.speed,1,1);layout.addLayout(settings)
            lift_option=DisplayCheckBox('小幅升降（等待高度与机械限位标定）');lift_option.setEnabled(False);layout.addWidget(lift_option)
            layout.addWidget(button('生成模板路点',self.make_route));layout.addWidget(button('在地图添加路点',self.enable_goal_edit))
            self.goal_list=QListWidget();self.goal_list.setMinimumHeight(140);layout.addWidget(self.goal_list)
            buttons=QHBoxLayout();buttons.addWidget(button('撤销末点',self.undo_goal));buttons.addWidget(button('清空',self.clear_goals));layout.addLayout(buttons)
            layout.addWidget(button('保留路线形状，从当前位置重新出发',self.reanchor_route))
            layout.addWidget(button('保存到路线库',self.save_current_route))
            self.saved_routes=DisplayComboBox();self.refresh_saved_routes()
            layout.addWidget(button('载入已停稳的中断路线',self.load_interrupted_route))
            layout.addWidget(button('预览并校验路线与臂手动作',self.prepare_route,'primary'))
            layout.addWidget(button('仅演示底盘轨迹（不校验执行）',self.start_route))
            self.speed.valueChanged.connect(self.route_settings_changed);self.route_cue.toggled.connect(self.route_settings_changed);self.route_name.textEdited.connect(self.route_settings_changed)
        def select_tab(self,index):
            if self.welfare_display_active:self.set_welfare_presentation(False)
            if index==4 and self.welfare_tab_index is not None:
                self.tabs.setCurrentIndex(self.welfare_tab_index)
                self.tab_changed(self.welfare_tab_index)
                return
            handled=self.facility is not None and self.facility.navigate_role(index)
            if not handled:self.tabs.setCurrentIndex(index)
            self.tab_changed(self.tabs.currentIndex())
        def map_action(self,action,*values):
            target=self.facility.map if self.facility is not None and self.facility.active else self.map
            if target is not self.map and action=='fit':action='fit_view'
            if target is self.map and action=='fit_view':action='fit'
            getattr(target,action)(*values)
        def tab_changed(self,index):
            role=self.facility.role_for_tab(index) if self.facility is not None and self.facility.active else index
            if index==self.welfare_tab_index:role=4
            elif role==4:role=-1  # Facility Data is not the Welfare rail action.
            for i,b in enumerate(self.nav_buttons):b.setChecked(i==role)
            # Make room for the media controls while retaining the existing
            # robot-stop action. Visibility changes never submit motion requests.
            for control in (self.plan_title,self.trial_preview_status,self.trial_execution_status,
                            self.trial_preview_button,self.trial_execute_button):
                control.setVisible(role!=4)
            if hasattr(self,'notice'):self.notice.setVisible(role!=4)
            self.trial_stop_button.setText('Stop robot plan' if role==4 else '停止计划')
            if hasattr(self,'route_editor'):self.refresh_map_editable()
        def set_mode(self,mode):
            if self.facility is not None and self.facility.active:
                if mode=='live':self.facility.select_scene('studio')
                return
            if mode=='live':
                self.stop_preview();self.progress.setValue(0);self.progress_label.setText('现场同步')
            elif self.mode!='sim':
                self.sim_frame=buffer.frame();self.preview_playing=False;self.preview_reference_observed=dict_value(dict_value(self.snapshot).get('base_pose')).get('valid') is True
            self.mode=mode;self.live_button.setChecked(mode=='live');self.sim_button.setChecked(mode=='sim')
            self.stage_tag.setText('实时镜像 · 候选映射' if mode=='live' else '仅仿真 · 真机不执行')
            self.stage_tag.setObjectName('stageTag' if mode=='live' else 'simTag');self.stage_tag.style().unpolish(self.stage_tag);self.stage_tag.style().polish(self.stage_tag)
            self.refresh_map_editable()
        def stop_preview(self):
            self.preview_playing=False;self.preview_kind=None;self.plan_loader=None
            if self.route:self.route.stop()
            self.route=None;self.pause_button.setText('暂停')
        def reset_camera(self):
            if self.facility is not None and self.facility.active:return self.facility.reset_camera()
            frame=buffer.frame() if self.mode=='live' else self.sim_frame;base=frame.get('base_pose') or {};xyz=base.get('xyz',[0,0,0])
            self.camera.lookat[:]=[xyz[0],xyz[1],xyz[2]+.88];self.camera.distance=2.85;self.camera.azimuth=135;self.camera.elevation=-12;self.last_render=0
        def camera_changed(self):
            self.follow.setChecked(False);self.last_render=0
            if self.facility is not None and self.facility.active:
                self.facility_view.setCurrentIndex(1);self.facility.last_render=0.
        def facility_camera_changed(self):
            if self.facility is not None and self.facility.active:self.facility.camera_mode_changed()
        def release_studio_renderer(self):
            if self.renderer is not None:
                self.renderer.close();self.renderer=None
        def ensure_studio_renderer(self):
            if self.renderer is None:
                self.renderer=pose.mj.Renderer(pose.model,height=600,width=960)
                from animalroom_scene import apply_render_profile
                apply_render_profile(self.renderer,pose.mj)
                self.last_render=0.
        def preset_changed(self):
            item=get_preset(self.preset_combo.currentData());self.preset_description.setText(item.get('subtitle',''))
            if self.ui_ready:self.select_current_proposal(preset_proposal(item))
        def select_preset(self,key):
            self.preset_combo.setCurrentIndex(self.preset_combo.findData(key));self.tabs.setCurrentIndex(2);self.select_current_proposal(preset_proposal(get_preset(key)))
        def freeze(self):
            if self.snapshot is None:raise ValueError('尚未收到遥测快照')
            frozen=copy.deepcopy(self.snapshot);mapping=json.loads(Path(args.mapping).read_text())
            digest=hashlib.sha256(json.dumps(mapping,sort_keys=True,allow_nan=False).encode()).hexdigest()
            if frozen.get('mapping_sha256')!=digest:raise ValueError('映射刚刚改变，请等待下一帧')
            return frozen,mapping
        def play_selected(self):
            try:
                if self.trial_client and (self.trial_client.inputs.get('active') or self.trial_client.inputs.get('awaiting_terminal')):raise ValueError('执行中请保持现场镜像，结束后可继续模型演示')
                self.invalidate_program_preview()
                if self.tabs.currentIndex()==0:return self.start_route()
                self.frozen_snapshot,self.frozen_mapping=self.freeze();self.preview_plan=get_preset(self.preset_combo.currentData())['plan']
                self.preview_kind='preset';self.plan_loader=None;self.route=None;self.preview_elapsed=0.;self.sim_trace=[];self.preview_playing=True;self.set_mode('sim');self.preview_playing=True
                self.preview_reference_observed=dict_value(self.frozen_snapshot.get('base_pose')).get('valid') is True
                self.notice.setText('仅模型演示，执行票据已撤销：'+self.preview_plan['intent_zh']);self.pause_button.setText('暂停')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def pause_preview(self):
            if self.facility is not None and self.facility.active:return self.facility.toggle_pause()
            if self.mode!='sim' or not self.preview_kind:return
            if self.route and self.route.status()['state'] not in ('running','paused'):return
            if self.preview_kind in ('file','preset') and self.preview_elapsed>=plan_summary(self.preview_plan)['duration_s']:return
            if self.preview_kind=='compiled' and self.compiled_program and self.preview_elapsed>=self.compiled_program['nominal_duration_s']:return
            self.preview_playing=not self.preview_playing
            if self.route:
                if self.preview_playing:self.route.resume()
                else:self.route.pause()
            self.pause_button.setText('暂停' if self.preview_playing else '继续')
        def load_plan(self,path=None):
            if isinstance(path,bool):path=None
            if path is None:path=QFileDialog.getOpenFileName(self,ui_text('加载规划 JSON'),str(Path.cwd()/'log'),'JSON (*.json)')[0]
            if not path:return
            try:
                path=Path(path)
                if path.stat().st_size>256*1024:raise ValueError('规划 JSON 超过大小限制')
                document=json.loads(path.read_text())
                if isinstance(document,dict) and document.get('kind')=='motion_proposal':proposal=document
                else:
                    loaded=helpers['PlanPlayback'](path,self.snapshot,args.mapping)
                    proposal={'schema_version':1,'kind':'motion_proposal','source':{'type':'gpt','id':'imported_candidate','title':loaded.plan['intent_zh'][:120]},'motion':{'type':'semantic_steps','steps':loaded.plan['steps']}}
                self.select_current_proposal(proposal);self.tabs.setCurrentIndex(2)
                self.notice.setText('导入内容仅为候选；需后台按同一 schema 编译、预览校验后才能执行。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def route_edit_ready(self):
            if self.trial_client:
                self.trial_client.poll()
                pending=getattr(self.trial_client,'awaiting_submission_ack',lambda:False)()
                if pending or self.trial_client.inputs.get('active') or self.trial_client.inputs.get('awaiting_terminal'):
                    raise ValueError('任务仍在执行或等待停车确认，结束后可新建路线')
        def route_origin_current(self):
            if self.route_reference_snapshot is None:return False
            old=reference_pose(self.route_reference_snapshot);current=reference_pose(self.snapshot)
            same=dict_value(self.route_reference_snapshot.get('base_pose')).get('identity')==dict_value(dict_value(self.snapshot).get('base_pose')).get('identity')
            return same and math.hypot(old[0]-current[0],old[1]-current[1])<=.01 and abs(math.remainder(old[2]-current[2],2*math.pi))<=.02
        def new_custom_route(self):
            try:
                self.route_edit_ready();snapshot,_=self.freeze();reference_pose(snapshot)
                self.stop_preview();self.invalidate_program_preview()
                if self.trial_client:self.trial_client.clear_selection()
                self.current_proposal=None;self.plan_title.setText('自定义路线 · 请添加途经点')
                self.goals=[];self.route_reference_snapshot=snapshot;self.route_template_id=None;self.sim_trace=[]
                self.speed.setMinimum(.03)
                self.route_editor.header.setChecked(True)
                self.route_name.setText('Custom route');self.set_mode('sim');self.tabs.setCurrentIndex(0)
                self.refresh_goals();self.map.focus_current();self.map.editable=True
                self.route_status.setText('已记录当前起点；点击里程图添加途经点，完成后预览并校验。')
                self.notice.setText('自定义路线编辑中；保存和编辑不会让真机运动。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def enable_goal_edit(self):
            try:
                self.route_edit_ready()
                if self.route_reference_snapshot is None:return self.new_custom_route()
                if not self.route_origin_current():raise ValueError('机器人已离开原起点；请新建路线，或点击“从当前位置重新出发”保留路线形状')
                self.stop_preview();self.invalidate_program_preview();self.set_mode('sim');self.tabs.setCurrentIndex(0);self.map.editable=True
                self.notice.setText('点击里程图添加途经点；可缩放、右键平移，或用“当前位置”回到机器人附近。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def update_route_proposal(self):
            if not self.goals or self.route_reference_snapshot is None:return
            template=self.route_template_id
            title=self.route_name.text().strip() or next((r['title'] for r in ROUTES if r['id']==template),'自定义路线')
            return self.select_current_proposal(waypoint_proposal(self.goals,self.route_reference_snapshot,
                source_type='route' if template else 'waypoints',identifier=template or 'map_points',title=title,speed=self.speed.value(),upper_body_cue=('gentle_wave' if self.route_cue.isChecked() else 'none')))
        def route_settings_changed(self):
            if self.speed.value()>=.03 and self.speed.minimum()<.03:self.speed.setMinimum(.03)
            if not self.ui_ready or not self.goals:return
            try:self.route_edit_ready();self.update_route_proposal();self.route_status.setText('路线设置已更新，请重新预览并校验。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def refresh_goals(self):
            self.goal_list.clear()
            for i,(x,y) in enumerate(self.goals):self.goal_list.addItem(f'{i+1:02d}    X {x:+.2f} m      Y {y:+.2f} m')
            self.map.route_origin=reference_pose(self.route_reference_snapshot)[:2] if self.route_reference_snapshot is not None else None
            self.map.goals=list(self.goals);self.map.update()
        def add_goal(self,x,y):
            if self.mode!='sim':return
            if self.preview_playing:return self.show_error('请先暂停当前预览，再编辑路点。')
            try:
                self.route_edit_ready()
                snapshot=self.route_reference_snapshot
                if snapshot is None:snapshot,_=self.freeze();reference_pose(snapshot)
                elif not self.route_origin_current():raise ValueError('起点已变化；请新建自定义路线或从当前位置重新定位后再编辑')
                candidate=self.goals+[(x,y)];RoutePreview(snapshot,candidate,speed_m_s=self.speed.value())
                self.stop_preview();self.route_reference_snapshot=snapshot;self.route_template_id=None;self.goals=candidate;self.refresh_goals();self.update_route_proposal();self.route_status.setText('路点已更新，旧票据已撤销。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def clear_goals(self):
            try:
                self.route_edit_ready()
                self.stop_preview();self.invalidate_program_preview();self.goals=[];self.route_reference_snapshot=None;self.route_template_id=None;self.sim_trace=[];self.refresh_goals();self.route_status.setText('路点已清空；下一次点击从当前位姿建立新起点')
                if self.current_proposal and self.current_proposal.get('motion',{}).get('type')=='waypoints':
                    self.current_proposal=None;self.plan_title.setText('路线已清空，请重新生成')
                    if self.trial_client:self.trial_client.clear_selection()
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def undo_goal(self):
            try:
                self.route_edit_ready()
                if len(self.goals)<=1:return self.clear_goals()
                self.stop_preview();self.goals=self.goals[:-1];self.route_template_id=None;self.refresh_goals();self.update_route_proposal();self.route_status.setText('末点已撤销，请重新预览。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def refresh_saved_routes(self,selected=None):
            self.saved_routes.clear()
            for name,path in list_routes(self.route_library_dir):self.saved_routes.addItem(name,str(path))
            if selected is not None:self.saved_routes.setCurrentIndex(self.saved_routes.findData(str(selected)))
            self.refresh_route_tiles()
        def save_current_route(self):
            try:
                record=make_route_record(self.route_name.text(),self.goals,self.route_reference_snapshot,speed=self.speed.value(),upper_body_cue=('gentle_wave' if self.route_cue.isChecked() else 'none'))
                path=save_route(self.route_library_dir,record);self.refresh_saved_routes(path)
                self.route_status.setText('已保存“'+record['name']+'”；以后加载时按当前朝向重新放置，仍需预览校验。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def adopt_route_record(self,record,snapshot):
            goals=place_route_record(record,snapshot);RoutePreview(snapshot,goals,speed_m_s=record['speed_m_s'])
            proposal=waypoint_proposal(goals,snapshot,title=record['name'],speed=record['speed_m_s'],upper_body_cue=record['upper_body_cue'])
            if not self.select_current_proposal(proposal):return False
            for widget in (self.speed,self.route_cue):widget.blockSignals(True)
            # Preserve a legacy 0.02 request; never silently raise its saved bound.
            self.speed.setMinimum(min(.03,record['speed_m_s']));self.speed.setValue(record['speed_m_s']);self.route_cue.setChecked(record['upper_body_cue']=='gentle_wave')
            for widget in (self.speed,self.route_cue):widget.blockSignals(False)
            self.route_name.setText(record['name']);self.goals=goals;self.route_reference_snapshot=snapshot;self.route_template_id=None
            self.set_mode('sim');self.tabs.setCurrentIndex(0);self.refresh_goals();self.map.fit()
            if record['speed_m_s']<.03:self.notice.setText('旧路线请求上限 0.02 m/s 已原样保留；请明确提高到至少 0.03 m/s 后重新预览，系统不会静默提高请求速度。')
            return True
        def load_saved_route(self):
            try:
                self.route_edit_ready();path=self.saved_routes.currentData()
                if not path:raise ValueError('路线库为空，请先保存一条自定义路线')
                record=load_route(path);snapshot,_=self.freeze()
                if self.adopt_route_record(record,snapshot):
                    self.saved_route_path=Path(path)
                    self.route_status.setText('路线已加载到当前起点与朝向；请预览并校验后执行。'+('旧请求上限 0.02 m/s 已保留，低于实机可执行范围；请明确调整到至少 0.03 m/s 后重新预览。' if record['speed_m_s']<.03 else ''))
                    return True
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def load_interrupted_route(self):
            try:
                self.route_edit_ready()
                state=dict_value(self.trial_status.get('state'))
                last=dict_value(state.get('last_execution')) or dict_value(self.last_execution_history)
                path=dict_value(state.get('result')).get('checkpoint_path') or dict_value(last.get('result')).get('checkpoint_path')
                if not path:path=QFileDialog.getOpenFileName(self,ui_text('载入中断路线检查点'),str(Path.cwd()/'log'),'JSON (*.json)')[0]
                if not path:return
                snapshot,_=self.freeze();record=load_interrupted_route(path,snapshot,speed=min(.05,self.speed.value()))
                if self.adopt_route_record(record,snapshot):
                    self.route_status.setText('已载入剩余位置目标，保留原局部坐标；转向将重新规划。请核对环境并重新预览，之后手动执行。')
                    self.notice.setText('中断路线已载入，未自动恢复运动。请先确认原障碍已清除或编辑绕行途经点，再预览校验。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def reanchor_route(self):
            try:
                self.route_edit_ready()
                record=make_route_record(self.route_name.text(),self.goals,self.route_reference_snapshot,speed=self.speed.value(),upper_body_cue=('gentle_wave' if self.route_cue.isChecked() else 'none'))
                snapshot,_=self.freeze()
                if self.adopt_route_record(record,snapshot):self.route_status.setText('已保留路线形状，起点和朝向改为当前位姿；请重新预览。')
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def prepare_route(self):
            try:
                self.route_edit_ready()
                if not self.goals:raise ValueError('请先在里程图添加途经点，或生成/加载路线')
                if not self.route_origin_current():raise ValueError('起点已变化，请先点击“从当前位置重新出发”')
                if self.update_route_proposal():self.prepare_current_plan()
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def make_route(self):
            try:
                self.route_edit_ready()
                self.speed.blockSignals(True);self.speed.setMinimum(.03);self.speed.blockSignals(False)
                snapshot,_=self.freeze();reference_pose(snapshot);template=self.route_combo.currentData();goals=make_route_waypoints(template,snapshot,cycles=self.cycles.value());self.stop_preview();self.goals=goals;self.route_reference_snapshot=snapshot;self.route_template_id=template
                self.route_name.setText(next((r['title'] for r in ROUTES if r['id']==template),'模板路线'))
                self.set_mode('sim');self.refresh_goals();self.update_route_proposal();self.map.fit();self.route_status.setText('模板已从当前位姿生成，可预览路线与臂手动作。')
                return True
            except (OSError,ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def start_route(self):
            try:
                self.route_edit_ready()
                if not self.goals:self.make_route()
                self.invalidate_program_preview();snapshot=self.route_reference_snapshot
                if snapshot is None:snapshot,_=self.freeze()
                route=RoutePreview(snapshot,self.goals,speed_m_s=self.speed.value())
                self.route=route;self.preview_kind='route';self.preview_elapsed=0.;self.plan_loader=None;self.sim_trace=[];self.sim_frame=route.frame();self.set_mode('sim');self.preview_playing=True;self.pause_button.setText('暂停');self.notice.setText('仅演示底盘轨迹；要查看与执行一致的臂手动作，请使用“预览并校验”。')
                self.preview_reference_observed=route.status()['reference_base_observed']
            except (ValueError,KeyError,TypeError) as exc:self.show_error(exc)
        def show_error(self,error):self.error=str(error);self.notice.setText(str(error));self.statusBar().showMessage(ui_text('操作未完成：'+str(error)))
        def update_cards(self):
            snapshot=self.snapshot;upper=data_of(snapshot,'upper_body');ud=dict_value(upper.get('data'));arms=dict_value(ud.get('arms'));rows=[]
            for i in range(1,8):
                values=[]
                for side in ('left','right'):
                    item=dict_value(dict_value(arms.get(side)).get(str(i)))
                    values.append(number_text(item.get('position_deg'),1,'°') if upper.get('valid') and item.get('valid') else '—')
                rows.append((f'J{i}    左 / 右',values[0]+'  /  '+values[1]))
            self.arms.update_rows(rows)
            motor_state=arm_feedback_summary(upper)
            self.arms.note.setText(f'新鲜反馈 {motor_state["fresh"]}/14 · 使能 {motor_state["enabled"]} · 失能 {motor_state["disabled"]} · 其他状态 {motor_state["other_status"]}\n最高驱动温度 '+number_text(motor_state['max_temperature_C'],0,' °C')+'；候选映射待标定。')
            hands=dict_value(ud.get('hands'));rows=[]
            for side,title in [('left','左手'),('right','右手')]:
                hand=dict_value(hands.get(side));fields=dict_value(hand.get('fields'));raw=dict_value(fields.get('position_raw')).get('values',[])
                ok=upper.get('valid') and hand.get('valid') and isinstance(raw,list) and len(raw)==6
                rows.append((title+' 原始通道',' · '.join(str(int(v)) for v in raw) if ok and all(finite(v) for v in raw) else '不可用',bool(ok)))
            self.hands.update_rows(rows)
            wheel=data_of(snapshot,'wheel_odometry');feedback=dict_value(dict_value(wheel.get('data')).get('feedback'));rpm=feedback.get('wheel_rpm',[]);steer=feedback.get('steering_rad',[]);rows=[]
            for i,name in enumerate(('前左 FL','前右 FR','后左 RL','后右 RR')):
                ok=wheel.get('valid') and len(rpm)==4 and len(steer)==4
                rows.append((name,number_text(rpm[i],1,' rpm')+' / '+angle_text(steer[i]) if ok else '暂无新鲜反馈',bool(ok)))
            lift=lift_summary(data_of(snapshot,'lift'));rows.append(('升降 · '+lift['label'],lift['value']));self.chassis.update_rows(rows);self.chassis.note.setText(lift['note']+'\n四轮绝对相位未标定。')
            imu=data_of(snapshot,'zed_imu');imd=dict_value(imu.get('data'));zed=data_of(snapshot,'zed');zd=dict_value(zed.get('data'));valid=imu.get('valid');yaw_valid=valid and imu.get('yaw_valid') is True and imd.get('bias_ready') is True
            self.vision.update_rows([('双目采样',number_text(zd.get('observed_fps'),1,' fps') if zed.get('valid') else '不可用'),('陀螺相对航向',angle_text(imd.get('yaw_rad')) if yaw_valid else '未就绪'),('偏航角速度',angle_text(imd.get('vertical_wz_rad_s'))+'/s' if valid else '—'),('IMU 温度',number_text(imd.get('imu_temperature_c'),1,' °C') if valid else '—')])
            depth=depth_summary(snapshot)
            self.vision.note.setText(depth['note']+' · 仅显示，未接入避障')
            self.depth_legend.range_m=depth['visualization_range_m'];self.depth_legend.update()
            thermal=thermal_summary(snapshot);recording=thermal['recording']
            self.thermal.update_rows([('热像采样',number_text(thermal['fps'],1,' fps') if thermal['valid'] else '不可用'),
                ('最低 / 最高',number_text(thermal['min_c'],1,' °C')+' / '+number_text(thermal['max_c'],1,' °C')),
                ('中心温度',number_text(thermal['center_c'],1,' °C')),
                ('序列记录',('正在记录 · '+str(recording['frames'])+' 帧') if recording['active'] else '未在记录')])
            self.thermal.note.setText(thermal['note'])
            ranges=range_summary(data_of(snapshot,'distance'));self.ranges.header.setText(f'四向测距  /  {ranges["count"]}/4 有效');self.ranges.update_rows(ranges['rows']);self.ranges.note.setText(ranges['direction_label'])
            if self.raw.header.isChecked():self.raw_text.setPlainText(json.dumps(snapshot,ensure_ascii=False,indent=2)[:100000])
        def refresh_images(self, measurements=None):
            # Read double-buffered JPEGs immediately after their metadata, before
            # rendering can stall the Qt thread long enough for paths to rotate.
            if not self.camera_preview_enabled:
                self.image_cache,self.image_versions={},{}
                for tile in self.images.values():
                    tile.full_image=None;tile.clear();tile.setText('Camera preview off')
                return
            refs=dict_value(dict_value(self.snapshot).get('image_refs'));decoded={};versions={}
            if measurements is not None:
                decoded,versions=dict(measurements[1]),dict(measurements[2])
            for key in (() if measurements is not None else ('left','depth_left','depth','thermal')):
                info=dict_value(refs.get(key));digest=info.get('sha256')
                if not info.get('valid'):continue
                if digest==self.image_versions.get(key) and self.image_cache.get(key) is not None:
                    decoded[key]=self.image_cache[key];versions[key]=digest;continue
                try:
                    raw=helpers['read_image_bytes'](info,args.telemetry_dir);image=QImage.fromData(raw)
                    if image.isNull():raise ValueError('图像解码失败')
                    decoded[key]=rotate_image(key,image);versions[key]=digest
                except (OSError,ValueError):pass
            # Do not pair a new RGB frame with an old/damaged depth frame.
            paired=depth_summary(self.snapshot)['valid'] and all(key in decoded for key in ('depth','depth_left'))
            if not paired:
                for key in ('depth','depth_left'):decoded.pop(key,None);versions.pop(key,None)
            self.image_cache,self.image_versions=decoded,versions
            self.vision_image_labels['left'].setText('左眼 RGB · 已校正' if paired else '左眼 RGB · 未校正')
            depth=depth_summary(self.snapshot)
            self.vision_image_labels['depth'].setText('深度 · CPU '+(number_text(depth['fps'],1,' fps') if paired else '暂不可用'))
            for eye,tile in self.images.items():
                image=decoded.get('depth_left' if eye=='left' and paired else eye)
                tile.full_image=image
                if image is None:
                    tile.clear();tile.setText('热像数据不可用' if eye=='thermal' else '深度暂不可用' if eye=='depth' else '相机数据不可用')
                else:tile.setPixmap(QPixmap.fromImage(image).scaled(340 if eye=='thermal' else 162,190 if eye=='thermal' else 92,Qt.AspectRatioMode.KeepAspectRatio,Qt.TransformationMode.SmoothTransformation))
        def show_camera(self,eye):
            if not self.camera_preview_enabled:return
            image=self.images[eye].full_image
            if image is None:return
            dialog=QDialog(self);dialog.setWindowTitle(ui_text({'left':'左眼 RGB','depth':'CPU 双目深度估计','thermal':'Tiny-1C 热红外'}[eye]+' · 当前帧'));layout=QVBoxLayout(dialog)
            note='真实 RGB 快照 · 未校正 · 不是仿真渲染'
            if eye=='left' and self.image_cache.get('depth_left') is not None:note='左眼 RGB · 已校正 · 与深度来自同一帧'
            if eye=='depth':note=depth_summary(self.snapshot)['note']+' · 近 0.3 m / 远 8.0 m · 未接入避障'
            if eye=='thermal':
                summary=thermal_summary(self.snapshot)
                note=summary['note']+' · 最低 '+number_text(summary['min_c'],1,' °C')+' / 最高 '+number_text(summary['max_c'],1,' °C')+' / 中心 '+number_text(summary['center_c'],1,' °C')
            layout.addWidget(label(note,'subtle',True))
            view=QLabel();view.setPixmap(QPixmap.fromImage(image).scaled(1000,620,Qt.AspectRatioMode.KeepAspectRatio,Qt.TransformationMode.SmoothTransformation));layout.addWidget(view);layout.addWidget(button('关闭',dialog.accept));dialog.exec()
        def advance_preview(self,dt):
            if not self.preview_playing:return
            if self.preview_kind=='compiled' and self.compiled_program:
                self.preview_elapsed+=dt;self.sim_frame=self.program_sampler(self.compiled_program,self.preview_elapsed)
                duration=self.compiled_program['nominal_duration_s'];self.progress.setValue(int(1000*min(1,self.preview_elapsed/duration)))
                if self.sim_frame.get('complete') or self.preview_elapsed>=duration:self.preview_playing=False
            elif self.preview_kind=='route' and self.route:
                self.sim_frame=self.route.advance(dt);status=self.route.status();self.preview_elapsed+=dt
                self.progress.setValue(int(1000*status.get('progress',0)));self.route_status.setText(f'{status.get("state")} · 路程 {status.get("path_m",0):.2f} m · 剩余 {status.get("remaining_m",0):.2f} m')
                if status.get('state') in ('completed','stopped'):self.preview_playing=False
            elif self.preview_kind in ('preset','file'):
                self.preview_elapsed+=dt
                if self.plan_loader:self.sim_frame=self.plan_loader.frame(self.preview_elapsed)
                else:
                    sample=sample_plan(self.preview_plan,self.preview_elapsed,self.frozen_snapshot,self.frozen_mapping)
                    self.sim_frame={'joints':sample['joint_positions_rad_m'],'base_pose':sample['base_pose']}
                duration=plan_summary(self.preview_plan)['duration_s'];self.progress.setValue(int(1000*min(1,self.preview_elapsed/duration)))
                if self.preview_elapsed>=duration:self.preview_playing=False
            self.progress_label.setText(f'{self.preview_elapsed:05.1f}s'+(' · 完成' if not self.preview_playing else ''))
            base=self.sim_frame.get('base_pose')
            if base:
                xy=tuple(base['xyz'][:2])
                if not self.sim_trace or math.dist(xy,self.sim_trace[-1])>.001:self.sim_trace.append(xy)
                self.sim_trace=self.sim_trace[-2000:]
        def tick(self):
            now=time.monotonic();dt=min(.1,max(0.,now-self.last_tick));self.last_tick=now
            self._voice_call('set_media_busy',bool(self.welfare is not None and self.welfare.is_busy))
            try:
                if self.facility is not None:self.facility.refresh_measurements(now)
                if self.facility is not None and self.facility.active:
                    # Facility simulation bypasses physical client polling,
                    # heartbeat, preview authorization and all live-pose writes.
                    self.facility.tick(dt,now)
                    self.refresh_map_caption()
                    screenshot=getattr(args,'screenshot',None)
                    if screenshot and not self.screenshot_done and self.facility.last_image is not None:
                        self.save_screenshot(screenshot);self.screenshot_done=True
                    return
                self.ensure_studio_renderer()
                # Lease lives only on this GUI event loop, before rendering.
                # A blocked/closed window cannot keep renewing in a worker.
                if self.trial_client is not None:
                    self.trial_client.heartbeat()
                    if now-self.last_trial_read>=.1:self.refresh_trial();self.last_trial_read=now
                if now-self.last_read>=1/min(10.,args.rate_hz):
                    read_start=time.perf_counter()
                    measurements=self.facility.measurement_stream.latest()[1] if self.facility is not None else None
                    try:
                        self.social_state,self.social_input=display_control_records(helpers.get('display_control_dir',Path('/run/svtrobo-control')))
                        snapshot=measurements[0] if measurements is not None else read_snapshot(args.telemetry_dir,args.mapping)
                        if snapshot.get('error'):raise ValueError(snapshot['error'])
                        self.last_status=buffer.update(snapshot);self.snapshot=snapshot;self.count+=1;self.odom=self.trail.update(snapshot);self.error=None
                        if self.compiled_program and self.compiled_program.get('reference',{}).get('mapping_sha256')!=snapshot.get('mapping_sha256'):
                            self.invalidate_program_preview();self.trial_local_message='模型映射版本已改变，请重新预览并校验。';self.notice.setText(self.trial_local_message)
                        valid=sum(m.get('valid') is True for m in snapshot['modalities'].values());self.connection.setText(f'● {valid}/{len(snapshot["modalities"])} 数据流')
                        base_note={'current_local_estimate':'局部估计','held_previous_local_estimate':'底座位置保留','unobserved_CAD_origin':'底座使用未观测 CAD 原点'}.get(self.last_status.get('base_display'),'底座未知')
                        self.pose_hint.setText(f'{len(self.last_status.get("updated_joints",[]))} 映射 / {len(self.last_status.get("held_joints",[]))} 保留或未知 · '+base_note)
                    except (OSError,ValueError,TypeError,KeyError) as exc:
                        self.snapshot=invalid_display_snapshot(self.snapshot,'snapshot_read_error');self.odom=self.trail.update(self.snapshot)
                        measurements=(self.snapshot,{}, {},0.)
                        self.show_error('遥测读取失败，姿态冻结：'+str(exc));self.connection.setText('● 数据读取异常');self.pose_hint.setText('姿态保留 · 当前数据不可用')
                    self.refresh_images(measurements)
                    self.performance.add('telemetry_and_images',time.perf_counter()-read_start)
                    self.last_read=now
                if self.mode=='sim' and not self.display_active:self.advance_preview(dt)
                frame=buffer.frame() if self.mode=='live' or self.display_active else self.sim_frame
                if frame != self.last_pose_frame:
                    pose_start=time.perf_counter()
                    self.outside=pose.apply(frame);self.outside_seen.update(self.outside)
                    self.performance.add('kinematics',time.perf_counter()-pose_start)
                    self.last_pose_frame=copy.deepcopy(frame);self.pose_render_pending=True
                if self.follow.isChecked() and frame.get('base_pose'):
                    xyz=frame['base_pose']['xyz'];self.camera.lookat[:]=[xyz[0],xyz[1],xyz[2]+.88]
                trial_running=dict_value(self.trial_status.get('inputs')).get('execution_enabled') is True
                render_period=1/(8 if trial_running else 12) if self.pose_render_pending or self.preview_playing else 1.
                if not self.welfare_display_active and not self.isMinimized() and (self.last_render==0 or now-self.last_render>=render_period):
                    render_start=time.perf_counter()
                    if self.display_active and frame.get('base_pose'):
                        xyz=frame['base_pose']['xyz'];self.display_camera.lookat[:]=[xyz[0],xyz[1],xyz[2]+.88]
                    self.renderer.update_scene(pose.data,camera=self.display_camera if self.display_active else self.camera,scene_option=self.option);pixels=self.renderer.render()
                    image=QImage(pixels.data,pixels.shape[1],pixels.shape[0],pixels.strides[0],QImage.Format.Format_RGB888).copy()
                    if self.display_active:self.robot_display.set_robot_image(image)
                    else:self.viewport.show_image(image)
                    self.last_render=now
                    self.pose_render_pending=False
                    self.performance.add('render_and_present',time.perf_counter()-render_start)
                    if self.await_preview_render and not self.display_active and self.mode=='sim' and self.preview_kind=='compiled':
                        expected=self.await_preview_render
                        try:
                            self.trial_client.mark_preview_checked(expected[2],expected_key=expected);self.await_preview_render=None;self.trial_local_message='同一编译计划已完成关键帧校验并显示。'
                            self._voice_call('notify','preview_passed',context='planning',run_id=self._voice_preview_id)
                        except (OSError,ValueError,TypeError,KeyError) as exc:
                            self.await_preview_render=None;self.trial_client.invalidate_preview();self.trial_local_message='本地预览拒绝：'+str(exc)
                            self._voice_preview_failed()
                if self.measured_strip_visible() and now-self.last_strip_refresh>=.2:
                    self.update_measured_strip(self.snapshot or {},self.image_cache);self.last_strip_refresh=now
                if self.snapshot and now-self.last_cards>=.5:
                    self.refresh_display()
                    self.update_cards();current=self.odom.get('current') or {}
                    for key,value in [('x',current.get('x_m')),('y',current.get('y_m')),('yaw',math.degrees(current['yaw_rad']) if finite(current.get('yaw_rad')) else None),('path',self.odom.get('path_m'))]:self.metrics[key].setText(number_text(value,2))
                    self.odom_quality.setText('有效局部估计' if self.odom.get('valid') else '当前里程不可用')
                    if self.odom.get('coverage_complete') is False:self.odom_quality.setText(self.odom_quality.text()+' · 历史有缺口')
                    self.map.live=self.odom;self.map.sim=list(self.program_planned_trace or self.sim_trace)
                    base=self.sim_frame.get('base_pose') if self.mode=='sim' else None
                    if base:
                        w,x,y,z=base['quaternion_wxyz'];yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));self.map.current_sim={'x_m':base['xyz'][0],'y_m':base['xyz'][1],'yaw_rad':yaw};origin_label='冻结局部估计' if self.preview_reference_observed else '未观测 CAD 原点';self.sim_metric.setText(f'仿真 X {base["xyz"][0]:+.2f} / Y {base["xyz"][1]:+.2f} m\n航向 {math.degrees(yaw):+.1f}° · '+origin_label)
                    else:self.map.current_sim=None;self.sim_metric.setText('现场里程是局部估计\n不等于世界定位')
                    self.map.update();self.refresh_map_caption();self.last_cards=now
                    version=str(self.snapshot.get('mapping_sha256',''))[:12];self.statusBar().showMessage(ui_text(f'现场遥测 · 映射 {version} · {self.count} 帧 · 真机执行需匹配当前编译计划与单次票据'+(' · 当前读取异常' if self.error else '')))
                if self.snapshot and args.plan:
                    path=args.plan;args.plan=None;self.load_plan(path)
                screenshot=getattr(args,'screenshot',None)
                if screenshot and not self.screenshot_done and self.count>=2 and now-start>2.:
                    self.save_screenshot(screenshot);self.screenshot_done=True
            except Exception as exc:
                self.show_error('界面预览已暂停：'+str(exc));self.preview_playing=False
                if self.facility is not None and self.facility.active:self.facility.pause_on_error(exc)
                if self.renderer is None and not (self.facility is not None and self.facility.active):self.close()
        def save_screenshot(self,path=None):
            if isinstance(path,bool):path=None
            if path is None:path=QFileDialog.getSaveFileName(self,ui_text('保存工作台截图'),str(Path.cwd()/'log/twin_dashboard.png'),'PNG (*.png)')[0]
            if not path:return
            path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
            if not self.grab().save(str(path)):raise ValueError('无法保存窗口截图')
            self.statusBar().showMessage(ui_text('截图已保存：'+str(path)))
        def finish(self):
            if self.closed:return
            self.closed=True
            if hasattr(self,'timer'):self.timer.stop()
            self._voice_call('close')
            if self.welfare is not None:
                try:self.welfare.close_player()
                except Exception as exc:self.welfare_error='Player shutdown: '+str(exc)
            facility_report=self.facility.report() if self.facility is not None else None
            if self.facility is not None:self.facility.close()
            if self.trial_client is not None:self.trial_client.close()
            if self.renderer is not None:
                try:self.renderer.close()
                except Exception as exc:self.error='Renderer close: '+str(exc)
                finally:self.renderer=None
            report=helpers['report_state'](pose,buffer,self.last_status,self.outside,'qt_'+self.mode,self.count)
            report.update(ui='single_window_qt',outside_model_ranges_seen=sorted(self.outside_seen),odometry_view=self.odom,
                preview_kind=self.preview_kind,preview_elapsed_s=self.preview_elapsed,simulated_trace_xy=self.sim_trace,
                last_ui_error=self.error,hardware_execution_eligible=False)
            report['facility_simulation']=facility_report
            report['welfare_player']={'available':self.welfare is not None,
                'error':self.welfare_error,'autoplay':False,'motion_linked':False,
                'studio_fullscreen':self.welfare_display_active}
            report['engineer_voice']={'available':self.engineer_voice is not None,
                'status':self._voice_call('status') if self.engineer_voice is not None else None,
                'integration_error':self.engineer_voice_error,'output_only':True}
            report['performance']=self.performance.report()
            report['display_modalities']=dict_value(self.snapshot).get('modalities',{})
            report['display_snapshot_error']=dict_value(self.snapshot).get('presentation_error')
            report['display_images']={eye:{'valid':tile.full_image is not None,'verified_sha256':self.image_versions.get(eye)} for eye,tile in self.images.items()}
            report['read_only']=self.trial_client is None
            report['hardware_control_available']=self.trial_client is not None
            report['motion_plan_control']={'allowed_actions':'validated_compiled_semantic_steps_or_waypoints','free_qpos_execution_available':False,
                'last_backend_view':self.trial_status,'requests_submitted':list(self.trial_client.submitted) if self.trial_client else [],
                'client_close_error':self.trial_client.last_error if self.trial_client else None,
                'physical_execution_confirmation':'See timestamped backend/F710 trial logs; GUI requests alone do not prove motion.'}
            report['current_proposal']=self.current_proposal;report['compiled_plan_hash']=(self.compiled_program or {}).get('plan_hash');report['planned_trace_xy']=self.program_planned_trace
            display_source=self.robot_display.presentation_source
            report['fullscreen_display']={'active':self.display_active,'source':display_source,
                'data':self.facility.presentation_status if display_source=='simulation' and self.facility is not None else self.display_state,
                'live_only':display_source!='simulation'}
            if self.trial_client and any(r['action']=='execute' for r in self.trial_client.submitted):
                report['physical_execution_performed']=None
                report['physical_execution_requested']=True
            if self.route:report['navigation_preview']=self.route.status()
            if self.plan_loader:report['plan_preview']=self.plan_loader.metadata
            helpers['save_report'](args.report,report)
        def closeEvent(self,event):
            try:self.finish()
            finally:event.accept()

    window=None
    try:
        # Retain the partially constructed object so GL resources can be closed
        # and an error report written even if initialization raises.
        window=Window.__new__(Window);window.__init__();window.show()
        if (getattr(args,'scenario','studio')=='studio' and
                not getattr(args,'windowed',False) and getattr(args,'display_mode',False)):
            window.set_presentation(True,persist=False)
        return app.exec()
    finally:
        if window is not None and hasattr(window,'closed'):window.finish()
