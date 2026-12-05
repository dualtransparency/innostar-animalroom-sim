#!/usr/bin/env python3
"""Persistent preview/execute supervisor inside the existing coordinator owner.

Only backend state and per-execution leases are written. F710 remains the sole
base command publisher; native limb workers retain their device checks. Import
and prepare do not transmit any robot command.
"""
from contextlib import ExitStack
import json
import hashlib
import fcntl
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import social_session as ipc
from motion_program import compile_proposal, validate_program
from motion_plan_reference import capture_reference, program_blockers, program_warnings, validate_start
from motion_plan_policy import (UPPER_BODY_FAILURE_POLICY, POSTURE_BLOCKER_CODES,
                                base_only_route_proposal, warning_summary)
from motion_segment_control import SegmentController, SegmentControlError, controller_for_program
from social_base_monitor import BaseMotionMonitor, BaseMonitorError
from base_translation_trial import check_steering
from route_obstacle_guard import RouteObstacleGuard
from route_range_policy import load_route_range_policy, validate_policy
from route_obstacle_pause import RouteObstaclePause
from route_speed_limit import route_speed_limit
import motion_upper_recovery as upper_recovery
from route_recovery_runtime import LocalRecoveryExecution
from route_recovery_config import authorize_reference, load_settings as recovery_settings
from steering_preparation import (PreparationRollPending, PreparationExhausted,
                                  PreparationRecovery, write_preparation_sample)

TICK = .02
# Allow time to watch a route preview and review it. Every execute still
# revalidates fresh feedback, start pose, driver configuration and one-use ID.
TICKET_SECONDS = 600.
ROOT = Path(__file__).resolve().parents[1]


def execution_summary(result):
    """Bound live IPC; full per-tick/segment feedback stays in execution logs."""
    if not isinstance(result,dict):return result
    keys=('completed','stop_confirmed','error','log_dir','session_id','request_id',
          'ticket_id','plan_hash','f710_terminal_ack','fault_latched','recovery_required',
          'measured_distance_source','ground_distance_verified','checkpoint_path','range_policy',
          'upper_body_failure_policy','upper_body_skipped','upper_body_completed','base_completed')
    summary={k:(v[:2000] if isinstance(v,str) else v) for k in keys
             if (v:=result.get(k)) is not None and isinstance(v,(str,bool,int,float))}
    summary['segments_completed']=len(result.get('segments',[]))
    summary['local_recovery_steps']=len(result.get('local_recovery_steps',[]))
    summary['local_recovery_path_m']=sum(item.get('candidate',{}).get('distance_m',0.)
        for item in result.get('local_recovery_steps',[]) if isinstance(item,dict))
    summary['warnings']=warning_summary(result.get('warnings'))
    if isinstance(result.get('obstacle_guard'),dict):
        summary['obstacle_guard']={k:result['obstacle_guard'].get(k) for k in
            ('action','state','reason','counts','invalid_channels','valid_channels',
             'missing_range_policy','degraded','mapping_verified')}
    return summary


def history_summary(history):
    if not isinstance(history,dict):return history
    keys=('session_id','request_id','ticket_id','plan_hash','phase','stop_confirmed','finished_monotonic_s')
    return dict({k:history.get(k) for k in keys},result=execution_summary(history.get('result')))


def guarded_route(program):
    return (program.get('source',{}).get('type') in ('route','waypoints') or
            bool(program.get('reference',{}).get('environment_context')))


def route_range_status(program,*,distance=None,odometry=None,now=None,range_policy='required'):
    """Read-only admission for range-protected routes; no robot IO."""
    if not guarded_route(program):return None
    distance=read_optional('/run/svtrobo-telemetry/distance.json') if distance is None else distance
    odometry=read_optional('/run/svtrobo-telemetry/wheel_odometry.json') if odometry is None else dict(odometry)
    if number(odometry.get('monotonic_ns')):odometry['monotonic_s']=odometry['monotonic_ns']/1e9
    now=time.monotonic() if now is None else now
    goal=program['segments'][0]['target_pose_xyyaw'][:2]
    return RouteObstacleGuard(ipc.BOOT,missing_range_policy=validate_policy(range_policy)).step(
        distance,odometry,goal,now,stationary=True)


def driver_configuration():
    """Installed and launch override files must retain the qualified IK mode."""
    import yaml
    paths = [ROOT/'src/svtrobo_swerve/config/params.yaml',
             ROOT/'install/svtrobo_swerve/share/svtrobo_swerve/config/params.yaml',
             ROOT/'src/svtrobo_swerve/config/manual_base.yaml']
    texts = [p.read_bytes() for p in paths]
    ipc.require(texts[0] == texts[1], 'Installed driver configuration differs from source')
    params = yaml.safe_load(texts[1])['/**']['ros__parameters']
    overrides = yaml.safe_load(texts[2])['/**']['ros__parameters']
    enabled = overrides.get('control.enable_flip', params.get('control',{}).get('enable_flip'))
    ipc.require(enabled is True, 'Compiled four-wheel preparation requires control.enable_flip=true')
    # Pin the sensing policy together with the driver configuration reviewed
    # during preparation. A later policy change invalidates that ticket.
    texts.append(('route_missing_range_policy='+load_route_range_policy()).encode())
    texts.append(('upper_body_failure_policy='+UPPER_BODY_FAILURE_POLICY).encode())
    texts.append(json.dumps(recovery_settings(), sort_keys=True, allow_nan=False).encode())
    return hashlib.sha256(b'\0'.join(texts)).hexdigest()


def read_optional(path):
    try:
        value = ipc.read(path)
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def number(v):
    try: return type(v) in (int, float) and math.isfinite(v)
    except OverflowError: return False


def preview_input(record, endpoint, now):
    """Permit file-only preparation while manual A is on and output is quiet."""
    return (endpoint.fresh(record, now=now) and record.get('ready') is True
        and record.get('neutral') is True and type(record.get('manual_armed')) is bool
        and record.get('arm_resident_owner') is None and record.get('other_control_busy') is False
        and all(record.get(k) is False for k in ('active','awaiting_terminal','execution_enabled'))
        and record.get('sent_twist') == [0.,0.,0.])


def idle_input(record, endpoint, now):
    """Actual execution still requires manual control to be explicitly released."""
    return preview_input(record,endpoint,now) and record.get('manual_armed') is False


def matching_steering(record, headings, now):
    s = record.get('steering_feedback')
    if not isinstance(s, dict) or s.get('mode') != 2: return False
    targets = s.get('target_headings')
    if not (isinstance(targets,list) and len(targets)==4 and all(number(v) for v in targets)
            and all(abs(math.remainder(a-b,2*math.pi)) <= 1e-6 for a,b in zip(targets,headings))): return False
    keys = ('max_error','feedback_age','received_monotonic_s','source_monotonic_s')
    if not all(number(s.get(k)) for k in keys): return False
    return (s.get('active') is True and s.get('ready') is True
        and 0 <= now-s['received_monotonic_s'] <= .15
        and 0 <= now-s['source_monotonic_s'] <= .15
        and s['source_monotonic_s'] <= s['received_monotonic_s']
        and 0 <= s['feedback_age'] and now-s['source_monotonic_s']+s['feedback_age'] <= .15
        and 0 <= s['max_error'] <= .04)


def actual_steering(odom, headings, now):
    evidence = check_steering(odom, now, aligned=False)
    if headings is not None:
        ipc.require(all(abs(math.remainder(a-b,2*math.pi)) <= .04
                        for a,b in zip(evidence['steering_rad'],headings)),
                    'Actual four-wheel steering differs from prepared directions')
    return evidence


class MotionPlanServer:
    """tick() is called by the normal coordinator only while its action is idle."""
    def __init__(self, coordinator, log_root, *, run_dir=ipc.RUN, clock=time.monotonic):
        self.coord, self.log_root, self.clock = coordinator, Path(log_root), clock
        self.range_policy = load_route_range_policy()
        self.obstacle_response = 'pause_resume'
        self.run_dir = Path(run_dir)
        self.request_path = self.run_dir/'svtrobo-motion-plan-request.json'
        self.heartbeat_path = self.run_dir/'svtrobo-motion-plan-heartbeat.json'
        self.endpoint = ipc.MotionPlanEndpoint(str(uuid.uuid4()),run_dir=run_dir,clock=clock)
        self.prepared = self.last_execution = self.result = None
        self.prepare_error = None
        self.request_id = None
        self.seen = set()
        self.fault = False
        self.reason = '等待选择计划并预览'
        self.terminal_pending = False
        self.terminal_started = None
        old = read_optional(self.endpoint.INPUT)
        old_state = read_optional(self.endpoint.OUTPUT)
        pending = (old.get('boot_id') == ipc.BOOT and
                   any(old.get(k) is True for k in ('active','awaiting_terminal','execution_enabled')))
        unverified = (old_state.get('boot_id') == ipc.BOOT and
                      (old_state.get('fault_latched') is True or old_state.get('recovery_required') is True
                       or old_state.get('request_id') and old_state.get('stop_confirmed') is not True))
        if pending or unverified:
            # Keep the original identity to withhold a false restart ACK.
            session = old.get('session_id') or old_state.get('session_id')
            ticket = old.get('ticket_id') or old_state.get('ticket_id')
            digest = old.get('plan_hash') or old_state.get('plan_hash')
            if isinstance(session,str) and session:
                try: self.endpoint = ipc.MotionPlanEndpoint(session,ticket,digest,run_dir=run_dir,clock=clock)
                except RuntimeError: pass
            self.request_id = old.get('request_id') or old_state.get('request_id')
            self.fault, self.reason = True, '重启前执行停止状态未确认，需要恢复检查'
        initial_request = read_optional(self.request_path)
        if initial_request.get('request_id'): self.seen.add(initial_request['request_id'])

    def emit(self, phase='aborted', **fields):
        fields['facility_environment_protocol']=1
        fields.setdefault('range_policy',self.range_policy)
        fields.setdefault('obstacle_response',self.obstacle_response)
        fields.setdefault('last_execution',self.last_execution)
        fields['last_execution']=history_summary(fields['last_execution'])
        if 'result' in fields:fields['result']=execution_summary(fields['result'])
        fields.setdefault('prepare_error',self.prepare_error)
        fields.setdefault('fault_latched',self.fault)
        fields.setdefault('recovery_required',self.fault)
        self.endpoint.prepared = self.prepared
        self.endpoint.write(self.endpoint.OUTPUT,self.endpoint.stamped(
            phase=phase,request_id=self.request_id,**fields))

    def _heartbeat(self, owner):
        h = read_optional(self.heartbeat_path)
        now = self.clock()
        return (h.get('schema_version')==1 and h.get('kind')=='gui_motion_plan_heartbeat_v1'
                and h.get('ui_owner_id')==owner and self.endpoint._time_fresh(h,.5,now))

    def prepare(self, request, now):
        incoming = read_optional(self.endpoint.INPUT)
        # Another writer can update these files after tick() sampled its clock.
        # Sample after each read, without accepting a genuinely future stamp.
        now = self.clock()
        ipc.require(preview_input(incoming,self.endpoint,now),
                    '准备计划需要手柄回中、输出归零且其他控制器空闲；A可保持开启')
        ipc.require(self._heartbeat(request.get('ui_owner_id')),'界面心跳不可用')
        ipc.require(load_route_range_policy()==self.range_policy,
                    '测距策略已更改，请在空闲时重新加载后台并重新预览')
        reference = capture_reference()
        authorize_reference(reference, (request.get('proposal') or {}).get('source'))
        configuration_sha256 = driver_configuration()
        program = compile_proposal(request.get('proposal'),reference)
        blockers = program_blockers(program)
        warnings = program_warnings(program)
        if 'local_recovery_policy' in reference:
            warnings.append(dict(code='bounded_local_recovery', message=
                '本路线允许低速退离/侧移后接回原目标；每步≤20cm、总恢复路径≤1m。'
                '四路单点测距不覆盖完整车身扫掠空间，仍需现场观察。'))
        upper_body_skipped = False
        posture_blockers = [item for item in blockers if item.get('code') in POSTURE_BLOCKER_CODES]
        # Environment guarding also applies to explicit stationary arm/hand
        # tasks. Such a task must retain its requested cue and blocker; only
        # navigation routes may offer the existing optional-expression fallback.
        optional_upper_body = program.get('source', {}).get('type') in ('route', 'waypoints')
        if optional_upper_body and program['needs_arms'] and posture_blockers:
            # Changing optional expression is a new compiled artifact, before
            # preview/authorization. Never silently alter an executing program.
            candidate = compile_proposal(base_only_route_proposal(request['proposal']), reference)
            remaining = [item for item in blockers if item.get('code') not in POSTURE_BLOCKER_CODES]
            for item in program_blockers(candidate):
                if item not in remaining:
                    remaining.append(item)
            program, blockers, upper_body_skipped = candidate, remaining, True
            warnings.append(dict(code='upper_body_skipped',
                message='本路线臂手起始姿态或动作目标不适合，预览已改为仅底盘；不会使能臂手。'))
            warnings.extend(dict(code='upper_body_posture_advisory',message=item['message'])
                            for item in posture_blockers)
        environment=program['reference'].get('environment_context')
        execution_range_policy=environment['range_policy'] if environment else self.range_policy
        ranges=route_range_status(program,range_policy=execution_range_policy)
        if ranges and ranges['action']!='continue':
            blockers.append(dict(code='range_feedback',message='巡游测距反馈未就绪：'+ranges['reason']+
                ('；通道：'+','.join(ranges['invalid_channels']) if ranges['invalid_channels'] else '')))
        # Instantiate each controller now: incompatible integer RPM/geometry is
        # a visible preparation blocker, never discovered after enabling limbs.
        for s in program['segments']:
            try: controller_for_program(s,program,ipc.BOOT)
            except (ValueError,RuntimeError) as exc:
                blockers.append(dict(code='base_controller',message=str(exc)))
        self.prepared = dict(ticket_id=str(uuid.uuid4()),plan_hash=program['plan_hash'],
            program=program,eligible=not blockers,blockers=blockers,
            warnings=warning_summary(warnings),upper_body_skipped=upper_body_skipped,
            upper_body_failure_policy=(UPPER_BODY_FAILURE_POLICY if optional_upper_body else 'stop_all'),
            range_policy=execution_range_policy,range_status=ranges,
            obstacle_response=self.obstacle_response,
            expires_monotonic_s=self.clock()+TICKET_SECONDS,
            driver_configuration_sha256=configuration_sha256,
            prepare_request_id=request['request_id'],ui_owner_id=request['ui_owner_id'])
        self.endpoint.ticket_id,self.endpoint.plan_hash = self.prepared['ticket_id'],program['plan_hash']
        self.reason = '编译完成，请查看预览后点击执行一次' if not blockers else '计划存在待解决的检查项'

    def tick(self, *, normal_fault=False):
        now = self.clock()
        incoming = read_optional(self.endpoint.INPUT)
        if normal_fault:
            self.emit(stage='unavailable',stop_confirmed=False,reason='日常控制器停止状态待恢复')
            return
        if self.fault:
            self.emit('preparing',stage='fault_latched',stop_confirmed=False,reason=self.reason,result=self.result)
            return
        if self.terminal_pending:
            matched = (self.endpoint.fresh(incoming) and incoming.get('session_id')==self.endpoint.session_id
                and incoming.get('request_id')==self.request_id and incoming.get('ticket_id')==self.endpoint.ticket_id
                and incoming.get('plan_hash')==self.endpoint.plan_hash
                and all(incoming.get(k) is False for k in ('active','awaiting_terminal','execution_enabled')))
            if matched:
                self.result['f710_terminal_ack'] = True
                self.last_execution['result'] = self.result
                ipc.write(Path(self.result['log_dir'])/'result.json',self.result)
                self.terminal_pending = False
                self.request_id = None
                self.prepared = None
                self.endpoint.context_fields = {}
                self.reason = '上一计划已停止，可选择并预览下一项'
            elif now-self.terminal_started > 3.:
                self.fault = True
                self.reason = 'F710未确认执行终态，保持停止等待恢复'
            else:
                self._terminal_emit()
                return
        if self.fault:
            self.emit('preparing',stage='fault_latched',stop_confirmed=False,reason=self.reason,result=self.result)
            return
        # Consume acceptance before a later preparation can replace the ticket.
        if (self.endpoint.fresh(incoming) and incoming.get('session_id')==self.endpoint.session_id
                and (incoming.get('active') is True or incoming.get('awaiting_terminal') is True)):
            ipc.require(self.prepared is not None and incoming.get('ticket_id')==self.prepared['ticket_id']
                        and incoming.get('plan_hash')==self.prepared['plan_hash'], 'Accepted ticket unavailable')
            self.request_id = incoming['request_id']
            self.endpoint.context_fields = dict(active_segment_index=0,
                active_segment_count=len(self.prepared['program']['segments']),
                active_segment_kind=self.prepared['program']['segments'][0]['base_type'])
            self.emit('preparing',stage='request_accepted')
            self.result = PlanExecution(self,self.prepared['program'],incoming).run()
            self.fault = not self.result['stop_confirmed']
            self.last_execution = dict(session_id=self.endpoint.session_id,request_id=self.request_id,
                ticket_id=self.endpoint.ticket_id,plan_hash=self.endpoint.plan_hash,
                phase='finished' if self.result['completed'] else 'aborted',
                stop_confirmed=self.result['stop_confirmed'],result=self.result,finished_monotonic_s=self.clock())
            self.terminal_pending = not self.fault
            self.terminal_started = self.clock()
            self.reason = self.result.get('error') or '执行完成'
            self._terminal_emit()
            return
        request = read_optional(self.request_path)
        rid = request.get('request_id')
        if isinstance(rid,str) and rid and rid not in self.seen:
            self.seen.add(rid)
            if len(self.seen)>4096:
                self.fault=True;self.reason='请求历史达到上限，请在空闲状态重启服务';return
            if (request.get('schema_version')==1 and request.get('kind')=='gui_motion_plan_v1'
                    and request.get('session_id')==self.endpoint.session_id
                    and self.endpoint._time_fresh(request,1.,now) and request.get('action')=='prepare'):
                self.prepared = None
                self.prepare_error = None
                try: self.prepare(request,now)
                except (OSError,ValueError,RuntimeError,KeyError,TypeError,OverflowError) as exc:
                    self.reason = '无法准备计划：'+str(exc)
                    self.prepare_error = dict(prepare_request_id=rid,
                        ui_owner_id=request.get('ui_owner_id'),message=self.reason)
        idle = idle_input(incoming,self.endpoint,now)
        eligible = bool(idle and self.prepared and self.prepared['eligible']
                        and now<self.prepared['expires_monotonic_s'])
        self.emit(stage='ready' if eligible else 'idle',
                  can_prepare=preview_input(incoming,self.endpoint,now),can_execute=eligible,
                  stop_confirmed=True,reason=self.reason)

    def _terminal_emit(self):
        self.emit('preparing' if self.fault else ('finished' if self.result['completed'] else 'aborted'),
            stage='fault_latched' if self.fault else 'terminal',stop_confirmed=not self.fault,
            result=self.result,reason=self.reason,log_dir=self.result.get('log_dir'))

    def shutdown(self):
        self.prepared=None
        self.emit('preparing' if self.fault else 'aborted',stage='stopped',
                  stop_confirmed=not self.fault,reason='coordinator_stopped',result=self.result)


class PlanExecution(LocalRecoveryExecution):
    def __init__(self,server,program,accepted):
        self.server,self.coord,self.session = server,server.coord,server.endpoint
        self.program,self.accepted = validate_program(program),accepted
        self.request_id = accepted['request_id']
        self.folder = server.log_root/(time.strftime('%Y%m%d_%H%M%S')+'_'+self.request_id[:8])
        self.workers,self.handles = {},[]
        self.monitor = None
        self.index,self.elapsed,self.public_phase,self.lease_phase = 0,0.,'preparing','preparing'
        self.lease_enabled=False
        self.query_reserved=False
        self.query_handle=None
        self.upper_policy=server.prepared.get('upper_body_failure_policy','stop_all')
        self.upper_recovery=None
        self.upper_proof=None
        self.upper_degraded=False
        self.arm_last_checked_state={}
        self.range_policy=validate_policy(server.prepared.get('range_policy','required'))
        self.obstacle_guard=(RouteObstacleGuard(ipc.BOOT,missing_range_policy=self.range_policy)
                             if guarded_route(self.program) else None)
        self.pause_monitor=(RouteObstaclePause(ipc.BOOT) if self.obstacle_guard is not None
                            and server.prepared.get('obstacle_response')=='pause_resume' else None)
        self.speed_status=None
        self.obstacle_status=None
        self.result=dict(completed=False,stop_confirmed=False,error=None,log_dir=str(self.folder),
            session_id=self.session.session_id,request_id=self.request_id,ticket_id=self.session.ticket_id,
            plan_hash=self.session.plan_hash,range_policy=self.range_policy,measured_distance_source='wheel_odometry',
            ground_distance_verified=False,segments=[])
        self.result.update(base_completed=False,upper_body_completed=False,
            upper_body_skipped=server.prepared.get('upper_body_skipped') is True,
            upper_body_failure_policy=self.upper_policy,
            warnings=[dict(w) for w in server.prepared.get('warnings',[]) if isinstance(w,dict)])
        self.runtime_segment=None
        self.init_local_recovery()

    def check(self):
        ipc.require(not self.coord.STOPPED,'Coordinator stopping')
        return self.session.check_request(self.request_id)

    def publish(self,stage,*,velocity=None,headings=None,tracking=None,stationary=True):
        if self.local_branch and self.local_branch.get('phase')=='cancelled':
            if stage in ('stopping','verifying_stopped','cleanup_fault'):
                # Cleanup obtains its own independent stop proof. Never renew a
                # cancelled lease from a stale/closed preparation monitor.
                self.local_branch=None
                self.local_status['stop_confirmed']=False
            else:
                ipc.require(not any(velocity or []) and headings is None,
                            'Cancelled step cannot command motion or steering')
                ipc.require(self.monitor is not None,'Cancelled step has no stop monitor')
                try:self.monitor.health(stationary=True)
                except Exception:
                    self.local_status['stop_confirmed']=False
                    raise
                self.local_status.update(stop_confirmed=True,cancelled_step_id=self.local_branch['id'])
        self.last_published_stage=stage
        self.session.context_fields = dict(active_segment_index=self.index,
            active_segment_count=len(self.program['segments']),
            active_segment_kind=self.program['segments'][self.index]['base_type'],
            upper_query_reserved=self.query_reserved,
            upper_body_failure_policy=self.upper_policy,
            upper_body_skipped=self.result.get('upper_body_skipped',False),
            upper_body_warning=(self.result['warnings'][-1].get('message','') if self.result['warnings'] else ''))
        self.server.emit(self.public_phase,stage=stage,base_velocity=list(velocity or [0.,0.,0.]),
            steering_prepare_headings=headings,tracking=tracking,log_dir=str(self.folder),
            obstacle_guard=self.obstacle_status,local_recovery=self.local_branch,
            local_recovery_status=self.local_status)
        if self.lease_enabled:
            ipc.write(self.folder/'lease.json',ipc.stamped(schema_version=1,kind='motion_program_lease_v1',
                session_id=self.session.session_id,request_id=self.request_id,ticket_id=self.session.ticket_id,
                plan_hash=self.session.plan_hash,phase=self.lease_phase,segment_index=self.index,
                segment_elapsed_s=self.elapsed,stationary=stationary,**{'continue':True}))

    def states(self,*,required=False):
        if self.upper_degraded:
            self.upper_proof.observe(read_optional('/run/svtrobo-telemetry/upper_body.json'),
                                     time.monotonic(),wheels_stopped=False)
            return {}
        if self.upper_recovery is not None:
            self.advance_upper_recovery()
            return {}
        records={}
        for part,proc in self.workers.items():
            exited=proc.poll() is not None
            state=read_optional(self.folder/f'{part}_state.json')
            if part=='arms' and self.begin_upper_recovery(state):
                return {}
            ipc.require(not exited,f'{part} worker exited before finish')
            if not state:
                ipc.require(not required,f'{part} state unavailable');continue
            ipc.require(ipc.fresh(state,.25),f'{part} state stale')
            ipc.require(all(state.get(k)==v for k,v in dict(session_id=self.session.session_id,
                request_id=self.request_id,ticket_id=self.session.ticket_id,plan_hash=self.session.plan_hash).items()),
                f'{part} state identity changed')
            ipc.require(state.get('phase') in ('preparing','preload','enable','ramp','ready',
                                             'running','segment_complete','motion_complete'),
                        f'{part} stopped: '+str(state.get('error')))
            if required:
                ipc.require(state.get('segment_index') == self.index and state.get('phase') in
                            ('running','segment_complete','motion_complete'),
                            f'{part} active segment/phase mismatch')
            records[part]=state
            if part=='arms':self.arm_last_checked_state=state
        return records

    def upper_identity(self):
        return dict(session_id=self.session.session_id,request_id=self.request_id,
                    ticket_id=self.session.ticket_id,plan_hash=self.session.plan_hash,
                    segment_index=self.index)

    def begin_upper_recovery(self,state):
        """Revoke expression only; the original base segment and ticket stay owned."""
        if (self.upper_policy != UPPER_BODY_FAILURE_POLICY or not guarded_route(self.program)
                or self.upper_recovery is not None or self.upper_degraded):return False
        result=state.get('result') if isinstance(state,dict) else None
        error=state.get('error') or (result.get('error') if isinstance(result,dict) else None)
        joint=upper_recovery.speed_joint(error)
        if not joint or state.get('phase') not in ('stopping','aborted'):return False
        ipc.require(ipc.fresh(state,.25) and upper_recovery.match_identity(state,self.upper_identity()),
                    'Upper speed failure identity/freshness invalid')
        self.upper_recovery=dict(started=time.monotonic(),joint=joint,error=error,results=None)
        self.result['warnings'].append(dict(code='upper_body_speed_degraded',joint=joint,
            message='臂手速度保护已触发，正在停车并确认上身停止：'+error,
            action=UPPER_BODY_FAILURE_POLICY))
        self.lease_enabled=False
        self.publish('limbs_degrading')  # sole base publisher sees zero first
        ipc.write(self.folder/'lease.json',ipc.stamped(**{'continue':False,'phase':'stopping'}))
        for proc in self.workers.values():
            if proc.poll() is None:proc.send_signal(signal.SIGTERM)
        return True

    def advance_upper_recovery(self):
        """One nonblocking cleanup/proof step; no guardian writes or automatic retry."""
        recovery=self.upper_recovery
        now=time.monotonic()
        ipc.require(now-recovery['started'] <= upper_recovery.RECOVERY_TIMEOUT_S,
                    'Upper-body stop confirmation timed out; entire route stopped')
        self.publish('limbs_degrading')
        if any(proc.poll() is None for proc in self.workers.values()):return
        if recovery['results'] is None:
            ipc.require(all(proc.returncode==0 for proc in self.workers.values()),
                        'Upper worker crashed; base-only continuation rejected')
            identity=self.upper_identity()
            results={part:read_optional(self.folder/f'{part}_result.json') for part in self.workers}
            upper_recovery.validate_speed_abort(results.get('arms',{}),
                read_optional(self.folder/'arms_before.json'),self.program,identity,
                recovery['started'],self.arm_last_checked_state)
            for part in self.workers:
                terminal=read_optional(self.folder/f'{part}_state.json')
                ipc.require(ipc.fresh(terminal,upper_recovery.RECOVERY_TIMEOUT_S+.25)
                            and terminal.get('monotonic_s',-1) >= recovery['started']-.25
                            and upper_recovery.match_identity(terminal,identity)
                            and terminal.get('phase') in ('aborted','finished'),
                            part+' terminal identity/freshness invalid')
            cleanup=self.coord.cleanup_confirmed(self.folder,self.workers)
            ipc.require(cleanup.get('workers_dead') is True and cleanup.get('stop_confirmed') is True,
                        'Upper-body cleanup unconfirmed; continuation rejected')
            targets=upper_recovery.stopped_worker_targets(results,
                read_optional(self.folder/'hands_before.json'),identity,set(self.workers))
            recovery['results']=results
            self.result['upper_body_cleanup']=cleanup
            self.result.update(results)
            # Closing only this EX query handle restores the read-only reader.
            # Arm and hand command locks stay in the outer ExitStack throughout.
            if self.query_handle is not None:self.query_handle.close();self.query_handle=None
            self.query_reserved=False
            self.upper_proof=upper_recovery.UpperStoppedProof(ipc.BOOT,now,targets)
            self.publish('limbs_degrading')
            return
        self.monitor.poll()
        wheels_stopped=False
        try:self.monitor.health(stationary=True);wheels_stopped=True
        except BaseMonitorError:
            if self.monitor.error:raise
        upper=read_optional('/run/svtrobo-telemetry/upper_body.json')
        observed=time.monotonic()
        def record_proof(outcome,reason=''):
            # Bounded diagnostic evidence in the final execution result, never
            # in live command IPC: at most 24 snapshots, normally at 10 Hz.
            log=self.result.setdefault('upper_body_recovery_proof',dict(observations=0,samples=[]))
            log['observations']+=1
            log['last_outcome'],log['last_reason']=outcome,str(reason)[:300]
            samples=log['samples']
            if samples and outcome not in ('failed','ready') and observed-samples[-1]['observed_monotonic_s']<.1:return
            def scalar(value):
                if isinstance(value,str):return value[:160]
                if type(value) is float and not math.isfinite(value):return repr(value)
                return value if value is None or type(value) in (bool,int,float) else None
            def select(value,keys):
                return {key:scalar(value.get(key)) for key in keys} if isinstance(value,dict) else {}
            snapshot=dict(observed_monotonic_s=observed,released_monotonic_s=self.upper_proof.released_s,
                stable_since_monotonic_s=self.upper_proof.since,wheels_stopped=wheels_stopped,
                outcome=outcome,reason=str(reason)[:300],header=select(upper,
                    ('kind','boot_id','online','monotonic_ns','timestamp_source','paused_for_controller')),
                arms={},hands={})
            for bus,side in upper_recovery.SIDES.items():
                arms=upper.get('arms',{}).get(side,{}) if isinstance(upper,dict) and isinstance(upper.get('arms'),dict) else {}
                for motor in range(1,8):
                    item=arms.get(str(motor),{}) if isinstance(arms,dict) else {}
                    snapshot['arms'][f'{bus}:{motor}']=select(item,('valid','bus','monotonic_ns',
                        'status_nibble','position_rad','velocity_rad_s','reported_torque_Nm',
                        'mos_temperature_C','rotor_temperature_C'))
                hand=upper.get('hands',{}).get(side,{}) if isinstance(upper,dict) and isinstance(upper.get('hands'),dict) else {}
                entry=select(hand,('valid','bus','can_id'));entry['fields']={}
                fields=hand.get('fields',{}) if isinstance(hand,dict) else {}
                for field in ('position_raw','temperature_raw','fault_raw'):
                    item=fields.get(field,{}) if isinstance(fields,dict) else {}
                    data=select(item,('monotonic_ns',))
                    values=item.get('values') if isinstance(item,dict) else None
                    data['values']=[scalar(v) for v in values[:6]] if isinstance(values,list) else None
                    entry['fields'][field]=data
                snapshot['hands'][bus]=entry
            samples.append(snapshot);del samples[:-24]
        try:
            ready=self.upper_proof.observe(upper,observed,wheels_stopped=wheels_stopped)
        except upper_recovery.UpperProofPending as exc:
            recovery['waiting_reason']=str(exc)
            record_proof('waiting',exc)
            return
        except RuntimeError as exc:
            record_proof('failed',exc)
            raise
        record_proof('ready' if ready else 'waiting','' if ready else 'continuous stopped interval pending')
        if ready:
            self.upper_degraded=True
            self.result['upper_body_skipped']=True
            self.result['warnings'][-1]['message']='上身速度保护后已确认臂手停止，仅继续原底盘路线：'+recovery['error']
            recovery['confirmed_monotonic_s']=time.monotonic()
            self.result['upper_body_recovery']=dict(started_monotonic_s=recovery['started'],
                confirmed_monotonic_s=recovery['confirmed_monotonic_s'],joint=recovery['joint'])

    def check_obstacles(self,odom,now,*,stationary=False):
        if self.obstacle_guard is None:return None
        distance=read_optional('/run/svtrobo-telemetry/distance.json')
        # Time is sampled after file IO: genuine future/stale samples still fail.
        now=max(now,time.monotonic())
        segment=self.runtime_segment or self.program['segments'][self.index]
        goal=segment['target_pose_xyyaw'][:2]
        if getattr(self,'pause_monitor',None) is not None:
            self.speed_status=route_speed_limit(segment,odom,distance,ipc.BOOT,now)
            confirmed=stationary
            if self.pause_monitor.active and not confirmed:
                try:self.monitor.health(stationary=True);confirmed=True
                except BaseMonitorError:
                    if self.monitor.error:raise
            self.obstacle_status=self.pause_monitor.step(distance,odom,goal,now,
                stationary_confirmed=confirmed,
                brake_required_directions=self.speed_status['brake_required_directions'],
                safe_release_m=self.speed_status['safe_release_m'])
            self.obstacle_status['missing_range_policy']=self.range_policy
            if self.range_policy=='required':
                strict=self.obstacle_guard.step(distance,odom,goal,now,stationary=confirmed)
                if strict['action'] in ('wait','abort'):self.obstacle_status=strict
                elif self.obstacle_status['action']=='resume':
                    self.obstacle_guard=RouteObstacleGuard(ipc.BOOT)
        else:
            self.obstacle_status=self.obstacle_guard.step(distance,odom,goal,now,stationary=stationary)
        self.monitor.set_stationary_pause(
            self.obstacle_status['action'] in ('pause','hold')
            and math.hypot(odom['vx_m_s'],odom['vy_m_s']) <= .003
            and abs(odom['wz_rad_s']) <= .015)
        if self.obstacle_status['action'] in ('continue','resume'):return self.obstacle_status
        if self.obstacle_status['action'] in ('pause','hold'):
            self.publish('obstacle_held' if self.obstacle_status['action']=='hold' else 'obstacle_paused',
                         stationary=stationary)
            return self.obstacle_status
        if self.obstacle_status['action']=='wait':
            # Preparing workers require the independently confirmed stationary
            # lease. During motion a zero command alone is not a stop proof.
            self.publish('range_wait',stationary=stationary)
            return self.obstacle_status
        self.result['obstacle_guard']=self.obstacle_status
        self.publish('obstacle_stop')
        checkpoint=dict(schema_version=1,kind='interrupted_route',boot_id=ipc.BOOT,
            odometry_identity={k:odom.get(k) for k in ('boot_id','session_id','calibration_id')},
            original_program_path=str(self.folder/'program.json'),original_plan_hash=self.session.plan_hash,
            next_segment_index=self.index,
            remaining_targets_xyyaw=[s['target_pose_xyyaw'] for s in self.program['segments'][self.index:]],
            last_observed_pose_xyyaw=[odom.get(k) for k in ('x_m','y_m','yaw_rad')],
            upper_body_cue='gentle_wave' if self.program.get('needs_arms') or self.program.get('needs_hands') else 'none',
            reason=self.obstacle_status['reason'],automatic_resume_allowed=False,
            stop_confirmed=False,requires_new_preview=True)
        path=self.folder/'interrupted_route.json';ipc.write(path,checkpoint)
        self.result['checkpoint_path']=str(path)
        raise RuntimeError('巡游测距保护停止：'+self.obstacle_status['reason'])

    def stationary(self,timeout=2.):
        deadline=time.monotonic()+timeout
        while True:
            record=self.check()
            ipc.require(record.get('sent_twist')==[0.,0.,0.],'Drive output nonzero during zero handoff')
            self.publish('checking_wheels')
            self.monitor.poll()
            try: return self.monitor.health(stationary=True)
            except BaseMonitorError:
                if self.monitor.error or time.monotonic()>=deadline:raise
            if self.workers:self.states()
            time.sleep(TICK)

    def prepare_steering(self,controller):
        headings=controller.expected_steering_headings()
        if headings is None:return
        self.monitor.reset_distance()
        recovery=PreparationRecovery(time.monotonic())
        warned=False
        while True:
            now=time.monotonic();record=self.check()
            ipc.require(record.get('sent_twist')==[0.,0.,0.],'Nonzero drive during steering')
            self.monitor.poll();wheels=self.monitor.health()
            rolling=False
            try:rpm,travel=self.coord.validate_preparation_wheels(wheels)
            except PreparationRollPending as exc:rpm,travel,rolling=exc.rpm,exc.travel_m,True
            odom=self.coord.read_distance_odometry();now=time.monotonic()
            fingerprint=controller._validate(odom,now);controller._remember(odom,now,fingerprint)
            stationary=False
            try:self.monitor.health(stationary=True);stationary=True
            except BaseMonitorError as exc:
                if self.monitor.error or not str(exc).startswith('NOT_STATIONARY_'):raise
            state=recovery.observe(now,rpm=rpm,travel_m=travel,rolling=rolling,
                ready=matching_steering(record,headings,now),stationary=stationary)
            if state['first_roll'] and not warned:
                self.result.setdefault('warnings',[]).append(dict(code='steering_passive_roll',
                    segment_index=self.index,**state['first_roll'],
                    message=f"转舵时轮速 {state['first_roll']['max_prepare_rpm']:.1f} RPM，已撤转舵并等待停稳后重试。"))
                warned=True
            stage=('steering_alignment' if state['send_headings'] else
                   'steering_settling' if state['phase'] in ('settling','held') else 'steering_release')
            write_preparation_sample(getattr(self,'preparation_log',None),now=now,source='route',
                state=state,wheels=wheels,odometry=odom)
            self.publish(stage,headings=headings if state['send_headings'] else None,
                         tracking=dict(steering_preparation=state,base_velocity=[0.,0.,0.]))
            if self.workers:self.states()
            if state['done']:return
            if state['exhausted']:raise PreparationExhausted(state['reason'])
            time.sleep(TICK)

    def spawn(self):
        self.lease_enabled=True
        self.publish('preparing_limbs')
        for part,needed in (('arms',self.program['needs_arms']),('hands',self.program['needs_hands'])):
            if not needed:continue
            h=(self.folder/f'{part}.log').open('w');self.handles.append(h)
            command=[sys.executable,str(ROOT/'scripts/social_limb_worker.py'),'--execute','--part',part,
                '--folder',str(self.folder),'--request-id',self.request_id,'--program',str(self.folder/'program.json'),
                '--plan-hash',self.session.plan_hash,'--gui-session',self.session.session_id,'--ticket-id',self.session.ticket_id]
            self.workers[part]=subprocess.Popen(command,stdout=h,stderr=subprocess.STDOUT)

    def reserve_query_bus(self, locks):
        # Admission needs ordinary telemetry; only now ask that reader to yield.
        self.query_reserved=True
        self.publish('reserving_upper_bus')
        handle=locks.enter_context(open('/tmp/svtrobo-upper-query.lock','a'))
        self.query_handle=handle
        deadline=time.monotonic()+1.
        while True:
            self.check();self.monitor.poll();self.monitor.health(stationary=True)
            self.publish('reserving_upper_bus')
            try:
                fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
                return
            except BlockingIOError:
                ipc.require(time.monotonic()<deadline,'Upper telemetry query owner did not yield')
                time.sleep(TICK)

    def wait_workers(self,phase,timeout):
        started=time.monotonic()
        while True:
            self.check();self.monitor.poll();self.monitor.health(stationary=True)
            self.publish('limb_'+phase)
            records=self.states()
            if (self.upper_degraded or len(records)==len(self.workers)) and all(s.get('segment_index')==self.index and
                    s.get('phase')==phase for s in records.values()):return
            allowance=max(timeout,upper_recovery.RECOVERY_TIMEOUT_S+1) if self.upper_recovery else timeout
            ipc.require(time.monotonic()-started<allowance,'Workers did not enter '+phase)
            time.sleep(TICK)

    def run(self):
        with ExitStack() as locks:
            try:
                self.folder.mkdir(parents=True,exist_ok=False)
                ipc.write(self.folder/'program.json',self.program)
                ipc.write(self.folder/'accepted_input.json',self.accepted)
                self.check()
                ipc.require(driver_configuration() == self.server.prepared['driver_configuration_sha256'],
                            'Driver configuration changed after preview')
                ipc.require(self.server.clock()<self.server.prepared['expires_monotonic_s'],'Preview ticket expired')
                validate_start(self.program)
                if self.program['needs_arms']:
                    self.coord.lock(locks,'/tmp/svtrobo-arm-microtrial.lock')
                if self.program['needs_hands']:self.coord.lock(locks,'/tmp/svtrobo-hand-flex.lock')
                perimeter=self.program['reference']['odometry_config']['wheel_perimeter_m']
                maximum=max((s.get('speed_limit_m_s',.05) for s in self.program['segments']),default=.05)
                self.monitor=BaseMotionMonitor(wheel_perimeter=perimeter,max_speed_m_s=max(.06,maximum+.03),distance_limit_m=1.3).open()
                self.stationary()
                # Recheck after lock/independent stop; no limb write preceded this.
                validate_start(self.program)
                with (self.folder/'ticks.jsonl').open('w',buffering=1) as log, \
                        (self.folder/'steering_preparation.jsonl').open('w',buffering=1) as preparation_log:
                    self.preparation_log=preparation_log
                    for self.index,segment in enumerate(self.program['segments']):
                        self.runtime_segment=None
                        self.elapsed=0.;self.public_phase=self.lease_phase='preparing'
                        self.publish('segment_preparing')
                        self.stationary()
                        self.monitor.max_speed_m_s=max(.06,segment.get('speed_limit_m_s',.05)+.03)
                        pre=controller_for_program(segment,self.program,ipc.BOOT)
                        before=self.coord.read_distance_odometry();pre.anchor(before,time.monotonic())
                        ranges=self.check_obstacles(before,time.monotonic(),stationary=True)
                        while ranges and ranges['action'] in ('wait','pause','hold'):
                            if (self.local_planner is not None and segment['base_type']=='translate'
                                    and ranges['action'] in ('pause','hold')):
                                break  # recovery starts only after running ownership is established
                            self.check();self.monitor.poll();self.monitor.health(stationary=True)
                            if self.workers:self.states()
                            time.sleep(TICK)
                            before=self.coord.read_distance_odometry()
                            # This is an intentional stationary wait, not a
                            # gap in controller observations. Keep validating
                            # the pinned odometry/session/envelope every tick
                            # so resuming steering cannot hide a changed state.
                            observed=time.monotonic()
                            fingerprint=pre._validate(before,observed)
                            pre._remember(before,observed,fingerprint)
                            ranges=self.check_obstacles(before,observed,stationary=True)
                        self.monitor.reset_distance()
                        self.monitor.distance_limit_m=max(.08,pre.monitor_distance_limit_m)
                        self.prepare_steering(pre)
                        if self.index==0:
                            # The telemetry reader must still own its shared
                            # query window for this final read-only start check.
                            validate_start(self.program)
                            if self.program['needs_arms']:
                                self.reserve_query_bus(locks)
                            self.spawn()
                        self.wait_workers('ready',12. if self.index==0 else 2.)
                        # Give both loops a t=0 running sample before positive time
                        # so hands observe enabled arm ownership without a race.
                        self.public_phase=self.lease_phase='running'
                        self.wait_workers('running',1.)
                        control=controller_for_program(segment,self.program,ipc.BOOT)
                        odom=self.coord.read_distance_odometry();now=time.monotonic();control.anchor(odom,now)
                        ipc.require(control.identity==pre.identity and control.odom_config_hash==pre.odom_config_hash
                            and control.anchor_pose['gap_count']==pre.anchor_pose['gap_count'],'Odometry changed during steering')
                        old_heads,new_heads=pre.expected_steering_headings(),control.expected_steering_headings()
                        ipc.require(old_heads is None or all(abs(math.remainder(a-b,2*math.pi))<=.04
                            for a,b in zip(old_heads,new_heads)),'Prepared steering changed after alignment')
                        actual_steering(odom,new_heads,now)
                        self.monitor.distance_limit_m=control.monitor_distance_limit_m
                        self.monitor.reset_distance();start=time.monotonic()
                        paused_seconds=0.;last_motion_tick=start;elapsed_before=0.
                        final_wheel_wait = None
                        while True:
                            tick=time.monotonic();self.check();self.monitor.poll();wheels=self.monitor.health()
                            records=self.states(required=True)
                            upper_wait=self.upper_recovery is not None and not self.upper_degraded
                            odom=self.coord.read_distance_odometry();now=time.monotonic()
                            ranges=self.check_obstacles(odom,now)
                            if upper_wait:
                                stopped=False
                                try:self.monitor.health(stationary=True);stopped=True
                                except BaseMonitorError:
                                    if self.monitor.error:raise
                                self.monitor.set_stationary_pause(stopped
                                    and math.hypot(odom['vx_m_s'],odom['vy_m_s']) <= .003
                                    and abs(odom['wz_rad_s']) <= .015)
                            obstacle_wait=bool(ranges and ranges['action'] in ('pause','hold'))
                            if (obstacle_wait and not upper_wait and self.local_planner is not None
                                    and segment['base_type']=='translate'):
                                control,self.runtime_segment,start=self.recover_local_route(segment,control,log)
                                elapsed_before=self.elapsed
                                paused_seconds=0.;last_motion_tick=start
                                new_heads=control.expected_steering_headings()
                                final_wheel_wait=None
                                continue
                            waiting=upper_wait or obstacle_wait or bool(ranges and ranges['action']=='wait')
                            if waiting:paused_seconds+=max(0.,now-last_motion_tick)
                            last_motion_tick=now
                            actual_steering(odom,new_heads,now)
                            self.elapsed=max(self.elapsed,elapsed_before+now-start-paused_seconds)
                            # Missing-range grace preserves its old wall deadline.
                            # A confirmed obstacle holds the task clock explicitly,
                            # while feedback, geometry and real stop checks stay live.
                            cap=self.speed_status['speed_limit_m_s'] if self.speed_status else None
                            tracking=control.update(odom,now,now-start,paused=waiting,
                                freeze_deadline=obstacle_wait or upper_wait,speed_limit_m_s=cap)
                            if self.speed_status:tracking['range_speed_control']=self.speed_status
                            stage=('limbs_degrading' if upper_wait else
                                   'obstacle_held' if ranges and ranges['action']=='hold' else
                                   'obstacle_paused' if obstacle_wait else 'range_wait' if waiting else
                                   'obstacle_resuming' if ranges and ranges['action']=='resume' else
                                   'base_only_continuing' if self.upper_degraded else 'executing_segment')
                            self.publish(stage,velocity=tracking['base_velocity'],tracking=tracking,
                                         stationary=tracking['reached'])
                            log.write(json.dumps(ipc.stamped(segment_index=self.index,segment_elapsed_s=self.elapsed,
                                tracking=tracking,wheel_feedback=wheels),allow_nan=False)+'\n')
                            done=all(s.get('segment_index')==self.index and s.get('segment_done') is True
                                     for s in records.values())
                            if not waiting and tracking['reached'] and self.elapsed>=segment['duration_s'] and done:
                                try:self.monitor.health(stationary=True)
                                except BaseMonitorError:
                                    if self.monitor.error:raise
                                    if final_wheel_wait is None:final_wheel_wait=now
                                    ipc.require(now-final_wheel_wait<2.,'Final four-wheel stop did not settle')
                                else:
                                    self.result['segments'].append(dict(index=self.index,tracking=tracking,feedback=wheels))
                                    self.result.setdefault('warnings', []).extend(
                                        dict(warning, segment_index=self.index) for warning in tracking.get('warnings', []))
                                    break
                            time.sleep(max(0.,TICK-(time.monotonic()-tick)))
                    self.lease_phase='finishing'
                    started=time.monotonic()
                    while any(p.poll() is None for p in self.workers.values()):
                        self.check();self.monitor.poll();self.monitor.health(stationary=True)
                        self.publish('finishing',stationary=True)
                        ipc.require(time.monotonic()-started<3.,'Limb finishing deadline')
                        time.sleep(TICK)
                    ipc.require(all(p.returncode==0 for p in self.workers.values()),'Limb worker reported failure')
                    for part in (() if self.upper_degraded else self.workers):
                        end = ipc.read(self.folder/f'{part}_result.json')
                        ipc.require(end.get('completed') is True and not end.get('error')
                            and not end.get('cleanup_error') and end.get('segment_done') is True
                            and end.get('segment_index') == self.index
                            and all(end.get(k)==v for k,v in dict(session_id=self.session.session_id,
                                request_id=self.request_id,ticket_id=self.session.ticket_id,
                                plan_hash=self.session.plan_hash).items()),f'{part} execution result not completed')
                        self.result[part] = end
                    self.result.update(completed=True,base_completed=True,
                        upper_body_completed=not self.result['upper_body_skipped'])
            except BaseException as exc:
                self.result['error']=str(exc)
                import traceback
                self.result['failure_context']=dict(stage=getattr(self,'last_published_stage',None),
                    segment_index=self.index,local_recovery=self.local_branch,
                    local_recovery_status=self.local_status,traceback=traceback.format_exc(limit=12)[-6000:])
                if self.monitor is not None and hasattr(self.monitor,'snapshot'):
                    self.result['failure_context']['wheel_feedback']=self.monitor.snapshot()
                if isinstance(exc,SegmentControlError):self.result['tracking']=exc.state
                print('MOTION PLAN STOP: '+str(exc),flush=True)
            finally:
                try:self.cleanup(locks)
                except BaseException as exc:
                    self.result.update(completed=False,stop_confirmed=False,fault_latched=True,
                                       recovery_required=True,cleanup_exception=str(exc))
                    self.lease_enabled=False
                    self.coord.FAULT_OWNERS.append(locks.pop_all())
                    try:self.publish('cleanup_fault')
                    except BaseException:pass
        return self.result

    def cleanup(self,locks):
        # Keep current public phase/index; never regress running to preparing.
        try:self.publish('stopping')
        except (OSError,ValueError) as exc:self.result['zero_lease_error']=str(exc)
        self.lease_enabled=False
        try:ipc.write(self.folder/'lease.json',ipc.stamped(**{'continue':False,'phase':'stopping'}))
        except (OSError,ValueError) as exc:self.result['lease_stop_error']=str(exc)
        for p in self.workers.values():
            if p.poll() is None:
                try:p.send_signal(signal.SIGTERM)
                except OSError as exc:self.result.setdefault('signal_errors',[]).append(str(exc))
        end=time.monotonic()+3.
        while any(p.poll() is None for p in self.workers.values()) and time.monotonic()<end:
            try:self.publish('stopping')
            except (OSError,ValueError):pass
            time.sleep(.02)
        for part,p in self.workers.items():
            if p.poll() is None:
                self.result['completed']=False
                try:p.kill();p.wait(timeout=1.)
                except (OSError,subprocess.TimeoutExpired) as exc:self.result.setdefault('kill_errors',{})[part]=str(exc)
        try:
            cleanup=self.coord.cleanup_confirmed(self.folder,self.workers)
            if cleanup['workers_dead'] and not cleanup.get('arms_confirmed',False):
                try:self.coord.recover_arm(self.folder)
                except BaseException as exc:self.result['arm_recovery_error']=str(exc)
                cleanup=self.coord.cleanup_confirmed(self.folder,self.workers)
            self.result['cleanup']=cleanup
        except BaseException as exc:self.result['cleanup']=dict(stop_confirmed=False,error=str(exc))
        if self.monitor is not None:
            try:self.monitor.close()
            except BaseException as exc:self.result['monitor_close_error']=str(exc)
            self.monitor=None
        # Independent fresh CAN receive window; publish via this endpoint so
        # terminal remains unavailable until all wheels actually settle.
        try:
            # Avoid monkeypatching shared coordinator state: local proof loop.
            with BaseMotionMonitor() as proof:
                deadline=time.monotonic()+2.
                while True:
                    self.publish('verifying_stopped');proof.poll()
                    try:
                        state=proof.health(stationary=True)
                        self.result['base_stop']=dict(confirmed=True,feedback=state);break
                    except BaseMonitorError as exc:
                        if proof.error or time.monotonic()>=deadline:
                            self.result['base_stop']=dict(confirmed=False,error=str(exc));break
                    time.sleep(TICK)
        except BaseException as exc:self.result['base_stop']=dict(confirmed=False,error=str(exc))
        self.result['stop_confirmed']=(self.result['cleanup'].get('stop_confirmed') is True
            and self.result['base_stop'].get('confirmed') is True and not self.result.get('zero_lease_error'))
        self.result['completed']=self.result['completed'] and self.result['stop_confirmed']
        if self.result.get('checkpoint_path'):
            checkpoint=read_optional(self.result['checkpoint_path'])
            checkpoint['stop_confirmed']=self.result['stop_confirmed']
            ipc.write(self.result['checkpoint_path'],checkpoint)
        if not self.result['stop_confirmed']:
            self.result.update(fault_latched=True,recovery_required=True)
            self.coord.FAULT_OWNERS.append(locks.pop_all())
        for h in self.handles:
            try:h.close()
            except OSError as exc:self.result.setdefault('log_close_errors',[]).append(str(exc))
        try:ipc.write(self.folder/'result.json',self.result)
        except (OSError,ValueError) as exc:
            self.result.update(completed=False,stop_confirmed=False,fault_latched=True,recovery_required=True,
                               result_write_error=str(exc))
            self.coord.FAULT_OWNERS.append(locks.pop_all())
