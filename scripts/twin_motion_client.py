#!/usr/bin/env python3
"""File-only prepare/preview/execute client for immutable motion programs.

No ROS, CAN, process launching, background heartbeat or automatic execution.
Each execution ticket is consumed once; a new preparation may use the same
backend session after its previous program has stopped.
"""
import copy
import hashlib
import json
from pathlib import Path
import time
import uuid

from twin_trial_client import atomic_document,finite,identity,source_fresh

CONTROL_DIR=Path('/run/svtrobo-control')
PREFIX='svtrobo-motion-plan-'
KIND='gui_motion_plan_v1'
INPUT_KIND='gui_motion_plan_input_v1'
HEARTBEAT_KIND='gui_motion_plan_heartbeat_v1'
MANUAL_PREVIEW_NOTICE='手柄控制已开启，可预览；执行前按 B 退出手柄控制'
MAX_MOTION_DOCUMENT_BYTES=512*1024


def read_document(path):
    """Motion status includes compiled routes; fixed trial's 64 KiB is too small.

    Backend summaries remain bounded independently. Oversize/corrupt status is
    still rejected, never interpreted as idle or authority to execute.
    """
    with Path(path).open('rb') as stream:raw=stream.read(MAX_MOTION_DOCUMENT_BYTES+1)
    if len(raw)>MAX_MOTION_DOCUMENT_BYTES:raise ValueError('Motion status exceeds 512 KiB')
    def invalid_constant(value):raise ValueError('Nonfinite motion JSON constant')
    document=json.loads(raw,parse_constant=invalid_constant)
    if not isinstance(document,dict):raise ValueError('Motion status must be an object')
    return document


def proposal_digest(proposal):
    return hashlib.sha256(json.dumps(proposal,sort_keys=True,separators=(',',':'),
                                     ensure_ascii=False,allow_nan=False).encode()).hexdigest()


def idle_admission(state,inputs,boot_id,now,*,allow_manual_armed=False):
    if not source_fresh(state,KIND,boot_id,now):return False,'计划后台缺失、断连或状态已过期'
    if not source_fresh(inputs,INPUT_KIND,boot_id,now):return False,'控制仲裁反馈缺失或已过期'
    if not identity(state.get('session_id')) or inputs.get('session_id')!=state['session_id']:return False,'计划后台与仲裁会话不一致'
    if state.get('phase') not in ('finished','aborted') or state.get('stop_confirmed') is not True:return False,'正在执行，或尚未确认全部执行器已停止'
    result=state.get('result') if isinstance(state.get('result'),dict) else {}
    if any(record.get(k) for record in (state,result) for k in ('fault','fault_latched','recovery','recovery_required')):return False,'后台处于故障或恢复状态'
    if inputs.get('ready') is not True or inputs.get('neutral') is not True:return False,'手柄或仲裁尚未就绪/回中'
    if any(inputs.get(k) is not False for k in ('active','awaiting_terminal','execution_enabled')):return False,'上一动作尚未结束'
    manual=inputs.get('manual_armed')
    if manual is not False and not (allow_manual_armed and manual is True):
        return False,MANUAL_PREVIEW_NOTICE if manual is True else '手柄控制开关状态未知'
    if inputs.get('other_control_busy') is not False:return False,'其他控制来源仍在占用，或占用状态未知'
    twist=inputs.get('sent_twist')
    if not isinstance(twist,list) or len(twist)!=3 or not all(finite(v) and v==0 for v in twist):return False,'仲裁输出尚未确认归零'
    if 'arm_resident_owner' not in inputs or inputs['arm_resident_owner'] is not None:return False,'上身控制占用状态尚未释放'
    return True,'执行器已停止'


def preview_admission(state,inputs,boot_id,now):
    """Reading a stationary candidate never transfers the manual control lease."""
    return idle_admission(state,inputs,boot_id,now,allow_manual_armed=True)


class MotionPlanClient:
    def __init__(self,control_dir=CONTROL_DIR,*,boot_id=None,owner_id=None,clock=time.monotonic,
                 validate_program_fn=None,program_hash_fn=None):
        self.control_dir=Path(control_dir);self.clock=clock
        self.boot_id=boot_id or Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self.owner_id=owner_id or str(uuid.uuid4())
        self.validator=validate_program_fn;self.hasher=program_hash_fn
        self.state={};self.inputs={};self.proposal=None;self.proposal_hash=None
        self.pending_prepare=None;self.prepared=None;self.program=None;self.preview_key=None
        self.used_tickets=set();self.submitted=[];self.last_owned_execution=None
        self.last_execution_acknowledged=False;self.last_execution_stopped=False
        self.last_heartbeat=-float('inf');self.last_heartbeat_attempt=-float('inf')
        self.closed=False;self.last_error=None;self.program_error=None
        self.read_errors={}

    def path(self,name):return self.control_dir/(PREFIX+name+'.json')

    def invalidate_preview(self):
        self.prepared=None;self.program=None;self.preview_key=None;self.pending_prepare=None;self.program_error=None

    def clear_selection(self):
        self.invalidate_preview();self.proposal=None;self.proposal_hash=None

    def _prepared_matches_current_state(self):
        current=self.state.get('prepared');pending=self.pending_prepare;accepted=self.prepared
        return (isinstance(current,dict) and isinstance(pending,dict) and isinstance(accepted,dict)
            and self.state.get('session_id')==pending.get('session_id')
            and current.get('ui_owner_id')==self.owner_id
            and current.get('prepare_request_id')==pending.get('request_id')
            and all(current.get(k)==accepted.get(k) for k in ('ticket_id','plan_hash','prepare_request_id','ui_owner_id'))
            and self.proposal_hash==proposal_digest(pending.get('proposal')))

    def _matching_prepare_error(self):
        error=self.state.get('prepare_error');pending=self.pending_prepare
        if (not isinstance(error,dict) or not isinstance(pending,dict)
                or not source_fresh(self.state,KIND,self.boot_id,self.clock())
                or self.state.get('session_id')!=pending.get('session_id')
                or error.get('prepare_request_id')!=pending.get('request_id')
                or error.get('ui_owner_id')!=self.owner_id
                or self.proposal_hash!=proposal_digest(pending.get('proposal'))):return None
        message=error.get('message')
        return message[:1000] if isinstance(message,str) and message else None

    def select(self,proposal):
        if self.awaiting_submission_ack() or self.inputs.get('active') is True or self.inputs.get('awaiting_terminal') is True:
            raise ValueError('当前计划仍在执行，请结束或停止后再选择下一计划')
        if not isinstance(proposal,dict):raise ValueError('请选择一个明确的动作或路线计划')
        digest=proposal_digest(proposal)
        if digest!=self.proposal_hash:self.invalidate_preview()
        self.proposal=copy.deepcopy(proposal);self.proposal_hash=digest
        return digest

    def awaiting_submission_ack(self):
        owned=self.last_owned_execution
        if owned is None:return False
        if self.last_execution_stopped:return False
        if self.last_execution_acknowledged:return False
        now=self.clock()
        for record,kind in ((self.state,KIND),(self.inputs,INPUT_KIND)):
            if (source_fresh(record,kind,self.boot_id,now) and record.get('session_id')==owned['session_id']
                    and record.get('request_id')==owned['request_id']):
                self.last_execution_acknowledged=True;return False
        if not finite(owned.get('monotonic_s')) or now-owned['monotonic_s']<=1.1:return True
        # Gate only accepts clicks for 1 second. Beyond that, release this local
        # waiting state only with fresh, stopped, same-session arbitration.
        idle,_=idle_admission(self.state,self.inputs,self.boot_id,now)
        return not (idle and self.state.get('session_id')==owned['session_id'])

    def _confirm_owned_execution_stopped(self,preview_idle):
        """Retire a historical stop target only after fresh stopped arbitration.

        Keep unacknowledged writes stoppable during their acceptance window.
        A missed terminal frame is recoverable from the retained result or the
        expired request plus fresh, same-session idle state.
        """
        owned=self.last_owned_execution
        if self.last_execution_stopped or owned is None or not preview_idle:return
        if self.state.get('session_id')!=owned.get('session_id'):return
        last=self.state.get('last_execution')
        records=[self.state]+([last] if isinstance(last,dict) else [])
        completed=any(record.get('session_id')==owned.get('session_id')
            and record.get('request_id')==owned.get('request_id')
            and record.get('phase') in ('finished','aborted')
            and record.get('stop_confirmed') is True for record in records)
        expired=(finite(owned.get('monotonic_s')) and self.clock()-owned['monotonic_s']>1.1)
        if completed or expired:self.last_execution_stopped=True

    def _reconcile_restarted_backend(self,preview_idle):
        """Retire old-session UI state only after the new pair proves stopped.

        A restart is not an acknowledgement of the old click. Keep that click
        stoppable through its acceptance window, and never reuse its preview or
        submit a replacement automatically. Proposal and consumed tickets stay.
        """
        if not preview_idle:return
        session=self.state.get('session_id')
        owned=self.last_owned_execution
        if (isinstance(owned,dict) and owned.get('session_id')!=session
                and not self.last_execution_stopped):
            if not finite(owned.get('monotonic_s')) or self.clock()-owned['monotonic_s']<=1.1:return
            self.last_execution_stopped=True
        pending=self.pending_prepare
        if ((isinstance(pending,dict) and pending.get('session_id')!=session)
                or self.preview_key is not None and self.preview_key[0]!=session):
            self.invalidate_preview()

    def _functions(self):
        if self.validator is None or self.hasher is None:
            from motion_program import validate_program,program_hash
            self.validator=validate_program;self.hasher=program_hash
        return self.validator,self.hasher

    def _consume_prepared(self):
        pending=self.pending_prepare;prepared=self.state.get('prepared')
        if not pending or not isinstance(prepared,dict):return
        matches=(source_fresh(self.state,KIND,self.boot_id,self.clock())
                 and self.state.get('session_id')==pending['session_id']
                 and prepared.get('prepare_request_id')==pending['request_id']
                 and prepared.get('ui_owner_id')==self.owner_id
                 and self.proposal_hash==proposal_digest(pending['proposal']))
        if not matches:
            if source_fresh(self.state,KIND,self.boot_id,self.clock()):self.prepared=None;self.program=None;self.preview_key=None
            return
        self.prepared=copy.deepcopy(prepared)
        program=prepared.get('program')
        if program is None:
            self.program=None;self.preview_key=None;return
        try:
            validator,hasher=self._functions();validated=validator(program)
            if not isinstance(validated,dict):raise ValueError('编译程序校验未返回有效对象')
            digest=hasher(validated)
            if (digest!=prepared.get('plan_hash') or validated.get('plan_hash')!=digest
                    or validated.get('reference',{}).get('boot_id')!=self.boot_id):raise ValueError('编译程序哈希或启动身份不匹配')
            key=(self.state['session_id'],prepared.get('ticket_id'),digest)
            if not identity(key[1]):raise ValueError('后台未提供有效执行票据')
            if self.preview_key is not None and self.preview_key!=key:self.preview_key=None
            self.program=copy.deepcopy(validated);self.program_error=None
        except (ImportError,ValueError,TypeError,KeyError,OverflowError) as exc:
            self.program=None;self.preview_key=None;self.program_error=str(exc)

    def poll(self):
        for name in ('state','input'):
            try:
                document=read_document(self.path(name));self.read_errors.pop(name,None)
            except (OSError,ValueError,TypeError) as exc:
                document={};self.read_errors[name]=str(exc)[:180]
            if name=='state':self.state=document
            else:self.inputs=document
        self._consume_prepared()
        return self.view()

    def view(self):
        now=self.clock();idle,execution_reason=idle_admission(self.state,self.inputs,self.boot_id,now)
        preview_idle,reason=preview_admission(self.state,self.inputs,self.boot_id,now)
        self._reconcile_restarted_backend(preview_idle)
        own_heartbeat=0<=now-self.last_heartbeat<=.5
        can_prepare=preview_idle and own_heartbeat and self.state.get('can_prepare') is True and self.proposal is not None
        can_execute=False;prepared=self.prepared or {};key=(self.state.get('session_id'),prepared.get('ticket_id'),prepared.get('plan_hash'))
        prepare_error=self._matching_prepare_error()
        if preview_idle:
            if self.proposal is None:reason='请选择一个计划'
            elif prepare_error:reason='无法准备计划：'+prepare_error
            elif self.program_error:reason='编译程序拒绝：'+self.program_error
            elif not self.prepared:reason='请先预览并校验当前计划'
            elif not self._prepared_matches_current_state():reason='后台票据已变化，请重新预览当前计划'
            elif prepared.get('eligible') is not True:reason='后端校验未通过，请查看阻断原因'
            elif self.program is None:reason='尚未收到可验证的编译程序'
            elif not finite(prepared.get('expires_monotonic_s')) or now>=prepared['expires_monotonic_s']:reason='执行票据已过期，请重新预览'
            elif key[:2] in self.used_tickets:reason='当前票据已执行，请准备下一计划'
            elif self.preview_key!=key:reason='编译轨迹尚未完成本地预览校验'
            elif not idle:reason=execution_reason
            elif self.state.get('can_execute') is not True:reason=str(self.state.get('reason') or '后台尚未允许执行')
            else:can_execute=True;reason='同一编译计划已预览，可明确点击执行一次'
            if self.inputs.get('manual_armed') is True and MANUAL_PREVIEW_NOTICE not in reason:
                reason+='\n'+MANUAL_PREVIEW_NOTICE
        if not own_heartbeat:can_prepare=can_execute=False;reason='界面安全心跳尚未建立'
        if self.closed:can_prepare=can_execute=False;reason='窗口已关闭，心跳已停止'
        self._confirm_owned_execution_stopped(preview_idle)
        waiting_ack=self.awaiting_submission_ack()
        if waiting_ack:can_prepare=can_execute=False;reason='执行请求已提交，等待仲裁确认或过期后的新鲜停车反馈'
        if self.read_errors:reason='计划状态读取失败：'+'；'.join(self.read_errors.values())
        pending=(self.last_owned_execution or {}).get('request_id') if not self.last_execution_stopped else None
        stopped=preview_idle and not waiting_ack and (self.last_owned_execution is None or self.last_execution_stopped)
        stop_target=None if stopped else self.state.get('request_id') or pending
        return dict(can_prepare=bool(can_prepare),can_execute=bool(can_execute),reason=reason,
            connected=source_fresh(self.state,KIND,self.boot_id,now),input_connected=source_fresh(self.inputs,INPUT_KIND,self.boot_id,now),
            state=copy.deepcopy(self.state),inputs=copy.deepcopy(self.inputs),prepared=copy.deepcopy(self.prepared),
            program=copy.deepcopy(self.program),preview_checked=self.preview_key==key and self.program is not None,
            blockers=copy.deepcopy(prepared.get('blockers',[])),last_error=self.last_error,
            prepare_error=prepare_error,
            awaiting_submission_ack=waiting_ack,
            pending_request_id=pending,stop_confirmed=bool(stopped),
            can_stop=bool(stop_target),stop_target_request_id=stop_target)

    def heartbeat(self,*,force=False):
        if self.closed:return False
        now=self.clock()
        if not force and now-self.last_heartbeat_attempt<.1:return False
        self.last_heartbeat_attempt=now
        try:atomic_document(self.path('heartbeat'),dict(schema_version=1,kind=HEARTBEAT_KIND,
                boot_id=self.boot_id,ui_owner_id=self.owner_id,monotonic_s=now))
        except (OSError,ValueError) as exc:self.last_error=str(exc);return False
        self.last_heartbeat=now;self.last_error=None;return True

    def _request(self,action,session,**extra):
        document=dict(schema_version=1,kind=KIND,boot_id=self.boot_id,session_id=session,
            ui_owner_id=self.owner_id,request_id=str(uuid.uuid4()),action=action,monotonic_s=self.clock(),**extra)
        self.submitted.append(copy.deepcopy(document));atomic_document(self.path('request'),document);return document

    def prepare(self):
        view=self.poll()
        if not view['can_prepare']:raise ValueError(view['reason'])
        self.invalidate_preview()
        try:
            request=self._request('prepare',self.state['session_id'],proposal=copy.deepcopy(self.proposal))
            self.pending_prepare=copy.deepcopy(request);return request
        except (OSError,ValueError):self.pending_prepare=copy.deepcopy(self.submitted[-1]);raise

    def mark_preview_checked(self,plan_hash,*,expected_key):
        self.poll();prepared=self.prepared or {}
        key=(self.state.get('session_id'),prepared.get('ticket_id'),plan_hash)
        if tuple(expected_key)!=key or not self._prepared_matches_current_state() or self.program is None or plan_hash!=prepared.get('plan_hash') or plan_hash!=self.program.get('plan_hash'):
            raise ValueError('预览程序与当前后台计划不一致')
        self.preview_key=key

    def execute(self):
        view=self.poll()
        if not view['can_execute']:raise ValueError(view['reason'])
        if not self.heartbeat(force=True):raise ValueError('无法维持界面安全心跳')
        prepared=self.prepared;session=self.state['session_id'];self.used_tickets.add((session,prepared['ticket_id']))
        self.last_execution_acknowledged=False;self.last_execution_stopped=False
        try:
            request=self._request('execute',session,ticket_id=prepared['ticket_id'],plan_hash=prepared['plan_hash'],preview_checked=True)
            self.last_owned_execution=copy.deepcopy(request);return request
        except (OSError,ValueError):self.last_owned_execution=copy.deepcopy(self.submitted[-1]);raise

    def stop(self,*,own_only=False):
        if self.closed:raise ValueError('Motion client is closed')
        view=self.poll();owned=self.last_owned_execution
        if view['stop_confirmed']:return None
        if own_only:
            if owned is None or self.last_execution_stopped:return None
            session,target=owned['session_id'],owned['request_id']
        elif (self.state.get('boot_id')==self.boot_id and identity(self.state.get('session_id')) and identity(self.state.get('request_id'))):
            session,target=self.state['session_id'],self.state['request_id']
        elif owned is not None and not self.last_execution_stopped:session,target=owned['session_id'],owned['request_id']
        else:raise ValueError('当前没有可停止的执行请求')
        return self._request('stop',session,target_request_id=target)

    def close(self):
        if self.closed:return
        try:self.stop(own_only=True)
        except (OSError,ValueError) as exc:self.last_error=str(exc)
        finally:self.closed=True
