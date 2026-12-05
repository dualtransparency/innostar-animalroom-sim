#!/usr/bin/env python3
"""File-only client for one explicitly clicked, fixed 20 cm chassis trial.

The F710 publisher arbitrates requests; this module has no ROS/CAN interface.
No retry, motion parameters, timers, threads or process launching are provided.
Only the visible GUI event loop may call heartbeat().
"""
import copy
import json
import math
import os
from pathlib import Path
import time
import uuid

CONTROL_DIR=Path('/run/svtrobo-control')
PREFIX='svtrobo-ui-trial-'
MAX_DOCUMENT_BYTES=64*1024
FRESHNESS_S=.25


def finite(value):
    try:return type(value) in (int,float) and math.isfinite(value)
    except OverflowError:return False


def identity(value):
    return isinstance(value,str) and bool(value) and len(value)<=256


def read_document(path):
    with Path(path).open('rb') as stream:raw=stream.read(MAX_DOCUMENT_BYTES+1)
    if len(raw)>MAX_DOCUMENT_BYTES:raise ValueError('Trial document exceeds 64 KiB')
    def invalid_constant(value):raise ValueError('Nonfinite trial JSON constant')
    document=json.loads(raw,parse_constant=invalid_constant)
    if not isinstance(document,dict):raise ValueError('Trial document must be an object')
    return document


def atomic_document(path,document):
    """Never create a control directory; the backend owns its availability."""
    path=Path(path);temporary=path.with_name('.'+path.name+'.'+uuid.uuid4().hex+'.tmp')
    raw=(json.dumps(document,ensure_ascii=False,allow_nan=False)+'\n').encode()
    try:
        with temporary.open('xb') as stream:
            os.chmod(temporary,0o600);stream.write(raw);stream.flush();os.fsync(stream.fileno())
        os.replace(temporary,path)
    finally:
        try:temporary.unlink()
        except FileNotFoundError:pass


def source_fresh(document,kind,boot_id,now):
    if not isinstance(document,dict) or type(document.get('schema_version')) is not int or document['schema_version']!=1:return False
    if document.get('kind')!=kind or document.get('boot_id')!=boot_id:return False
    stamp=document.get('monotonic_s')
    return finite(now) and finite(stamp) and 0<=now-stamp<=FRESHNESS_S


def availability(state,inputs,*,boot_id,now,used_sessions=()):
    """Default-deny view of the backend and the actual F710 arbiter state."""
    if not source_fresh(state,'gui_base_trial_v1',boot_id,now):return False,'后台缺失、断连或状态已过期'
    if not source_fresh(inputs,'gui_base_trial_input_v1',boot_id,now):return False,'控制仲裁反馈缺失或已过期'
    session=state.get('session_id')
    if not identity(session) or inputs.get('session_id')!=session:return False,'后台与控制仲裁会话不一致'
    if session in used_sessions:return False,'本次试走已经提交；不会自动重复'
    if state.get('phase') not in ('finished','aborted') or state.get('stage')!='ready' or state.get('can_execute') is not True:return False,'后台尚未就绪，或本次试走已结束'
    if state.get('stop_confirmed') is not True:return False,'尚未确认四轮停止'
    result=state.get('result') if isinstance(state.get('result'),dict) else {}
    if (any(state.get(key) for key in ('fault','fault_latched','recovery','recovery_required'))
            or any(result.get(key) for key in ('fault','fault_latched','recovery','recovery_required'))):
        return False,'后台处于故障或恢复状态'
    expires=state.get('ready_expires_monotonic_s')
    if not finite(expires) or now>=expires:return False,'本次试走就绪时间已结束'
    if inputs.get('ready') is not True or inputs.get('neutral') is not True:return False,'手柄或控制仲裁尚未就绪/回中'
    if inputs.get('manual_armed') is not False:return False,'日常手柄控制已解锁'
    if inputs.get('active') is not False or inputs.get('awaiting_terminal') is not False:return False,'已有动作正在执行或等待结束'
    if 'arm_resident_owner' not in inputs or inputs['arm_resident_owner'] is not None:return False,'上身控制仍有占用或状态未知'
    if inputs.get('execution_enabled') is not False:return False,'控制仲裁仍在执行中'
    return True,'已就绪 · 点击后仅执行前进 20 cm 一次'


class TrialClient:
    def __init__(self,control_dir=CONTROL_DIR,*,boot_id=None,owner_id=None,clock=time.monotonic):
        self.control_dir=Path(control_dir);self.clock=clock
        self.boot_id=boot_id or Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        if not identity(self.boot_id):raise ValueError('Missing host boot identity')
        self.owner_id=owner_id or str(uuid.uuid4())
        self.state={};self.inputs={};self.used_sessions=set();self.submitted=[];self.last_heartbeat=-math.inf;self.last_heartbeat_attempt=-math.inf
        self.last_error=None;self.closed=False;self.last_owned_execution=None

    def path(self,name):return self.control_dir/(PREFIX+name+'.json')

    def poll(self):
        for name in ('state','input'):
            try:value=read_document(self.path(name))
            except (OSError,ValueError,TypeError):value={}
            if name=='state':self.state=value
            else:self.inputs=value
        return self.view()

    def view(self):
        now=self.clock();allowed,reason=availability(self.state,self.inputs,boot_id=self.boot_id,now=now,used_sessions=self.used_sessions)
        connected=source_fresh(self.state,'gui_base_trial_v1',self.boot_id,now)
        input_connected=source_fresh(self.inputs,'gui_base_trial_input_v1',self.boot_id,now)
        if allowed and not 0<=now-self.last_heartbeat<=.5:allowed,reason=False,'界面安全心跳尚未建立'
        if self.closed:allowed,reason=False,'窗口已关闭，心跳已停止'
        return dict(can_execute=allowed,reason=reason,connected=connected,input_connected=input_connected,state=copy.deepcopy(self.state),
                    inputs=copy.deepcopy(self.inputs),last_error=self.last_error,
                    has_submitted=bool(self.submitted),pending_request_id=(self.last_owned_execution or {}).get('request_id'))

    def heartbeat(self,*,force=False):
        if self.closed:return False
        now=self.clock()
        if not force and now-self.last_heartbeat_attempt<.1:return False
        self.last_heartbeat_attempt=now
        document=dict(schema_version=1,kind='gui_base_trial_heartbeat_v1',boot_id=self.boot_id,
                      ui_owner_id=self.owner_id,monotonic_s=now)
        try:atomic_document(self.path('heartbeat'),document)
        except (OSError,ValueError) as exc:self.last_error=str(exc);return False
        self.last_heartbeat=now;self.last_error=None;return True

    def _request(self,action,session,*,target_request_id=None):
        document=dict(schema_version=1,kind='gui_base_trial_v1',boot_id=self.boot_id,
                      session_id=session,ui_owner_id=self.owner_id,request_id=str(uuid.uuid4()),
                      action=action,monotonic_s=self.clock(),target_request_id=target_request_id)
        # Log before writing: an uncertain write must never cause a hidden retry.
        self.submitted.append(copy.deepcopy(document))
        atomic_document(self.path('request'),document)
        return document

    def execute_once(self):
        view=self.poll()
        if not view['can_execute']:raise ValueError(view['reason'])
        if not self.heartbeat(force=True):raise ValueError('无法更新界面安全心跳；未发送执行请求')
        session=self.state['session_id'];self.used_sessions.add(session)
        try:
            request=self._request('execute_once',session)
            self.last_owned_execution=copy.deepcopy(request);return request
        except (OSError,ValueError):
            self.last_owned_execution=copy.deepcopy(self.submitted[-1]);raise

    def stop(self,*,own_only=False):
        """Stopping may be attempted with stale state; it can never start motion."""
        if self.closed:raise ValueError('Trial client is closed')
        self.poll();owned=self.last_owned_execution
        if own_only:
            if owned is None:return None
            session,target=owned['session_id'],owned['request_id']
        else:
            state=self.state
            if (state.get('boot_id')==self.boot_id and identity(state.get('session_id'))
                    and identity(state.get('request_id'))):session,target=state['session_id'],state['request_id']
            elif owned is not None:session,target=owned['session_id'],owned['request_id']
            else:raise ValueError('没有可停止的试走请求')
        return self._request('stop',session,target_request_id=target)

    def close(self):
        if self.closed:return
        try:self.stop(own_only=True)
        except (OSError,ValueError) as exc:self.last_error=str(exc)
        finally:self.closed=True
