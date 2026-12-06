"""Asynchronous, proposal-only Facility agent UI.

Only the isolated agent worker receives compact simulation context. This module
never opens devices, publishes ROS, or constructs a physical execution client.
Results need an explicit Load click and normal local plan validation. Cloud
waiting never sets the workspace's busy flag or advances a simulation itself.
"""
from __future__ import annotations

import copy
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import re
import selectors
import signal
import subprocess
import threading
import time

from PySide6.QtCore import QThread, Signal, Qt, QByteArray, QBuffer, QIODevice
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QLabel,
                               QPlainTextEdit, QPushButton, QCheckBox)

ROOT = Path(__file__).resolve().parents[1]
MAX_REQUEST_BYTES = 128 * 1024
MAX_OUTPUT_BYTES = 4 * 1024 * 1024
MAX_STDERR_BYTES = 64 * 1024
TIMEOUT_S = 35.
AUTOMATIC_COOLDOWN_S = 20.


def _redact(value):
    text = re.sub(r'\bsk-[A-Za-z0-9_-]{8,}', '[REDACTED]', str(value))
    return re.sub(r'(?i)(Bearer\s+)[^\s"\']+', r'\1[REDACTED]', text)


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def _hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def _stop_child(process):
    """Terminate only this job's own process group, never an existing host job."""
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=.6)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=1.)


class AgentWorker(QThread):
    result = Signal(object)
    failed = Signal(str)

    def __init__(self, request, parent=None, *, command=None, timeout_s=TIMEOUT_S):
        super().__init__(parent)
        self.request = copy.deepcopy(request)
        self.command = list(command or [str(ROOT/'.venv-agent/bin/python'),
                                        str(ROOT/'scripts/facility_agent_worker.py')])
        self.timeout_s = min(TIMEOUT_S, max(.1, float(timeout_s)))
        self.cancel_event = threading.Event()

    def cancel(self):
        self.cancel_event.set()

    def run(self):
        started = time.monotonic()
        process = None
        selector = selectors.DefaultSelector()
        try:
            payload = json.dumps(self.request, ensure_ascii=False, allow_nan=False).encode()+b'\n'
            if len(payload) > MAX_REQUEST_BYTES:
                raise ValueError('Selected task context exceeds the request size limit')
            if self.cancel_event.is_set():
                raise ValueError('Agent request cancelled')
            # Credentials are read by the worker from its protected local file.
            # No secret is placed in argv, request JSON or the copied UI context.
            environment = {k: v for k, v in os.environ.items()
                           if k in ('HOME', 'PATH', 'LANG', 'LC_ALL', 'USER', 'LOGNAME',
                                    'SSL_CERT_FILE', 'SSL_CERT_DIR', 'HTTP_PROXY',
                                    'HTTPS_PROXY', 'ALL_PROXY', 'NO_PROXY')}
            environment.update(PYTHONNOUSERSITE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
            process = subprocess.Popen(self.command, stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, cwd=str(ROOT),
                env=environment, start_new_session=True)
            for stream in (process.stdin, process.stdout, process.stderr):
                os.set_blocking(stream.fileno(), False)
            selector.register(process.stdin, selectors.EVENT_WRITE, 'input')
            selector.register(process.stdout, selectors.EVENT_READ, 'output')
            selector.register(process.stderr, selectors.EVENT_READ, 'error')
            buffers = {'output': bytearray(), 'error': bytearray()}
            sent = 0
            while selector.get_map():
                if self.cancel_event.is_set():
                    raise ValueError('Agent request cancelled')
                if time.monotonic()-started >= self.timeout_s:
                    raise TimeoutError('Agent request timed out; existing simulation is unchanged')
                for key, _ in selector.select(.05):
                    stream, kind = key.fileobj, key.data
                    if kind == 'input':
                        try:
                            sent += os.write(stream.fileno(), payload[sent:sent+8192])
                        except BrokenPipeError:
                            sent = len(payload)
                        if sent == len(payload):
                            selector.unregister(stream)
                            stream.close()
                    else:
                        chunk = os.read(stream.fileno(), 8192)
                        if not chunk:
                            selector.unregister(stream)
                            stream.close()
                            continue
                        buffers[kind].extend(chunk)
                        maximum = MAX_OUTPUT_BYTES if kind == 'output' else MAX_STDERR_BYTES
                        if len(buffers[kind]) > maximum:
                            raise ValueError('Agent response exceeded the bounded output limit')
            remaining = max(.05, self.timeout_s-(time.monotonic()-started))
            process.wait(timeout=remaining)
            if self.cancel_event.is_set():
                raise ValueError('Agent request cancelled')
            if process.returncode:
                detail = _redact(buffers['error'].decode('utf-8', 'replace'))[-700:]
                raise ValueError('Agent worker failed'+(': '+detail if detail else ''))
            value = json.loads(buffers['output'].decode('utf-8'))
            accepted = ('recorded', 'not_found', 'error') if self.request.get('operation') == 'record_outcome' else ('planned', 'needs_input', 'unresolved', 'error')
            if not isinstance(value, dict) or value.get('status') not in accepted:
                raise ValueError('Agent worker returned an invalid proposal envelope')
            value['ui_elapsed_s'] = time.monotonic()-started
            self.result.emit(value)
        except Exception as exc:
            self.failed.emit(_redact(exc)[:1200])
        finally:
            if process is not None:
                _stop_child(process)
                for stream in (process.stdin, process.stdout, process.stderr):
                    if stream is not None and not stream.closed:
                        stream.close()
            selector.close()


class AgentPanel(QWidget):
    requested = Signal()
    cancelled = Signal()
    load_requested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('facilityAgentPanel')
        self.setStyleSheet('''
            QWidget#facilityAgentPanel { background:#F5EDDF; border-radius:9px; }
            QWidget#facilityAgentPanel QLabel { color:#40352E; background:transparent; border:0; }
            QWidget#facilityAgentPanel QPlainTextEdit { color:#40352E; background:#FFFEF4;
                border:1px solid #D9CBB5; border-radius:6px; font-family:'Work Sans'; font-size:12px; }
        ''')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(7)
        title = QLabel('Agent Task Planning')
        title.setStyleSheet('font-size:15px;font-weight:600;')
        layout.addWidget(title)
        self.intent = QPlainTextEdit()
        self.intent.setPlaceholderText('Describe a cage visit, inspection order, or a blocked task…')
        self.intent.setFixedHeight(74)
        layout.addWidget(self.intent)
        self.cloud = QCheckBox('Assist complex decisions')
        self.cloud.setChecked(True)
        self.cloud.setToolTip('Use cloud reasoning only when local task rules need assistance. No request is made on startup.')
        layout.addWidget(self.cloud)
        row = QHBoxLayout()
        self.plan_button = QPushButton('Plan with agent')
        self.plan_button.clicked.connect(self.requested)
        row.addWidget(self.plan_button)
        self.cancel_button = QPushButton('Cancel')
        self.cancel_button.clicked.connect(self.cancelled)
        self.cancel_button.setEnabled(False)
        row.addWidget(self.cancel_button)
        layout.addLayout(row)
        self.status = QLabel('Local planning first · no cloud request on startup')
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.details = QPlainTextEdit()
        self.details.setReadOnly(True)
        self.details.setFixedHeight(86)
        self.details.hide()
        layout.addWidget(self.details)
        self.load_button = QPushButton('Load proposal for preview')
        self.load_button.clicked.connect(self.load_requested)
        self.load_button.setEnabled(False)
        layout.addWidget(self.load_button)
        note = QLabel('After an agent goal, blocked local tasks can request assistance.\nProposals never start simulation or move the robot automatically.')
        note.setWordWrap(True)
        note.setStyleSheet('font-size:10px;color:#817466;')
        layout.addWidget(note)
        self.history = QLabel('')
        self.history.setTextFormat(Qt.TextFormat.PlainText)
        self.history.setWordWrap(True)
        self.history.setStyleSheet('font-size:10px;color:#817466;')
        layout.addWidget(self.history)


class FacilityAgentController:
    def __init__(self, workspace, *, worker_factory=None, outcome_factory=None, plan_validator=None, clock=None):
        self.workspace = workspace
        self.panel = AgentPanel()
        self.worker_factory = worker_factory or AgentWorker
        self.outcome_factory = outcome_factory or AgentWorker
        self.plan_validator = plan_validator
        self.clock = clock or time.monotonic
        self.job = None
        self.closed = False
        self.armed = False
        self.generation = 0
        self.proposal = None
        self.proposal_context = None
        self.seen_incidents = set()
        self.last_automatic = -float('inf')
        self.last_intent = ''
        self.proposal_task_id = None
        self.loaded_task = None
        self.active_task_run = None
        self.outcome_job = None
        self.outcome_queue = []
        self.panel.requested.connect(self.request)
        self.panel.cancelled.connect(self.cancel)
        self.panel.load_requested.connect(self.load_proposal)
        self.refresh()

    def _status(self):
        return self.workspace.run.status() if self.workspace.run else {}

    def _request_context(self):
        w = self.workspace
        if not w.active or w.pose is None or w.scenario not in ('dog', 'monkey', 'lab'):
            raise ValueError('Load an animal-room scene before requesting a plan')
        frame = w.execution_frame or w.pose.frame()
        xyz, q = frame['base_pose']['xyz'], frame['base_pose']['quaternion_wxyz']
        yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
        start = [float(xyz[0]), float(xyz[1]), yaw]
        if not all(_finite(v) for v in start):
            raise ValueError('Current simulated pose is invalid')
        status = self._status()
        allowed = ('state', 'stage', 'target_id', 'current_target_id', 'current_index',
                   'completed_target_ids', 'skipped_target_ids', 'completed_count',
                   'total_targets', 'elapsed_s', 'progress', 'obstacle_revision',
                   'blocked_reason', 'replan_count')
        mission = {key: copy.deepcopy(status[key]) for key in allowed if key in status}
        mission['run_id'] = getattr(w.run, 'run_id', None)
        run_plan = getattr(w.run, 'plan', {}) or {}
        if run_plan.get('kind') == 'dengo_lab_mission':
            done=set(status.get('completed_target_ids',[]))
            remaining=[t for t in run_plan.get('target_ids',[]) if t not in done]
        elif run_plan.get('kind') == 'dengo_patrol_mission':
            index = status.get('current_index', getattr(w.run, 'index', 0))
            index = index if type(index) is int and index >= 0 else 0
            remaining = list(run_plan.get('target_ids', []))[index:]
        else:
            current_target = status.get('current_target_id') or status.get('target_id')
            remaining = [current_target] if current_target and status.get('state') != 'completed' else []
        mission['remaining_target_ids'] = remaining
        selected = w.panel.queued_target_ids()
        if not selected:
            target = w.panel.selected_target_id()
            selected = [target] if target else []
        now = time.monotonic_ns()
        measured = {}
        for name in ('zed', 'zed_depth', 'thermal', 'distance', 'wheel_odometry', 'zed_imu'):
            source = (w.measured_snapshot or {}).get('modalities', {}).get(name, {})
            stamp = source.get('source_stamp_ns')
            fresh = bool(_finite(stamp) and 0 <= now-stamp <= .5e9 and source.get('fresh') is True)
            measured[name] = {'available': source.get('valid') is True and fresh, 'fresh': fresh}
        try:
            from facility_agent_core import summarize_observations
            measured = summarize_observations(w.measured_snapshot or {})
        except ImportError:
            # Old/offline UI environments can still provide freshness flags.
            pass
        environment={}
        controller=getattr(w,'execution_assist',None)
        if controller is not None:
            environment=dict(profile=copy.deepcopy(controller.profile()),
                             map_reference_xyyaw=list(controller.reference_pose()),
                             alignment_hash=(controller.alignment or {}).get('alignment_hash'))
        elif w.scenario=='lab':
            from facility_lab_scene import active_profile
            profile,anchor=active_profile()
            environment=dict(profile=profile,map_reference_xyyaw=anchor,alignment_hash=None)
        return dict(start_pose=start, initial_door_fractions=copy.deepcopy(w.execution_doors),
                    obstacles=copy.deepcopy(w.obstacles), selected_target_ids=list(selected),
                    remaining_target_ids=remaining, mission=mission, measured_summary=measured,
                    execution_environment=environment)

    def _requested_images(self, intent):
        """Only explicit visual requests attach one cached simulation thumbnail."""
        if not any(token in intent.lower() for token in ('图像', '画面', 'image', 'visual', 'scene view')):
            return []
        image = getattr(self.workspace, 'last_image', None)
        if image is None or image.isNull():
            return []
        age = time.monotonic()-getattr(self.workspace, 'last_render', 0.)
        if age < 0 or age > 3.:
            return []
        for size in (640, 480, 320):
            thumbnail = image.scaled(size, size, Qt.AspectRatioMode.KeepAspectRatio,
                                     Qt.TransformationMode.SmoothTransformation)
            encoded = QByteArray()
            buffer = QBuffer(encoded)
            buffer.open(QIODevice.OpenModeFlag.WriteOnly)
            success = thumbnail.save(buffer, 'JPEG', 65)
            buffer.close()
            payload = bytes(encoded)
            if success and len(payload) <= 60*1024:
                return [dict(source='simulation_capture', capture_age_s=age,
                             mime_type='image/jpeg', data_base64=base64.b64encode(payload).decode('ascii'))]
        return []

    def _identity(self, context=None):
        context = self._request_context() if context is None else context
        w = self.workspace
        status = context['mission']
        return dict(scenario=w.scenario, run_id=status.get('run_id'),
                    run_state=status.get('state'),
                    target=status.get('current_target_id') or status.get('target_id'),
                    obstacle_revision=status.get('obstacle_revision'),
                    obstacles_hash=_hash(context['obstacles']),
                    door_hash=_hash(context['initial_door_fractions']),
                    selected=tuple(context['selected_target_ids']),
                    execution_environment_hash=_hash(context.get('execution_environment',{})),
                    plan_hash=(w.plan or {}).get('plan_hash'), origin=context['start_pose'])

    def _matches(self, identity):
        try:
            current = self._identity()
        except (ValueError, KeyError, TypeError):
            return False
        a, b = identity['origin'], current['origin']
        return (all(current[key] == value for key, value in identity.items() if key != 'origin')
                and math.dist(a[:2], b[:2]) <= .005
                and abs(math.remainder(a[2]-b[2], 2*math.pi)) <= .005)

    def refresh(self):
        available = (not self.closed and self.workspace.active and self.workspace.pose is not None
                     and not self.workspace.busy)
        self.panel.setVisible(self.workspace.active)
        self.panel.plan_button.setEnabled(available and self.job is None and self.outcome_job is None)
        self.panel.cancel_button.setEnabled(not self.closed and self.job is not None)
        can_load = bool(available and self.proposal is not None and self.job is None
                        and self._status().get('state') != 'running')
        self.panel.load_button.setEnabled(can_load)

    def _voice(self, event, generation=None):
        callback = getattr(getattr(self.workspace, 'window', None), '_voice_call', None)
        if callback is not None:
            callback('notify',event,context='planning',
                     run_id='agent-'+str(self.generation if generation is None else generation))

    def request(self, *, event='user_goal', intent=None):
        if self.closed or self.job is not None or self.outcome_job is not None or self.workspace.busy:
            return
        try:
            text = str(intent if intent is not None else self.panel.intent.toPlainText()).strip()
            if not text or len(text) > 1200:
                raise ValueError('Enter a task description of 1–1200 characters')
            context = self._request_context()
            identity = self._identity(context)
            request = dict(intent=text, scenario=self.workspace.scenario, event=event,
                           allow_cloud=self.panel.cloud.isChecked(), context=context)
            images = self._requested_images(text)
            if images:
                request['images'] = images
            # User interaction arms complex-decision assistance only for this UI
            # session. Opening an existing route or the app does not call a model.
            if event == 'user_goal':
                self.armed = True
                self.last_intent = text
            self.generation += 1
            generation = self.generation
            self.proposal = self.proposal_context = None
            self.proposal_task_id = None
            self.panel.status.setText('Planning locally; cloud assistance only if needed…')
            self.panel.details.hide()
            job = self.worker_factory(request, self.workspace.window)
            self.job = job
            job.result.connect(lambda value: self._accept(value, identity, generation))
            job.failed.connect(lambda message: self._failed(message, generation))
            def retire():
                if self.job is job:
                    self.job = None
                    self.refresh()
                    self._pump_outcomes()
            job.finished.connect(retire)
            job.finished.connect(job.deleteLater)
            self.refresh()
            job.start()
            self._voice('agent_started',generation)
        except (ValueError, KeyError, TypeError, OSError) as exc:
            self._voice('agent_failed')
            self.panel.status.setText(_redact(exc)[:1200])
            self.refresh()

    def _accept(self, value, identity, generation):
        if self.closed or generation != self.generation:
            return
        if not self._matches(identity):
            self.panel.status.setText('Proposal discarded: scene, task or starting pose changed. Request a new plan.')
            self._voice('agent_failed',generation)
            return
        if not isinstance(value, dict):
            self._failed('Agent returned an invalid result', generation)
            return
        source = value.get('source') if value.get('source') in ('local', 'cloud', 'memory') else 'agent'
        elapsed = value.get('ui_elapsed_s')
        duration = f' · {elapsed:.1f} s' if _finite(elapsed) else ''
        reason = _redact(value.get('reason') or value.get('status') or 'No proposal')[:1800]
        self.panel.status.setText(source.upper()+duration+' · '+reason)
        details = {'decision': value.get('decision') or {}, 'metrics': value.get('metrics') or {}}
        self.panel.details.setPlainText(_redact(json.dumps(details, ensure_ascii=False, indent=2, default=str))[:7000])
        self.panel.details.show()
        plan = value.get('plan')
        if value.get('status') == 'planned' and isinstance(plan, dict):
            self.proposal = copy.deepcopy(plan)
            self.proposal_context = identity
            task_id = value.get('task_id')
            self.proposal_task_id = task_id if isinstance(task_id, str) and re.fullmatch(r'[a-f0-9]{32}', task_id) else None
            self._voice('agent_ready',generation)
        else:
            self._voice('agent_failed',generation)
        self.refresh()

    def _failed(self, message, generation):
        if self.closed or generation != self.generation:
            return
        self.proposal = self.proposal_context = None
        self._voice('agent_failed',generation)
        self.panel.status.setText(_redact(message)[:1200])
        self.refresh()

    def cancel(self):
        self.generation += 1
        if self.job is not None:
            self.job.cancel()
        self.proposal = self.proposal_context = None
        self.panel.status.setText('Agent request cancelled · existing simulation is unchanged')
        self.refresh()

    def invalidate(self):
        self.generation += 1
        if self.job is not None:
            self.job.cancel()
        self.armed = False
        self.last_intent = ''
        self.seen_incidents.clear()
        self.run_stopped('Scene changed before the associated simulation completed')
        self.loaded_task = self.active_task_run = None
        self.proposal = self.proposal_context = None
        self.refresh()

    def load_proposal(self):
        if self.closed or self.proposal is None or self.job is not None or self.workspace.busy:
            return
        if self._status().get('state') == 'running':
            self.panel.status.setText('Pause or stop the simulation before loading another proposal')
            return
        if not self._matches(self.proposal_context):
            self.proposal = self.proposal_context = None
            self.panel.status.setText('Proposal expired after a context change; request a new plan')
            self.refresh()
            return
        plan, identity = copy.deepcopy(self.proposal), copy.deepcopy(self.proposal_context)
        task_id = self.proposal_task_id
        def validate():
            if plan.get('source') != 'simulation' or plan.get('hardware_execution_eligible') is not False:
                raise ValueError('Only simulation-only proposals can be loaded')
            if self.plan_validator:
                return self.plan_validator(plan)
            if plan.get('kind') == 'dengo_patrol_mission':
                from animalroom_patrol import validate_plan
            elif plan.get('kind') == 'dengo_inspection_mission':
                from animalroom_mission import validate_plan
            elif plan.get('kind') == 'dengo_lab_mission':
                from facility_execution import _validated_plan, build_execution_task
                validated=_validated_plan(plan)
                build_execution_task(validated,validated['profile'])
                return validated
            else:
                raise ValueError('Unknown simulation mission type')
            return validate_plan(plan)
        def ready(validated):
            if self.closed or not self._matches(identity):
                self.panel.status.setText('Context changed during local validation; proposal was not loaded')
                return
            self.workspace.stop()
            self.workspace._planned(validated)
            self.loaded_task = (dict(task_id=task_id, plan_hash=validated['plan_hash'],
                                     scenario=self.workspace.scenario) if task_id else None)
            self.active_task_run = None
            if self.loaded_task:
                self._record_outcome(task_id, 'planned', 'Locally validated and loaded for preview. No simulation has started.')
            self.proposal = self.proposal_context = None
            self.panel.status.setText('Locally validated plan loaded · use Preview or Run simulation when ready')
            self.refresh()
        self.panel.status.setText('Validating the proposal with the local planner…')
        self.workspace._job(validate, ready)

    def observe(self, status):
        """Event-triggered assistance after exhausted local recovery, never per frame."""
        self._observe_outcome(status)
        self._pump_outcomes()
        self.refresh()
        if (self.closed or not self.armed or not self.panel.cloud.isChecked() or
                self.job is not None or self.outcome_job is not None or self.workspace.busy or not self.workspace.active or
                self.workspace.previewing or status.get('state') != 'blocked'):
            return
        incident = (getattr(self.workspace.run, 'run_id', None),
                    status.get('current_target_id') or status.get('target_id'),
                    status.get('obstacle_revision'), str(status.get('blocked_reason')))
        now = self.clock()
        if incident in self.seen_incidents or now-self.last_automatic < AUTOMATIC_COOLDOWN_S:
            return
        self.seen_incidents.add(incident)
        self.last_automatic = now
        self.request(event='local_blocked', intent=self.last_intent or 'Review the blocked simulated inspection task')

    def _record_outcome(self, task_id, state, summary):
        if not task_id:
            return
        request = dict(operation='record_outcome', task_id=task_id, state=state,
                       summary=_redact(summary)[:900])
        # Each episode keeps its latest queued state; completed outcomes are
        # never replaced by a merely-created plan or an unrelated run.
        self.outcome_queue = [row for row in self.outcome_queue if row['task_id'] != task_id]
        self.outcome_queue.append(request)
        self.outcome_queue = self.outcome_queue[-16:]
        self._pump_outcomes()

    def _pump_outcomes(self):
        if self.closed or self.job is not None or self.outcome_job is not None or not self.outcome_queue:
            return
        request = self.outcome_queue.pop(0)
        job = self.outcome_factory(request, self.workspace.window, timeout_s=4.)
        self.outcome_job = job
        self.panel.history.setText('Saving simulation task history…')
        def ready(value):
            if not self.closed:
                self.panel.history.setText('Task history saved · simulation evidence only' if value.get('status') == 'recorded' else 'Task history record was not found')
        def failed(message):
            if not self.closed:
                self.panel.history.setText('Task history could not be saved · '+_redact(message)[:180])
        def retire():
            if self.outcome_job is job:
                self.outcome_job = None
                self.refresh()
                self._pump_outcomes()
        job.result.connect(ready)
        job.failed.connect(failed)
        job.finished.connect(retire)
        job.finished.connect(job.deleteLater)
        self.refresh()
        job.start()

    def run_started(self, run, plan, preview):
        task = self.loaded_task
        if (not task or task['scenario'] != self.workspace.scenario or
                task['plan_hash'] != plan.get('plan_hash')):
            self.active_task_run = None
            return
        self.active_task_run = dict(task, run_id=run.run_id, preview=bool(preview))
        self._record_outcome(task['task_id'], 'planned' if preview else 'simulated',
                             'Preview started; completion pending.' if preview else 'Simulation started; completion pending. No physical execution.')

    def _matching_run(self):
        task = self.active_task_run
        run = self.workspace.run
        return (task if task and run is not None and task['run_id'] == getattr(run, 'run_id', None)
                and task['scenario'] == self.workspace.scenario
                and task['plan_hash'] == (getattr(run, 'plan', {}) or {}).get('plan_hash') else None)

    def _observe_outcome(self, status):
        task = self._matching_run()
        if not task:
            return
        if status.get('state') == 'completed' and not status.get('pending_captures'):
            self._record_outcome(task['task_id'], 'previewed' if task['preview'] else 'simulation_completed',
                                 'Associated preview completed; no execution.' if task['preview'] else 'Associated simulation run completed; not physical execution evidence.')
            self.active_task_run = None
        elif status.get('state') in ('stopped', 'cancelled'):
            self.run_stopped()

    def run_stopped(self, reason='Associated simulation stopped before completion'):
        task = self._matching_run()
        if task:
            status = self._status()
            if status.get('state') == 'completed' and not status.get('pending_captures'):
                self._observe_outcome(status)
            else:
                self._record_outcome(task['task_id'], 'cancelled', reason)
        self.active_task_run = None

    def run_failed(self, reason):
        task = self._matching_run()
        if task:
            self._record_outcome(task['task_id'], 'failed', 'Associated simulation paused after a display/runtime error: '+_redact(reason)[:400])

    def close(self):
        self.run_stopped('Viewer closed before the associated simulation completed')
        self.closed = True
        self.generation += 1
        if self.job is not None:
            self.job.cancel()
            self.job.wait(2500)
        if self.outcome_job is not None:
            if not self.outcome_job.wait(2000):
                self.outcome_job.cancel()
                self.outcome_job.wait(1500)
            self.outcome_job = None
        # Close-time flushing is bounded and local-only. Normal rendering never
        # waits for SQLite or subprocess startup. Keep only the latest episode.
        if self.outcome_queue:
            request = self.outcome_queue[-1]
            job = self.outcome_factory(request, self.workspace.window, timeout_s=1.5)
            job.start()
            if not job.wait(2000):
                job.cancel(); job.wait(1500)
            job.deleteLater()
            self.outcome_queue.clear()
        self.proposal = self.proposal_context = None
