"""Facility-to-robot orchestration, explicitly started by the operator.

The runner uses a separate bounded polling thread so a slow CAD frame cannot
delay its heartbeat or Stop. Construction, scene changes and rehearsal never
dispatch motion. Device I/O remains owned by the existing robot backend.
"""
from __future__ import annotations

import copy
import json
import math
import threading
import time
from pathlib import Path

from facility_execution import observation_from_snapshot, odom_to_map, validate_alignment
from facility_execution_runner import FacilityExecutionRunner, TERMINAL


class ExecutionSession:
    """One reviewed mission; a fresh instance is required for another start."""
    def __init__(self, runner, adapter, snapshot_reader, *, result_dir=None, clock=time.monotonic):
        self.runner, self.adapter, self.snapshot_reader = runner, adapter, snapshot_reader
        self.result_dir = Path(result_dir) if result_dir else None
        self.clock = clock
        self.thread = None
        self.cancel_event = threading.Event()
        self.lock = threading.Lock()
        self.latest_snapshot = {}
        self.latest_status = runner.status()
        self.started_s = None
        self.persistence_error = None

    @property
    def active(self):
        with self.lock:
            unsettled = self.latest_status.get('stop_confirmed') is False and self.thread is not None
        return bool(self.thread is not None and self.thread.is_alive() or unsettled)

    def reconcile(self):
        if self.thread is not None and not self.thread.is_alive() and self.active:
            previous = self.runner.status()['state']
            result = (self.runner.tick({'valid':False}) if previous == 'stopping' else
                      self.runner.reconcile_stop())
            with self.lock:
                self.latest_status = result
            if result['state'] != previous:
                self._persist()

    def _observation(self):
        snapshot = self.snapshot_reader()
        with self.lock:
            self.latest_snapshot = copy.deepcopy(snapshot)
        try:
            observation = observation_from_snapshot(snapshot, now_ns=int(self.clock()*1e9))
        except (ValueError, TypeError, KeyError) as exc:
            observation = {'valid': False, 'error': str(exc)}
        return observation

    def review(self):
        result = self.runner.review(self._observation())
        with self.lock:
            self.latest_status = result
        return result

    def start(self):
        if self.thread is not None:
            raise ValueError('This reviewed task has already been used')
        observation = self._observation()
        # Record current B/ownership state before authorizing the first step.
        if self.adapter.manual_cancel_requested():
            raise ValueError('Release manual controls and review the starting pose again')
        result = self.runner.start(observation)
        self.started_s = self.clock()
        with self.lock:
            self.latest_status = result
        self.thread = threading.Thread(target=self._work, name='facility-execution', daemon=True)
        self.thread.start()

    def cancel(self):
        self.cancel_event.set()

    def _work(self):
        try:
            while True:
                started = self.clock()
                if self.cancel_event.is_set():
                    self.runner.cancel('Operator Stop cancelled the task')
                # Heartbeats and raw manual-stop evidence must not depend on
                # whether the current operation is motor-driven or a dwell.
                self.adapter.client.heartbeat()
                observation = self._observation()
                observation['cancel_requested'] = self.adapter.manual_cancel_requested()
                result = self.runner.tick(observation)
                with self.lock:
                    self.latest_status = result
                if result['state'] in TERMINAL:
                    break
                time.sleep(max(.005, .1-(self.clock()-started)))
        except Exception as exc:
            self.runner.cancel('Execution supervisor error: '+str(exc)[:300])
            # Continue collecting an own-request stop proof, without dispatching.
            deadline = self.clock()+11.
            while self.runner.status()['state'] == 'stopping' and self.clock()<deadline:
                try:
                    self.runner.tick({'valid': False})
                except Exception:
                    break
                time.sleep(.1)
            with self.lock:
                self.latest_status = self.runner.status()
        finally:
            self._persist()

    def snapshot(self):
        with self.lock:
            return copy.deepcopy(self.latest_status), copy.deepcopy(self.latest_snapshot)

    def _persist(self):
        if self.result_dir is None:
            return
        try:
            status, snapshot = self.snapshot()
            record = {'schema_version': 1, 'kind': 'facility_measured_execution',
                      'source': 'measured_robot_feedback', 'status': status,
                      'task': self.runner.task, 'alignment': self.runner.alignment,
                      'last_base_pose': snapshot.get('base_pose'),
                      'replan_context': self.runner.replan_context(),
                      'global_localization_verified': False}
            self.result_dir.mkdir(parents=True, exist_ok=True)
            path = self.result_dir/(str(status.get('run_id') or 'unstarted')+'.json')
            temp = path.with_suffix('.tmp')
            temp.write_text(json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
            temp.replace(path)
        except Exception as exc:
            self.persistence_error = str(exc)[:300]

    def close(self):
        if self.thread is not None and self.thread.is_alive():
            self.cancel()
            self.thread.join(timeout=3.)


class FacilityExecutionIntegration:
    """Binds the UI to the existing client, without creating a new client."""
    def __init__(self, workspace):
        from facility_execution_ui import FacilityExecutionController
        self.workspace = workspace
        self.session = None
        self.adapter = None
        self.last_refresh = 0.
        self.last_status = None
        self.last_reconcile = 0.
        self.physical_display = False
        self.review_context = None
        self.closed = False
        self.ui = FacilityExecutionController(workspace, callbacks={
            'plan_ready': self._plan_ready, 'prepare': self.prepare,
            'execute': self.execute, 'stop': self.stop})
        self.panel = self.ui.panel
        self.panel.prepare_button.setText('Review measured starting state')
        self.panel.prepare_button.setToolTip('Read-only rehearsal with current robot pose. Does not send a motion command.')

    @property
    def active(self):
        return self.session is not None and self.session.active

    def _voice_call(self, method, *values, **fields):
        callback = getattr(self.workspace.window, '_voice_call', None)
        if callback is not None:
            return callback(method, *values, **fields)

    def _plan_ready(self, plan):
        self.clear_review('New laboratory plan selected', clear_alignment=False)
        self.workspace.adopt_lab_plan(plan)

    def clear_review(self, reason, *, clear_alignment=True):
        if self.active:
            raise ValueError('Stop the physical task before changing its scene or plan')
        self.session = self.adapter = None
        self.review_context = None
        self.physical_display = False
        self.ui.invalidate(reason, clear_alignment=clear_alignment)

    def _identity(self, context):
        return (context['profile']['profile_hash'],
                (context.get('alignment') or {}).get('alignment_hash'),
                (context.get('task') or {}).get('task_hash'),
                (context.get('plan') or {}).get('plan_hash'))

    def _client(self):
        return self.workspace.window.trial_client

    def _capability(self):
        client = self._client()
        if client is None:
            return False, 'Simulation-only session · physical output is disconnected'
        view = client.poll()
        if not view.get('connected'):
            return False, 'Robot execution backend is not connected'
        if (view.get('state') or {}).get('facility_environment_protocol') != 1:
            return False, 'Load the laboratory-aware backend during an attended maintenance session before physical testing'
        if 'operator_stop_monotonic_s' not in (view.get('inputs') or {}):
            return False, 'Updated controller stop evidence is required before physical testing'
        inputs = view.get('inputs') or {}
        if (inputs.get('manual_armed') or not inputs.get('neutral') or
                inputs.get('active') or inputs.get('awaiting_terminal')):
            return False, 'Physical controller is occupied; release controls and press B before task review'
        if not view.get('input_connected') or not inputs.get('ready'):
            return False, 'Fresh ready controller input is required'
        return True, 'Physical task adapter available · confirm the measured starting alignment'

    def prepare(self, context):
        if self.active:
            raise ValueError('A physical task is already active')
        if context['profile']['profile_id'] != 'lab':
            raise ValueError('Real animal-room mode is preparation-only at this stage')
        available, reason = self._capability()
        if not available:
            raise ValueError(reason)
        if not context.get('task') or not context.get('alignment'):
            raise ValueError('Record the matching starting point and rehearse the task first')
        if self.workspace.snapshot_reader is None:
            raise ValueError('Measured telemetry reader is unavailable')
        from facility_execution_adapter import FacilityExecutionAdapter
        adapter = FacilityExecutionAdapter(self._client(), context['task'], context['alignment'],
                                          snapshot_reader=self.workspace.snapshot_reader)
        runner = FacilityExecutionRunner(context['task'], context['alignment'], adapter,
                    review_fn=adapter.review_fn, preview_validator=adapter.preview_validator)
        session = ExecutionSession(runner, adapter, self.workspace.snapshot_reader,
                                   result_dir=self.workspace.result_dir/'physical')
        session.review()
        self.session, self.adapter = session, adapter
        reviewed=session.latest_status
        review_event=('preview_passed' if reviewed.get('state')=='ready' and
                      reviewed.get('can_start') is True else 'preview_failed')
        self._voice_call('notify',review_event,context='planning',
                         run_id=str(session.latest_status.get('run_id') or ''))
        self.review_context = self._identity(context)
        self.last_refresh = 0.
        self.tick(time.monotonic(), force=True)

    def execute(self, context):
        if self.session is None or self.review_context != self._identity(context):
            raise ValueError('The task or alignment changed; review the measured start again')
        available, reason = self._capability()
        if not available:
            raise ValueError(reason)
        if self.workspace.run:
            self.workspace.run.stop()
        self.workspace.run = None
        self.workspace.previewing = False
        self.workspace.travelled_m = 0.
        self.workspace.previous_xy = None
        self.session.start()
        self._voice_call('notify','execution_requested',context='physical',
                         run_id=str(self.session.latest_status.get('run_id') or ''))
        self.physical_display = True
        self.workspace.last_render = 0.
        self.tick(time.monotonic(), force=True)

    def stop(self):
        if self.session is not None:
            self.session.cancel()
            self._voice_call('notify','stop_requested',context='physical',
                             run_id=str(self.session.latest_status.get('run_id') or ''))

    def tick(self, now, *, force=False):
        if self.closed or (not force and now-self.last_refresh < .2):
            return
        self.last_refresh = now
        if self.session is not None and now-self.last_reconcile >= 1.:
            self.session.reconcile()
            self.last_reconcile = now
        active = self.active
        if self.session is not None:
            status, snapshot = self.session.snapshot()
            self.last_status = status
            self._voice_call('observe_facility',status)
            if active and snapshot:
                self.workspace.measured_snapshot = snapshot
            current = self.review_context == self._identity(self.ui.context())
            if active:
                message = f"Physical step {status['index']+1}/{len(self.session.runner.task['operations'])} · {status['reason']}"
                available = False
            else:
                available, message = self._capability()
                if status['state'] != 'ready':
                    message = status['state']+' · '+status['reason']
            self.ui.set_runtime_state(dict(active=active, stop_confirmed=status['stop_confirmed'],
                can_prepare=available and not active, can_execute=available and current and status['can_start'], message=message))
        else:
            try:
                available, message = self._capability()
            except Exception as exc:
                available, message = False, str(exc)[:300]
            self.ui.set_runtime_state(dict(active=False, can_prepare=available, can_execute=False,
                                           stop_confirmed=True, message=message))
        window = self.workspace.window
        if self.workspace.active:
            window.trial_execute_button.setEnabled(self.panel.execute_button.isEnabled())
            window.trial_execution_status.setText(self.panel.status.text())
            window.connection.setText('PHYSICAL TASK' if self.physical_display else 'SIMULATION')
            if self.physical_display:
                window.stage_tag.setText('MEASURED · manual map alignment')

    def measured_frame(self):
        if not self.physical_display or self.session is None:
            return None
        snapshot = self.workspace.measured_snapshot
        try:
            obs = observation_from_snapshot(snapshot)
            validate_alignment(self.session.runner.alignment, obs)
            pose = odom_to_map(self.session.runner.alignment, obs['pose_xyyaw'])
        except (ValueError, KeyError, TypeError):
            return None
        frame = copy.deepcopy(self.workspace.pose.frame())
        frame['base_pose']['xyz'][:2] = pose[:2]
        frame['base_pose']['quaternion_wxyz'] = [math.cos(pose[2]/2), 0., 0., math.sin(pose[2]/2)]
        frame['base_pose']['source'] = 'manually_aligned_measured_odometry'
        # Missing joint feedback remains explicitly unverified; never replace
        # it with the predicted arm trajectory from the task being executed.
        measured = snapshot.get('joint_positions_rad_m') or {}
        frame['joints'].update({k: v for k, v in measured.items()
                                if k in frame['joints'] and type(v) in (int, float) and math.isfinite(v)})
        frame['source'] = 'measured_base_with_available_joint_feedback'
        frame['joint_quality'] = {k: copy.deepcopy((snapshot.get('joint_quality') or {}).get(k,{}))
                                   if k in measured else {'valid':False,'source':'held_unverified_display_pose'}
                                  for k in frame['joints']}
        frame['unverified_display_joints'] = sorted(set(frame['joints'])-set(measured))
        return frame

    def display_status(self):
        if not self.physical_display or self.last_status is None:
            return None
        s = self.last_status
        total = len(self.session.runner.task['operations'])
        return dict(state=s['state'], stage=(s.get('operation') or {}).get('kind', s['state']),
                    message=s['reason'], progress=s['index']/max(1,total),
                    elapsed_s=max(0.,time.monotonic()-(self.session.started_s or time.monotonic())),
                    current_target_id=(s.get('operation') or {}).get('target_id'),
                    waypoints_xy_m=(self.workspace.plan or {}).get('waypoints_xy_m',[]),
                    source='measured_robot_feedback', global_localization_verified=False)

    def report(self):
        return dict(profile=self.ui.profile(), alignment=self.ui.alignment,
                    status=self.last_status, physical_display=self.physical_display,
                    persistence_error=self.session.persistence_error if self.session else None)

    def close(self):
        self.closed = True
        if self.session:
            self.session.close()
        self.ui.close()
