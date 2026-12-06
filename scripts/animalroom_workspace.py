"""Dengo Facility workspace with distinct simulation and measured execution.

The existing dashboard owns the window and its real-execution client. This
controller delegates explicit physical tasks to a separately reviewed adapter.
Simulation-only sessions have no physical client and cannot dispatch tasks.
"""
from pathlib import Path
from datetime import datetime
import copy
import json
import math
import time

from PySide6.QtCore import QThread, Signal, Qt, QTimer
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QScrollArea, QGroupBox, QVBoxLayout, QPushButton, QLabel

from animalroom_workspace_tools import WorkspaceTools
from viewer_performance import FrameTimings
from twin_measurement_stream import LatestMeasurements

ROOT = Path(__file__).resolve().parents[1]


class _Job(QThread):
    result = Signal(object)
    failed = Signal(str)

    def __init__(self, function, parent=None):
        super().__init__(parent)
        self.function = function

    def run(self):
        try:
            self.result.emit(self.function())
        except Exception as exc:
            self.failed.emit(str(exc))
        finally:
            self.function = None


def execution_busy(view):
    """No switch away from a currently executing/uncertain physical task."""
    view = view if isinstance(view, dict) else {}
    state = view.get('state') or {}
    inputs = view.get('inputs') or {}
    return bool(view.get('awaiting_submission_ack') or view.get('can_stop') or
                (view.get('pending_request_id') and not view.get('stop_confirmed')) or
                inputs.get('active') or inputs.get('awaiting_terminal') or
                inputs.get('execution_enabled') or
                (state.get('request_id') and state.get('phase') in
                 ('preparing', 'running', 'stopping', 'finishing')))


class FacilityWorkspace(WorkspaceTools):
    def __init__(self, window, studio_pose, *, loader=None, planner=None, result_dir=None,
                 snapshot_reader=None, image_reader=None, telemetry_dir=None):
        from animalroom_panel import FacilityPanel, FacilityMap
        from animalroom_modalities import FacilityModalities
        from animalroom_actions import FacilityActions
        self.window = window
        self.studio_pose = studio_pose
        self.pose = None
        self.renderer = None
        self.active = False
        self.busy = False
        self.scenario = 'studio'
        self.plan = None
        self._pending_lab_plan = None
        self.run = None
        self._voice_run_id = ''
        self._voice_run_state = None
        self._voice_planning_id = None
        self.previewing = False
        self.job = None
        self.measurement_stream = LatestMeasurements(snapshot_reader, image_reader, telemetry_dir)
        self.camera_preview_enabled = bool(getattr(window,'camera_preview_enabled',True))
        self.measurement_stream.set_images_enabled(self.camera_preview_enabled)
        self.measurement_sequence = 0
        self.measurement_presented = {}
        self.timings = FrameTimings()
        self.render_interval = 1./15.
        self.render_cost = 0.
        self.loader = loader
        self.planner = planner
        self.closing = False
        self.last_render = 0.
        self.last_status = 0.
        self.last_image = None
        self.presentation_frame = None
        self.presentation_status = None
        self.capture_saved = False
        self.display_error = None
        self.execution_frame = None
        self.initial_frame = None
        self.execution_doors = {}
        self.obstacles = []
        self.validation_report = None
        self.registration = None
        self.localization_record = None
        self.snapshot_reader, self.image_reader = snapshot_reader, image_reader
        self.telemetry_dir = telemetry_dir
        self.measured_snapshot = {}
        self.measured_images = {}
        self.measured_versions = {}
        self.sim_images = {}
        self.last_measurement = 0.
        self.last_measurement_display = 0.
        self.travelled_m = 0.
        self.previous_xy = None
        self.last_obstacle_revision = None
        self.result_dir = Path(result_dir or ROOT/'log/facility_missions')
        self.panel = FacilityPanel()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.panel)
        window.tabs.addTab(scroll, 'Facility')
        self.tab_index = window.tabs.indexOf(scroll)
        self.map = FacilityMap()
        self.map.setMinimumSize(70, 60)
        window.map_pages.addWidget(self.map)
        self.modalities = FacilityModalities()
        self.modalities.set_camera_preview(self.camera_preview_enabled)
        data_scroll = QScrollArea()
        data_scroll.setWidgetResizable(True)
        data_scroll.setWidget(self.modalities)
        window.tabs.addTab(data_scroll, 'Data')
        self.data_tab_index = window.tabs.indexOf(data_scroll)
        self.actions = FacilityActions()
        action_scroll = QScrollArea()
        action_scroll.setWidgetResizable(True)
        action_scroll.setWidget(self.actions)
        window.tabs.addTab(action_scroll, 'Sim actions')
        self.actions_tab_index = window.tabs.indexOf(action_scroll)
        window.tabs.setTabVisible(self.actions_tab_index, False)
        for signal, handler in (
            (self.actions.preview_requested, self.preview),
            (self.actions.run_requested, self.start),
            (self.actions.pause_requested, self.toggle_pause),
            (self.actions.stop_requested, self.stop),
            (self.actions.skip_requested, self.skip_current),
            (self.actions.reset_requested, self.reset),
            (self.actions.clear_obstacles_requested, self.clear_obstacles),
        ):
            signal.connect(handler)
        self.actions.obstacle_requested.connect(lambda: self.add_obstacle({'kind': 'ahead'}))
        self.actions.plan_requested.connect(lambda: self.navigate_role(0))
        self.panel.scene_requested.connect(self.select_scene)
        self.panel.selection_changed.connect(self.invalidate_plan)
        self.panel.plan_requested.connect(self.prepare)
        self.panel.preview_requested.connect(self.preview)
        self.panel.run_requested.connect(self.start)
        self.panel.pause_requested.connect(self.toggle_pause)
        self.panel.stop_requested.connect(self.stop)
        self.panel.reset_requested.connect(self.reset)
        self.panel.plan_patrol_requested.connect(self.prepare_patrol)
        self.panel.skip_requested.connect(self.skip_current)
        self.panel.save_mission_requested.connect(self.save_mission)
        self.panel.load_mission_requested.connect(self.load_mission)
        self.panel.restore_mission_requested.connect(self.restore_mission)
        self.panel.obstacle_requested.connect(self.add_obstacle)
        self.panel.clear_obstacles_requested.connect(self.clear_obstacles)
        self._build_validation_controls()
        from facility_execution_workspace import FacilityExecutionIntegration
        self.execution = FacilityExecutionIntegration(self)
        self.execution_assist = self.execution.ui
        self.panel.layout().addWidget(self.execution.panel)
        alignment_shortcut = QPushButton('Execution environment & starting alignment')
        alignment_shortcut.clicked.connect(lambda: scroll.ensureWidgetVisible(self.execution.panel, 0, 20))
        self.panel.layout().insertWidget(2, alignment_shortcut)
        from animalroom_agent_ui import FacilityAgentController
        self.agent_assist = FacilityAgentController(self)
        self.panel.layout().addWidget(self.agent_assist.panel)
        self.measurement_stream.start()
        self.measurement_timer = QTimer(window)
        self.measurement_timer.timeout.connect(lambda: self.refresh_measurements(time.monotonic()))
        self.measurement_timer.start(50)

    def _voice(self, event, *, context='simulation', run_id=None, details=None):
        callback = getattr(self.window, '_voice_call', None)
        if callback is not None:
            callback('notify', event, context=context,
                     run_id=getattr(self,'_voice_run_id','') if run_id is None else run_id,details=details)

    def set_camera_preview(self, enabled):
        """Pause display bitmaps while keeping measured telemetry available."""
        self.camera_preview_enabled = bool(enabled)
        self.measurement_stream.set_images_enabled(self.camera_preview_enabled)
        self.measured_images,self.measured_versions = {},{}
        self.modalities.set_camera_preview(self.camera_preview_enabled)
        self.last_render = 0.
        self._forward_measured_strip()

    def _observe_sim_voice(self, status):
        if self.run is None or (getattr(self, 'execution', None) and self.execution.physical_display):
            self._voice_run_state = None
            return
        state = status.get('state')
        previous = self._voice_run_state
        self._voice_run_state = state
        if previous is not None and state != previous:
            event = {'running':'sim_started', 'paused':'sim_paused', 'blocked':'sim_paused',
                     'completed':'sim_completed', 'stopped':'sim_cancelled', 'failed':'sim_failed'}.get(state)
            if state == 'running' and previous in ('paused', 'blocked'):
                event = 'sim_resumed'
            if event:
                self._voice(event)
        if status.get('source')=='simulation':
            self._observe_sim_workflow_voice(status)
            callback = getattr(self.window,'_voice_call',None)
            if callback is not None:
                callback('observe_simulation',self.run,status,run_id=self._voice_run_id)

    def _observe_sim_workflow_voice(self, status):
        """Output-only stage narration; errors never pause a simulated task."""
        if status.get('source')!='simulation' or getattr(self,'pose',None) is None:
            return
        try:
            if not hasattr(self,'_voice_narrator'):
                from engineer_simulation_narration import SimulationNarrator
                self._voice_narrator=SimulationNarrator()
            for event in self._voice_narrator.observe(self.run,status,self.pose.scene):
                self._voice(event['key'],details=event['details'])
            if (status.get('state')!='running' or self.scenario not in ('dog','monkey') or
                    status.get('stage') not in ('aim','door_close','settle','gesture','observe')):
                return
            engine=getattr(self.run,'current_run',None) or self.run
            target=engine.plan.get('target',{})
            identity=(getattr(self.run,'run_id',None),target.get('id'))
            if getattr(self,'_voice_visibility_run',None)!=identity[0]:
                self._voice_visibility_run=identity[0]
                self._voice_animals_seen=set()
                self._voice_animals_unconfirmed=set()
                self._voice_visibility_at=0.
            now=time.monotonic()
            if identity in self._voice_animals_seen or now-self._voice_visibility_at<1.:
                return
            self._voice_visibility_at=now
            probe=getattr(self,'_voice_visibility_probe',None)
            if probe is None or probe.pose is not self.pose:
                from engineer_sim_visibility import SimAnimalVisibility
                probe=self._voice_visibility_probe=SimAnimalVisibility(self.pose)
            result=probe.evaluate(target)
            self._voice_visibility_result=result
            details=dict(source='simulation',scenario=self.scenario,
                         target_id=target.get('id'),compartment_id=target.get('compartment_id'),
                         room_id=target.get('room_id'),visibility=result)
            if (result.get('visible') is True and
                    result.get('evidence')=='animal_surface_first_hit_in_camera_frustum'):
                self._voice_animals_seen.add(identity)
                details.update(visible=True,evidence='simulation_geometry',animal_label=result.get('animal_label'))
                self._voice('sim_animal_visible',details=details)
            elif (status.get('stage')=='observe' and status.get('observation_elapsed_s',0.)>=4.
                  and identity not in self._voice_animals_unconfirmed):
                self._voice_animals_unconfirmed.add(identity)
                self._voice('sim_animal_unconfirmed',details=details)
        except Exception as exc:
            self._voice_narration_error=type(exc).__name__+': '+str(exc)[:160]

    def navigate_role(self, index):
        """Navigate the active context without stopping or replacing a mission."""
        if not self.active:
            return False
        target = {0: self.tab_index, 1: self.data_tab_index,
                  2: self.actions_tab_index, 3: self.tab_index}.get(index)
        if target is None:
            return False
        self.window.tabs.setCurrentIndex(target)
        self._update_actions()
        return True

    def role_for_tab(self, index):
        if not self.active:
            return index
        return {self.tab_index: 0, self.data_tab_index: 1,
                self.actions_tab_index: 2}.get(index, index)

    def _update_actions(self, status=None):
        status = status if status is not None else self.run.status() if self.run else {}
        self._observe_sim_voice(status)
        self.presentation_status = status
        error = self.display_error
        if not error and not self.panel.error_label.isHidden():
            error = self.panel.error_label.text()
        self.actions.set_state(active=self.active, ready=self.pose is not None,
                               busy=self.busy, plan=self.plan, status=status,
                               previewing=self.previewing, error=error,
                               obstacles=bool(self.obstacles))
        if hasattr(self, 'agent_assist'):
            self.agent_assist.refresh()

    def refresh_presentation(self, *, include_image=True):
        """Present cached simulation data without advancing or changing mode."""
        if not self.active:
            return
        if self.pose is None:
            self.window.robot_display.set_facility_state(
                {'state': 'loading' if self.busy else 'idle', 'stage': 'Loading facility'}, {},
                scenario=self.scenario, scene=None, route=[], images={})
            return
        status = self.presentation_status or (self.run.status() if self.run else {'state': 'idle'})
        frame = self.presentation_frame or self.pose.frame()
        route = status.get('waypoints_xy_m') or (self.plan or {}).get('waypoints_xy_m', [])
        self.window.robot_display.set_facility_state(
            status, frame, scenario=self.scenario, scene=self.pose.scene, route=route,
            travelled_m=self.travelled_m, images=self.sim_images,
            measured_snapshot=self.measured_snapshot, measured_images=self.measured_images)
        if include_image and self.last_image is not None:
            self.window.robot_display.set_facility_image(self.last_image)

    def _job(self, function, callback, *, on_error=None):
        if self.busy:
            return
        self.busy = True
        planning = getattr(callback, '__name__', '') == '_planned'
        planning_id = 'plan-'+str(time.monotonic_ns())
        if planning:
            self._voice_planning_id = planning_id
            self._voice('planning_started',context='planning',run_id=planning_id)
        self.panel.set_loading(True, 'Working locally · robot outputs disconnected')
        self._update_actions()
        job = _Job(function, self.window)
        self.job = job
        def ready(value):
            self.busy = False
            if not self.closing:
                self.panel.set_loading(False)
                try:
                    callback(value)
                except Exception as exc:
                    if planning:
                        self._voice('planning_failed',context='planning',run_id=planning_id)
                    if on_error is not None:
                        on_error()
                    self.panel.set_error(str(exc))
                finally:
                    if planning:self._voice_planning_id = None
                self._update_actions()
        def failed(message):
            self.busy = False
            if self.closing:
                return
            self.panel.set_loading(False)
            if planning:
                self._voice('planning_failed',context='planning',run_id=planning_id)
                self._voice_planning_id = None
            if on_error is not None:
                on_error()
            self.panel.set_error(message)
            self._update_actions()
        job.result.connect(ready)
        job.failed.connect(failed)
        job.finished.connect(job.deleteLater)
        def retire():
            if self.job is job:
                self.job = None
        job.finished.connect(retire)
        job.start()

    def _release_scene(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
        self.pose = None
        self.last_image = None
        self.presentation_frame = None
        self.presentation_status = None
        # Retired Qt worker closures and native mesh buffers must be reclaimed
        # before compiling another facility on the 8 GB robot host.
        from animalroom_scene import release_display_memory
        release_display_memory()

    def select_scene(self, name, *, pending_plan=None):
        if name not in ('studio', 'lab', 'monkey', 'dog') or self.busy:
            return False
        if getattr(self, 'execution', None) and self.execution.active:
            self.panel.set_error('Stop the physical task before changing scenes.')
            return False
        w = self.window
        # Read-only poll closes the gap between timer refresh and user click.
        view = w.trial_status
        if w.trial_client is not None:
            if w.trial_client.awaiting_submission_ack():
                self.panel.set_error('A physical execution request is still awaiting acknowledgement.')
                return
            try:
                view = w.trial_client.poll()
            except (OSError, ValueError, TypeError):
                pass
        if execution_busy(view):
            self.panel.set_scene(self.scenario, getattr(self.pose, 'scene', {}))
            self.panel.set_error('Finish or stop the physical task before changing scenes.')
            return False
        if pending_plan is not None:
            from facility_execution import _validated_plan
            from facility_lab_scene import set_active_profile
            try:
                pending_plan = _validated_plan(pending_plan)
                if name != 'lab':
                    raise ValueError('Laboratory missions require the matching laboratory scene')
                set_active_profile(pending_plan['profile'], pending_plan['start_pose_xyyaw'])
            except (OSError, ValueError, TypeError) as exc:
                self._error(exc)
                return False
        self._pending_lab_plan = copy.deepcopy(pending_plan)
        if hasattr(self, 'execution'):
            self.execution.clear_review('Scene changed; confirm the matching physical starting point again')
        if hasattr(self, 'agent_assist'):
            self.agent_assist.invalidate()
        self.stop()
        self.display_error = None
        w.stop_preview()
        w.invalidate_program_preview()
        self.plan = None
        self.run = None
        self.execution_frame = None
        self.initial_frame = None
        self.execution_doors = {}
        self.obstacles = []
        self.validation_report = None
        self.travelled_m = 0.
        self.previous_xy = None
        self.sim_images = {}
        self._release_scene()
        self.scenario = name
        self.active = name != 'studio'
        if self.active and hasattr(w, 'release_studio_renderer'):
            w.release_studio_renderer()
        self._set_controls()
        if not self.active:
            self.panel.set_scene('studio', {})
            w.map_pages.setCurrentWidget(w.map)
            w.set_mode('live')
            w.last_render = 0.
            return True
        w.tabs.setCurrentIndex(self.tab_index)
        w.mode = 'sim'
        w.live_button.setChecked(False)
        w.sim_button.setChecked(True)
        w.map_pages.setCurrentWidget(self.map)
        self.map.set_scene({})
        self.map.set_route([])
        self.map.set_obstacles([])
        w.viewport.clear()
        w.viewport.setText('Loading facility…')
        w.stage_tag.setText('SIMULATION · loading '+name)
        def load():
            if self.loader:
                return self.loader(name)
            from animalroom_scene import load_scenario
            return load_scenario(name)
        def restore_studio():
            self._pending_lab_plan = None
            self.active = False
            self.scenario = 'studio'
            self._release_scene()
            self._set_controls()
            self.panel.set_scene('studio', {})
            w.map_pages.setCurrentWidget(w.map)
            w.set_mode('live')
        self._job(load, self._loaded, on_error=restore_studio)
        return True

    def adopt_lab_plan(self, plan):
        """Load the plan's own template before adoption; never preview or execute."""
        if self.busy or execution_busy(self.window.trial_status):
            self.panel.set_error('Finish the current operation before replacing the laboratory plan.')
            return False
        from facility_execution import _validated_plan
        try:
            plan = _validated_plan(plan)
            scene = getattr(self.pose, 'scene', {})
            profile = scene.get('config', {}).get('profile', {})
            same_scene = (self.scenario == 'lab' and self.pose is not None and
                          profile.get('profile_hash') == plan['profile_hash'] and
                          scene.get('robot_spawn') == plan['start_pose_xyyaw'])
            if same_scene:
                self.stop()
                self._planned(plan)
                return True
            return self.select_scene('lab', pending_plan=plan)
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)
            return False

    def _loaded(self, pose):
        self.pose = pose
        pose.model.vis.global_.offwidth = 960
        pose.model.vis.global_.offheight = 640
        pose.model.vis.quality.shadowsize = 512
        self.renderer = pose.mj.Renderer(pose.model, height=540, width=960,
                                         max_geom=pose.model.ngeom+1000)
        from animalroom_scene import apply_render_profile
        apply_render_profile(self.renderer, pose.mj)
        self.panel.set_scene(self.scenario, pose.scene)
        self.initial_frame = copy.deepcopy(pose.frame())
        self.execution_frame = copy.deepcopy(self.initial_frame)
        self.execution_doors = dict(pose.door_fractions)
        if self.scenario == 'lab' and hasattr(self, 'execution_assist'):
            self.execution_assist.set_profile(pose.scene['config']['profile'], reference=pose.scene['robot_spawn'])
        self.map.set_scene(pose.scene)
        self.reset_camera()
        self.last_render = 0.
        self.window.follow.setChecked(True)
        self.window.stage_tag.setText('SIMULATION · '+self.scenario+' · kinematic')
        self.window.notice.setText('Facility simulation only. No real commands, localization or measured inspection claims.')
        self.tick(0., time.monotonic())
        pending = getattr(self, '_pending_lab_plan', None)
        self._pending_lab_plan = None
        if pending is not None:
            self._planned(pending)

    def _set_controls(self):
        w = self.window
        w.facility_view.setVisible(self.active)
        for i in range(min(3, w.tabs.count())):
            w.tabs.setTabEnabled(i, not self.active)
            w.tabs.setTabVisible(i, not self.active)
        for b in w.nav_buttons:
            b.setEnabled(True)
        w.tabs.setTabText(self.tab_index, 'Plan' if self.active else 'Facility')
        w.tabs.setTabText(self.data_tab_index, 'Observe' if self.active else 'Data')
        w.tabs.setTabText(self.actions_tab_index, 'Actions')
        w.tabs.setTabVisible(self.actions_tab_index, self.active)
        w.fullscreen_button.setEnabled(True)
        if self.active:
            w.trial_execute_button.setEnabled(False)
            w.trial_preview_button.setEnabled(True)
            w.play_button.setEnabled(True)
            w.trial_stop_button.setEnabled(True)
            w.trial_preview_status.setText('Preview: offline facility mission')
            w.trial_execution_status.setText('Real execution unavailable · map and robot calibration required')
            w.plan_title.setText('Laboratory validation' if self.scenario == 'lab' else 'Animal-room simulation')
            w.connection.setText('SIMULATION')
        self._update_actions()

    def invalidate_plan(self, *_):
        if self.busy or getattr(self, 'execution', None) and self.execution.active:
            return
        self.stop()
        self.plan = None
        self.panel.set_plan({})
        self.map.set_route([])
        self._update_actions()

    def prepare(self, target_id):
        if not self.pose or self.busy or getattr(self, 'execution', None) and self.execution.active:
            return
        self.stop()
        self.plan = None
        self.panel.set_plan({})
        frame = self.execution_frame or self.pose.frame()
        xyz = frame['base_pose']['xyz']
        q = frame['base_pose']['quaternion_wxyz']
        yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
        start = [xyz[0], xyz[1], yaw]
        scenario = self.scenario
        def plan():
            if self.planner:
                return self.planner(scenario, target_id, start_pose=start)
            if scenario == 'lab':
                from facility_execution import make_lab_plan
                return make_lab_plan(self.pose.scene['config']['profile'], self.pose.scene['robot_spawn'])
            from animalroom_mission import plan_inspection
            return plan_inspection(scenario, target_id, start_pose=start,
                                   initial_door_fractions=dict(self.execution_doors))
        self._job(plan, self._planned)

    def _planned(self, plan):
        if getattr(self, 'execution', None) and self.execution.active:
            raise ValueError('Finish or stop the physical task before replacing its plan')
        self.plan = plan
        self.run = None
        self.presentation_status = {'state': 'idle', 'stage': 'Plan ready'}
        self._active_route_revision = None
        self.validation_report = None
        self.validation_label.setText('No geometry report for this plan. Physical output stays disconnected.')
        if plan.get('kind') == 'dengo_lab_mission':
            from facility_execution_preview import summary
        elif plan.get('kind') == 'dengo_patrol_mission':
            from animalroom_patrol import summary
            self.panel.set_queue(plan['target_ids'])
        else:
            from animalroom_mission import summary
        self.panel.set_plan(summary(plan))
        self.map.set_route(plan.get('waypoints_xy_m', []))
        target = self._first_target(plan)
        self.map.set_target(target['approach'][:2])
        self.window.plan_title.setText(('Laboratory · ' if self.scenario == 'lab' else 'Facility · ')+str(target['id'])+
                                       (' · patrol' if plan.get('legs') else ''))
        self.window.notice.setText('Laboratory task and room-boundary checks passed. Preview is kinematic; physical preparation requires a confirmed starting alignment.'
            if plan.get('kind') == 'dengo_lab_mission' else
            'Route checked against static proxy geometry. Preview or run in simulation; physical execution stays disconnected.')
        self._update_actions()

        self._voice('planning_ready',context='planning',
                    run_id=getattr(self,'_voice_planning_id','') or str(plan.get('plan_hash') or ''))

    def _start_run(self, preview):
        if self.busy or not self.pose or not self.plan:
            return
        if getattr(self, 'execution', None) and self.execution.active:
            self.panel.set_error('Physical task active. Stop it before starting a simulated preview.')
            return
        if hasattr(self, 'execution'):
            self.execution.physical_display = False
        if self.plan.get('kind') == 'dengo_lab_mission':
            from facility_execution_preview import LabExecutionRun as Run, save_plan
        elif self.plan.get('kind') == 'dengo_patrol_mission':
            from animalroom_patrol import PatrolRun as Run, save_plan
        else:
            from animalroom_mission import InspectionRun as Run, save_plan
        self.stop()
        reference = self.execution_frame or self.pose.frame()
        actual = reference['base_pose']['xyz'][:2]
        q = reference['base_pose']['quaternion_wxyz']
        actual_yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
        heading_error = abs(math.remainder(actual_yaw-self.plan['start_pose_xyyaw'][2], 2*math.pi))
        if not preview and (math.dist(actual, self.plan['start_pose_xyyaw'][:2]) > .005 or heading_error > .005):
            self.panel.set_error('Simulation moved since planning. Reset to the lab starting marker and rebuild the workflow.'
                if self.plan.get('kind') == 'dengo_lab_mission' else
                'Simulation moved since planning. Plan this cage again from its current map pose.')
            self.plan = None
            self._update_actions()
            return
        result_dir = None
        if not preview:
            result_dir = self.result_dir/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+self.scenario)
            result_dir.mkdir(parents=True, exist_ok=False)
            save_plan(result_dir/'plan.json', self.plan)
        self.run = Run(self.plan, initial_joints=reference['joints'], result_dir=result_dir)
        self._voice_run_id = 'simulation-'+str(time.monotonic_ns())
        self._voice_run_state = self.run.status().get('state')
        self._set_obstacles(getattr(self.run, 'obstacles', self.plan.get('dynamic_obstacles', [])))
        self._active_route_revision = None
        self.previewing = preview
        self.capture_saved = False
        self.display_error = None
        self.travelled_m = 0.
        self.previous_xy = self.run.frame()['base_pose']['xyz'][:2]
        self.sim_images = {}
        self._apply_sim_frame(self.run.frame(), self.run.elapsed_s, self.run.door_fractions)
        self.panel.set_status(self.run.status())
        self.reset_camera()
        self.presentation_frame = self.run.frame()
        self.presentation_status = self.run.status()
        if hasattr(self, 'agent_assist'):
            self.agent_assist.run_started(self.run, self.plan, preview)
        self._voice('preview_started' if preview else 'sim_started')
        self._update_actions()

    def preview(self):
        self._start_run(True)

    def start(self):
        self._start_run(False)

    def toggle_pause(self):
        if self.run:
            if self.run.status().get('state') in ('paused', 'blocked'):
                self.display_error = None
                self.panel.error_label.hide()
                self.run.resume()
            else:
                self.run.pause()
            self.panel.set_status(self.run.status())
            self.presentation_status = self.run.status()
            self._update_actions()

    def pause_on_error(self, message):
        """Latch a local display failure; no background simulated completion."""
        self.display_error = 'Simulation paused: '+str(message)
        if self.run:
            try:
                self.run.pause()
            except (OSError, ValueError) as exc:
                # InspectionRun pauses before persisting its checkpoint.
                self.display_error += ' · checkpoint: '+str(exc)
        self.panel.set_error(self.display_error)
        if self.run:
            self.panel.set_status(self.run.status())
            self.presentation_status = self.run.status()
        if hasattr(self, 'agent_assist'):
            self.agent_assist.run_failed(message)
        self._update_actions()

    def stop(self):
        if getattr(self, 'execution', None) and self.execution.active:
            self.execution.stop()
        if self.run:
            self.run.stop()
            self.panel.set_status(self.run.status())
            self.presentation_status = self.run.status()
        if hasattr(self, 'agent_assist'):
            self.agent_assist.run_stopped()
        self._update_actions()

    def reset(self):
        if getattr(self, 'execution', None) and self.execution.active:
            self.panel.set_error('Stop the physical task before resetting the simulation.')
            return
        if self.busy or not self.pose:
            return
        self.stop()
        self.display_error = None
        self.plan = None
        self.run = None
        self.execution_frame = copy.deepcopy(self.initial_frame)
        self.travelled_m = 0.
        self.previous_xy = None
        self.sim_images = {}
        self._set_obstacles([])
        self.validation_report = None
        self._apply_sim_frame(self.execution_frame, 0.,
                              {door['id']: 0. for door in self.pose.scene.get('doors', [])})
        self.execution_doors = dict(self.pose.door_fractions)
        self.panel.set_plan({})
        self.panel.set_status({'state': 'idle', 'stage': 'Reset to scenario spawn'})
        self.map.set_route([])
        self.reset_camera()
        self.presentation_frame = self.execution_frame
        self.presentation_status = {'state': 'idle', 'stage': 'Reset to scenario spawn'}
        self._update_actions()

    def reset_camera(self):
        if not self.pose:
            return
        base = self.pose.frame()['base_pose']['xyz']
        cam = self.window.camera
        q = self.pose.frame()['base_pose']['quaternion_wxyz']
        yaw = math.degrees(math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3])))
        cam.lookat[:] = [base[0], base[1], .95]
        cam.distance = 3.3
        cam.azimuth = yaw+195.
        cam.elevation = -22.
        from animalroom_scene import choose_follow_camera
        self.camera_framing = choose_follow_camera(self.pose, cam)
        self.window.follow.setChecked(True)
        self.window.facility_view.setCurrentIndex(0)
        self.last_render = 0.

    def camera_mode_changed(self):
        if not self.pose:
            return
        mode = self.window.facility_view.currentData()
        if mode == 'overview':
            x0, y0, x1, y1 = self.pose.scene['bounds']
            cam = self.window.camera
            cam.lookat[:] = [(x0+x1)/2., (y0+y1)/2., 0.]
            cam.distance = max(x1-x0, y1-y0)*1.3
            cam.azimuth, cam.elevation = 90., -75.
            self.window.follow.setChecked(False)
        elif mode == 'auto':
            self.reset_camera()
        self.last_render = 0.

    def _apply_sim_frame(self, frame, environment_time, door_fractions):
        # One forward-kinematics update per rendered frame for large facilities.
        batch = getattr(self.pose, 'apply_scene_frame', None)
        if batch is not None:
            batch(frame, environment_time, door_fractions)
        else:
            # Lightweight fixtures and older scene adapters remain supported.
            self.pose.apply(frame)
            for name, fraction in door_fractions.items():
                if abs(self.pose.door_fractions.get(name, -1.)-fraction)>1e-8:
                    self.pose.set_door_fraction(name, fraction)
            self.pose.set_environment_time(environment_time)

    def tick(self, dt, now):
        self.refresh_measurements(now)
        if hasattr(self, 'execution'):
            self.execution.tick(now)
        if not self.pose or self.renderer is None or self.display_error is not None or self.busy:
            return
        w = self.window
        physical = bool(getattr(self, 'execution', None) and self.execution.physical_display)
        measured_frame = self.execution.measured_frame() if physical else None
        if physical:
            frame = measured_frame or self.pose.frame()
            if measured_frame is not None:
                xy = frame['base_pose']['xyz'][:2]
                if self.previous_xy is not None:
                    self.travelled_m += math.dist(self.previous_xy, xy)
                self.previous_xy = list(xy)
                self.execution_frame = copy.deepcopy(frame)
        elif self.run:
            with self.timings.measure('mission_advance'):
                frame = self.run.advance(dt)
            xy = frame['base_pose']['xyz'][:2]
            if self.previous_xy is not None:
                self.travelled_m += math.dist(self.previous_xy, xy)
            self.previous_xy = list(xy)
            if not self.previewing:
                self.execution_frame = copy.deepcopy(frame)
                self.execution_doors = dict(self.run.door_fractions)
        else:
            frame = self.pose.frame()
        status = (self.execution.display_status() if physical else
                  self.run.status() if self.run else {'state': 'idle', 'stage':
                  'Build a laboratory workflow' if self.scenario == 'lab' else 'Select a cage and plan'})
        if physical and measured_frame is None:
            status = dict(status, stage='Measured feedback unavailable', stale=True)
        self.presentation_frame, self.presentation_status = frame, status
        # Idle scenes do not need to re-upload/render millions of CAD triangles.
        # A slow frame lowers the target rate instead of saturating the GUI loop.
        moving = status.get('state') in ('running','recovering_obstacle') or bool(physical and self.execution.active)
        render_due = (self.last_render == 0. or
                      now-self.last_render >= (self.render_interval if moving else 1.))
        render_due = render_due and not w.isMinimized() and not getattr(w, 'welfare_display_active', False)
        pending = list(getattr(self.run, 'capture_pending', [])) if self.run else []
        capture_due = (self.run is not None and not pending and not hasattr(self.run, 'capture_pending')
                       and not self.previewing and not self.capture_saved and
                       status.get('state') == 'completed')
        if physical and measured_frame is not None and render_due:
            with self.timings.measure('kinematics'):
                self._apply_sim_frame(frame, 0., self.execution_doors)
        elif self.run and (render_due or capture_due):
            with self.timings.measure('kinematics'):
                self._apply_sim_frame(frame, self.run.elapsed_s, self.run.door_fractions)
        xyz = frame['base_pose']['xyz'];q = frame['base_pose']['quaternion_wxyz']
        yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
        self.map.set_pose([xyz[0], xyz[1], yaw])
        if w.follow.isChecked():
            w.camera.lookat[:] = [xyz[0], xyz[1], .95]
        if render_due:
            render_start = time.perf_counter()
            view = w.facility_view.currentData()
            observing = status.get('stage')=='observe'
            camera = ('robot/dengo_left_estimated' if self.camera_preview_enabled and
                      (view=='camera' or view=='auto' and observing) else w.camera)
            self.renderer.update_scene(self.pose.data, camera=camera, scene_option=w.option)
            self._draw_obstacles()
            pixels = self.renderer.render()
            image = QImage(pixels.data, pixels.shape[1], pixels.shape[0], pixels.strides[0], QImage.Format.Format_RGB888).copy()
            self.last_image = image
            if w.display_active:
                w.robot_display.set_facility_image(image)
            else:
                w.viewport.show_image(image)
            self.last_render = now
            cost = time.perf_counter()-render_start
            self.timings.add('render_and_present', cost)
            self.render_cost = .8*self.render_cost+.2*cost if self.render_cost else cost
            self.render_interval = max(1./15., min(.25, self.render_cost*1.4))
        if capture_due:
            self._capture_observation()
        for entry in pending:
            if not self.previewing and entry.get('result_path'):
                self._apply_sim_frame(entry['frame'], entry['elapsed_s'],
                                      entry.get('door_fractions', self.run.door_fractions))
                self._capture_observation(entry)
                self._apply_sim_frame(frame, self.run.elapsed_s, self.run.door_fractions)
            self.run.acknowledge_capture(entry['id'])
        if now-self.last_status >= .2:
            self.panel.set_status(status)
            self._update_actions(status)
            if hasattr(self, 'agent_assist'):
                self.agent_assist.observe(status)
            self.map.set_progress(status)
            self.modalities.set_simulation(status, frame, self.travelled_m, self.sim_images)
            if hasattr(self.run, 'obstacles'):
                self._set_obstacles(self.run.obstacles)
            active_route = status.get('waypoints_xy_m')
            route_revision = (status.get('current_index'), status.get('replan_count'))
            if active_route and route_revision != getattr(self, '_active_route_revision', None):
                self._active_route_revision = route_revision
                if len(active_route) > 1:
                    self.map.set_route(active_route)
                target_id = status.get('current_target_id')
                targets = self.pose.scene.get('inspection_targets', []) + self.pose.scene.get('task_targets', [])
                target = next((t for t in targets if t['id'] == target_id), None)
                self.map.set_target(target['approach'][:2] if target else None)
                noun = 'checkpoints' if self.scenario == 'lab' else 'cages'
                title = 'Laboratory' if self.scenario == 'lab' else 'Facility'
                self.window.plan_title.setText(title+' · '+str(target_id) if target_id else
                    f"{title} · {status.get('completed_count', 0)}/{status.get('total_targets', 0)} {noun} complete")
            for key, value in (('x', xyz[0]), ('y', xyz[1]), ('yaw', math.degrees(yaw))):
                w.metrics[key].setText(f'{value:.2f}')
            w.metrics['path'].setText(f'{self.travelled_m:.2f}')
            w.sim_metric.setText(('MEASURED odometry → laboratory map\nManual start alignment · drift remains' if physical else
                                 'SIMULATED map pose · '+self.scenario+'\nFixed camera proxy · no real localization'))
            caption = status.get('state') if status.get('state') in ('completed','paused','stopped') else status.get('stage','idle')
            w.progress_label.setText(f"{status.get('elapsed_s', 0.):.1f}s · {caption}")
            w.progress.setValue(int(1000*float(status.get('progress', 0.))))
            w.statusBar().showMessage(('DENGO / Laboratory physical task · measured feedback' if physical else
                'DENGO / Facility simulation · '+('preview' if self.previewing else 'local run')+' · robot commands disconnected'))
            if w.display_active:
                self.refresh_presentation(include_image=False)
            self.last_status = now

    def _capture_observation(self, entry=None):
        """Save synthetic RGB/depth only, never read a real camera/device."""
        self.capture_saved = True
        path = entry['result_path'] if entry else self.run.result_path
        if path is None:
            return
        info = {'source': 'simulation', 'camera_calibrated': False,
                'simulated_time_s': entry['elapsed_s'] if entry else self.run.elapsed_s,
                'thermal_available': False, 'visibility_or_animal_health_verified': False}
        try:
            import numpy as np
            camera = self.pose.camera_info()
            name = camera.get('name', 'robot/dengo_left_estimated')
            self.renderer.update_scene(self.pose.data, camera=name, scene_option=self.window.option)
            self._draw_obstacles()
            pixels = self.renderer.render()
            image = QImage(pixels.data,pixels.shape[1],pixels.shape[0],pixels.strides[0],QImage.Format.Format_RGB888).copy()
            rgb = Path(path).parent/'simulated_rgb.png'
            if not image.save(str(rgb)):
                raise OSError('Cannot save simulated RGB image')
            self.renderer.enable_depth_rendering()
            try:
                self.renderer.update_scene(self.pose.data, camera=name, scene_option=self.window.option)
                self._draw_obstacles()
                depth = self.renderer.render().copy()
            finally:
                self.renderer.disable_depth_rendering()
            depth_path = Path(path).parent/'simulated_depth_m.npy'
            np.save(depth_path, depth.astype(np.float32), allow_pickle=False)
            scaled = np.clip((np.nan_to_num(depth, nan=8., posinf=8.)-.3)/7.7, 0., 1.)
            # Sequential blue-to-light-gray display palette; metric depth above
            # stays unchanged. Avoid a green midpoint in the UI visualization.
            color = np.stack((40+190*scaled, 70+160*scaled, 120+120*scaled), axis=-1).astype(np.uint8)
            depth_image = QImage(color.data,color.shape[1],color.shape[0],color.strides[0],QImage.Format.Format_RGB888).copy()
            capture_meta = {'captured_sim_s': info['simulated_time_s'],
                            'target_id': entry['target_id'] if entry else self._first_target(self.plan)['id']}
            self.sim_images = {'rgb': dict(capture_meta, image=image),
                               'depth': dict(capture_meta, image=depth_image)}
            info.update(camera_name=name, rgb_path=str(rgb), depth_path=str(depth_path),
                        depth_unit='m', depth_source='ideal_MuJoCo_geometry', available=True)
        except Exception as exc:
            self.sim_images = {}
            info.update(available=False,error=str(exc))
        result = json.loads(Path(path).read_text())
        result['synthetic_capture'] = info
        result['image_capture_available'] = info.get('available') is True
        temporary = Path(path).with_suffix('.json.tmp')
        temporary.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
        temporary.replace(path)

    def report(self):
        return {'scenario': self.scenario, 'active': self.active, 'source': 'measured' if getattr(self, 'execution', None) and self.execution.physical_display else 'simulation',
                'physical_execution_available': False, 'plan': self.plan,
                'execution_environment': self.execution.report() if hasattr(self, 'execution') else None,
                'display_error': self.display_error,
                'performance': self.timings.report(),
                'measured_stream': self.measurement_stream.report(),
                'measured_images_presented': dict(self.measurement_presented),
                'render_target_hz': 1./self.render_interval,
                'camera_framing': getattr(self, 'camera_framing', None),
                'camera_preview_enabled': self.camera_preview_enabled,
                'status': self.run.status() if self.run else None}

    def refresh_measurements(self, now):
        # Collection is independent of render/Qt scheduling, and the timer only
        # consumes the newest complete result. It cannot build a frame backlog.
        if self.closing:
            return
        data_visible = self.modalities.isVisible()
        strip_visible = self._measured_strip_visible()
        if not (data_visible or strip_visible or self.active and hasattr(self, 'execution_assist')):
            return
        sequence, result = self.measurement_stream.latest()
        if result is not None and sequence != self.measurement_sequence:
            self.measurement_sequence = sequence
            self._accept_measurements(result)
            self.last_measurement_display = now
            return
        # A slow reader must not freeze the previous frame's Fresh badge. Age
        # the cached source timestamps locally, even while its worker is busy.
        if now-self.last_measurement_display >= .2:
            if data_visible:
                self.modalities.set_measured(self.measured_snapshot, self.measured_images,
                                             time.monotonic_ns())
            if strip_visible:
                self._forward_measured_strip()
            self.last_measurement_display = now

    def close(self):
        self.closing = True
        self.measurement_timer.stop()
        if hasattr(self, 'execution'):
            self.execution.close()
        self.measurement_stream.close()
        if hasattr(self, 'agent_assist'):
            self.agent_assist.close()
        self.stop()
        if self.job and self.job.isRunning():
            self.job.wait()
        self._release_scene()
