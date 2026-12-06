"""Local Facility workspace actions: files, read-only telemetry and simulation.

No physical execution client, hardware bus, ROS publisher or service launcher.
"""
import copy
import json
import math
import time
from pathlib import Path

from PySide6.QtGui import QImage
from PySide6.QtWidgets import QFileDialog, QWidget, QVBoxLayout, QPushButton, QLabel


class WorkspaceTools:
    @staticmethod
    def _first_target(plan):
        return plan['legs'][0]['target'] if plan.get('legs') else plan['target']

    def _build_validation_controls(self):
        box = QWidget()
        layout = QVBoxLayout(box)
        layout.setContentsMargins(0, 0, 0, 0)
        self.validation_toggle = QPushButton('Geometry & real-room preparation')
        self.validation_toggle.setCheckable(True)
        layout.addWidget(self.validation_toggle)
        self.validation_body = QWidget()
        body = QVBoxLayout(self.validation_body)
        body.setContentsMargins(0, 0, 0, 0)
        self.validation_label = QLabel('No geometry report yet. Physical output stays disconnected.')
        self.validation_label.setWordWrap(True)
        body.addWidget(self.validation_label)
        for title, handler in (
            ('Check geometry & camera', self.check_geometry),
            ('Save registration input template', self.registration_template),
            ('Load map registration', self.load_registration),
            ('Load verified localization record', self.load_localization),
            ('Export transfer review — no execution', self.export_transfer)):
            button = QPushButton(title)
            button.clicked.connect(handler)
            body.addWidget(button)
        layout.addWidget(self.validation_body)
        self.validation_body.hide()
        self.validation_toggle.toggled.connect(self.validation_body.setVisible)
        self.panel.layout().addWidget(box)

    def _error(self, exc):
        self.panel.set_error(str(exc))
        if self.run and self.run.status().get('state') in ('running', 'paused', 'blocked'):
            self.panel.set_status(self.run.status())
        self._update_actions()

    def _current_start(self):
        frame = self.execution_frame or self.pose.frame()
        xyz, q = frame['base_pose']['xyz'], frame['base_pose']['quaternion_wxyz']
        yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
        return [xyz[0], xyz[1], yaw]

    def prepare_patrol(self, target_ids):
        if not self.pose or self.busy:
            return
        self.stop()
        self.plan = None
        self.panel.set_plan({})
        scenario, start = self.scenario, self._current_start()
        doors = dict(self.execution_doors)
        def create():
            from animalroom_patrol import plan_patrol
            return plan_patrol(scenario, list(target_ids), start_pose=start,
                               initial_door_fractions=doors)
        self._job(create, self._planned)

    def skip_current(self):
        if self.busy or self.run is None:
            return
        if not hasattr(self.run, 'skip_current'):
            self._error('Skip is available for a patrol queue. Add cages and plan a patrol.')
            return
        try:
            self.run.skip_current()
            self._sync_run_view()
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)

    def _sync_run_view(self):
        if self.run is None:
            return
        status = self.run.status()
        self.panel.set_status(status)
        self.map.set_progress(status)
        if status.get('waypoints_xy_m'):
            self.map.set_route(status['waypoints_xy_m'])
        self._set_obstacles(getattr(self.run, 'obstacles', []))
        self.presentation_status = status
        self.presentation_frame = self.run.frame()
        self._update_actions(status)

    def _set_obstacles(self, obstacles):
        if obstacles == self.obstacles:
            return
        self.validation_report = None
        self.validation_label.setText('Obstacle layout changed. Recheck the saved plan geometry before transfer review.')
        self.obstacles = copy.deepcopy(obstacles)
        self.map.set_obstacles(self.obstacles)
        self._update_actions()
        if self.pose is not None and hasattr(self.pose, 'set_obstacles'):
            self.pose.set_obstacles(self.obstacles)

    def add_obstacle(self, request):
        if self.busy or self.run is None or not hasattr(self.run, 'add_obstacle'):
            self._error('Start a patrol simulation to test an obstacle.')
            return
        try:
            frame = self.run.frame()
            xyz, q = frame['base_pose']['xyz'], frame['base_pose']['quaternion_wxyz']
            yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
            obstacle = {'id': 'ui-'+str(time.monotonic_ns()),
                        'x': xyz[0]+1.2*math.cos(yaw), 'y': xyz[1]+1.2*math.sin(yaw), 'radius_m': .18}
            if isinstance(request, dict) and request.get('kind') != 'ahead':
                obstacle.update({k:request[k] for k in ('x','y','radius_m') if k in request})
            self.run.add_obstacle(obstacle)
            self._sync_run_view()
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)

    def clear_obstacles(self):
        if self.busy:
            return
        if self.run is not None and hasattr(self.run, 'clear_obstacles'):
            self.run.clear_obstacles()
            self._sync_run_view()
        self._set_obstacles([])

    def save_mission(self, path=None):
        if self.busy or not self.plan:
            return
        if not path or isinstance(path, bool):
            path = QFileDialog.getSaveFileName(self.window, 'Save simulation mission',
                     str(self.result_dir/'mission.json'), 'JSON (*.json)')[0]
        if not path:
            return
        try:
            if self.plan.get('kind') == 'dengo_lab_mission':
                from facility_execution_preview import save_plan
            elif self.plan.get('kind') == 'dengo_patrol_mission':
                from animalroom_patrol import save_plan
            else:
                from animalroom_mission import save_plan
            save_plan(path, self.plan)
            self.window.notice.setText('Simulation mission saved: '+str(path))
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)

    def load_mission(self, path=None):
        if self.busy or not self.pose:
            return
        if not path or isinstance(path, bool):
            path = QFileDialog.getOpenFileName(self.window, 'Load simulation mission',
                     str(self.result_dir), 'JSON (*.json)')[0]
        if not path:
            return
        self.stop()
        def read():
            from animalroom_mission import _storage_path
            file = _storage_path(path)
            if file.stat().st_size > 16*1024*1024:
                raise ValueError('Mission file is too large')
            raw = json.loads(file.read_text())
            if raw.get('kind') == 'dengo_lab_mission':
                from facility_execution_preview import load_plan
            elif raw.get('kind') == 'dengo_patrol_mission':
                from animalroom_patrol import load_plan
            else:
                from animalroom_mission import load_plan
            plan = load_plan(file)
            if plan['scenario'] != self.scenario and plan.get('kind') != 'dengo_lab_mission':
                raise ValueError('Select the matching facility before loading this mission')
            return plan
        def ready(plan):
            self.sim_images = {}
            if plan.get('kind') == 'dengo_lab_mission':
                self.adopt_lab_plan(plan)
            else:
                self._planned(plan)
                self.panel.set_queue(plan.get('target_ids', [self._first_target(plan)['id']]))
        self._job(read, ready)

    def restore_mission(self, path=None):
        if self.busy or not self.pose:
            return
        if self.scenario == 'lab':
            self.panel.set_error('Load a saved laboratory mission to rehearse again. Physical task recovery uses its own checkpoint.')
            return
        if not path or isinstance(path, bool):
            path = QFileDialog.getOpenFileName(self.window, 'Restore patrol checkpoint — paused',
                     str(self.result_dir), 'JSON (*.json)')[0]
        if not path:
            return
        self.stop()
        def read():
            from animalroom_patrol import PatrolRun
            run = PatrolRun.restore(path)
            if run.plan['scenario'] != self.scenario:
                raise ValueError('Select the matching facility before restoring this patrol')
            return run
        def ready(run):
            self._planned(run.plan)
            self.run, self.previewing, self.display_error = run, False, None
            self.sim_images = {}
            self.panel.set_queue(run.plan['target_ids'])
            self.execution_frame = copy.deepcopy(run.frame())
            self.execution_doors = dict(run.door_fractions)
            self.previous_xy = run.frame()['base_pose']['xyz'][:2]
            self.travelled_m = run.status().get('distance_m', 0.)
            self._apply_sim_frame(run.frame(), run.elapsed_s, run.door_fractions)
            self._sync_run_view()
            self.reset_camera()
            self.window.notice.setText('Checkpoint restored in PAUSED state. Resume continues remaining cages only.')
        self._job(read, ready)

    def _refresh_measurements(self):
        """Synchronous compatibility hook for offline fixtures/explicit refresh."""
        if self.snapshot_reader is None:
            return
        self._accept_measurements(self._read_measurements(self.measured_images, self.measured_versions))

    def _measured_strip_visible(self):
        visible = getattr(self.window, 'measured_strip_visible', None)
        return bool(self.active and visible is not None and visible())

    def _forward_measured_strip(self):
        update = getattr(self.window, 'update_measured_strip', None)
        if update is not None and self._measured_strip_visible():
            update(self.measured_snapshot, self.measured_images)

    def _read_measurements(self, previous_images, previous_versions):
        """Worker-safe read/decode. QPixmap/widget work stays on the GUI thread."""
        from twin_measurement_stream import read_measurements
        return read_measurements(self.snapshot_reader, self.image_reader, self.telemetry_dir,
                                 previous_images, previous_versions,
                                 images_enabled=getattr(self,'camera_preview_enabled',True))

    def _accept_measurements(self, result):
        snapshot, decoded, versions, elapsed = result
        if not getattr(self,'camera_preview_enabled',True):
            decoded,versions = {},{}
        presented = getattr(self, 'measurement_presented', None)
        if presented is not None:
            for key, digest in versions.items():
                if digest != self.measured_versions.get(key):
                    presented[key] = presented.get(key, 0)+1
        self.measured_snapshot = snapshot
        self.measured_images, self.measured_versions = decoded, versions
        self.timings.add('telemetry_read_decode', elapsed)
        if self.modalities.isVisible():
            self.modalities.set_measured(snapshot, decoded, time.monotonic_ns())
        self._forward_measured_strip()

    def _draw_obstacles(self):
        if not self.obstacles or not hasattr(self.renderer, 'scene'):
            return
        import numpy as np
        scene, mj = self.renderer.scene, self.pose.mj
        for obstacle in self.obstacles:
            if scene.ngeom >= scene.maxgeom:
                break
            mj.mjv_initGeom(scene.geoms[scene.ngeom], mj.mjtGeom.mjGEOM_CYLINDER,
                           np.array([obstacle['radius_m'], .6, 0.]),
                           np.array([obstacle['x'], obstacle['y'], .6]),
                           np.eye(3).reshape(-1), np.array([.95,.22,.10,.85], dtype=np.float32))
            scene.ngeom += 1

    def check_geometry(self):
        if self.busy or not self.pose or not self.plan:
            return
        if self.run:
            self.run.pause()
        pose, plan = self.pose, copy.deepcopy(self.plan)
        def inspect():
            from animalroom_validation import validate_plan
            return validate_plan(pose, plan, max_samples=100)
        def ready(report):
            self.validation_report = report
            blockers, warnings = report.get('blockers', []), report.get('warnings', [])
            self.validation_label.setText(('Saved-plan geometry checks passed' if report.get('passed') else 'Saved-plan geometry review needed')+
                f' · {len(blockers)} issues · {len(warnings)} advisories. Dynamics and real calibration remain unverified.')
            from animalroom_mission import _write_json
            path = self.result_dir/'validation'/((self.plan or plan)['plan_hash']+'.json')
            _write_json(path, report)
            self.validation_label.setToolTip(json.dumps(report,indent=2))
            self.window.notice.setText('Geometry report saved. Review findings under Geometry & real-room preparation.')
        self._job(inspect, ready)

    def registration_template(self, path=None):
        if not path or isinstance(path, bool):
            path = QFileDialog.getSaveFileName(self.window, 'Save measured map-registration template',
                   str(self.result_dir/'registration_input.json'), 'JSON (*.json)')[0]
        if not path:
            return
        from animalroom_registration import registration_template
        from animalroom_mission import _write_json
        try:
            _write_json(path, registration_template(self.scenario))
            self.window.notice.setText('Fill the template with surveyed points; no robot movement is required by this export.')
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)

    def load_registration(self, path=None):
        if not path or isinstance(path, bool):
            path = QFileDialog.getOpenFileName(self.window, 'Load measured map registration',
                     str(self.result_dir), 'JSON (*.json)')[0]
        if not path:
            return
        try:
            from animalroom_registration import load_registration
            self.registration = load_registration(path)
            self.validation_label.setText('Registration loaded for review. Export does not execute a robot task.')
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)

    def export_transfer(self, path=None):
        if not self.plan:
            self._error('Plan a mission before exporting a transfer review.')
            return
        if not path or isinstance(path, bool):
            path = QFileDialog.getSaveFileName(self.window, 'Export real-room transfer review — no execution',
                     str(self.result_dir/'transfer_review.json'), 'JSON (*.json)')[0]
        if not path:
            return
        try:
            from animalroom_registration import export_mission_proposals
            result = export_mission_proposals(self.plan, self.registration,
                                             self.localization_record or self._localization_review(),
                                             path, validation_report=self.validation_report)
            self.validation_label.setText('Transfer review saved. No commands submitted; inspect requirements in the JSON.')
            self.validation_label.setToolTip(json.dumps(result,indent=2))
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)

    def load_localization(self, path=None):
        if not path or isinstance(path, bool):
            path = QFileDialog.getOpenFileName(self.window, 'Load verified facility localization',
                     str(self.result_dir), 'JSON (*.json)')[0]
        if not path:
            return
        try:
            from animalroom_registration import load_localization
            self.localization_record = load_localization(path)
            self.validation_label.setText('Localization record loaded. Freshness and identity are checked when exporting.')
        except (OSError, ValueError, TypeError) as exc:
            self._error(exc)

    def _localization_review(self):
        """Expose current local odometry without claiming surveyed localization."""
        base = self.measured_snapshot.get('base_pose', {})
        xyz, yaw, stamp = base.get('xyz'), base.get('yaw_rad'), base.get('source_stamp_ns')
        if (base.get('valid') is not True or not isinstance(xyz, list) or len(xyz) < 2
                or not isinstance(yaw, (int, float)) or not isinstance(stamp, (int, float))):
            return None
        age = (time.monotonic_ns()-stamp)/1e9
        return {'pose_xyyaw': [xyz[0], xyz[1], yaw],
                'odometry_identity': copy.deepcopy(base.get('identity', {})),
                'captured_unix_s': time.time()-age,
                'source_values_verified': False,
                'source': 'read_only_local_odometry',
                'note': 'Local wheel/IMU estimate; real facility localization has not been verified'}
