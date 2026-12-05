#!/usr/bin/env python3
"""Offline Dengo patrol/UI integration with fake rendering and physical client.

Uses actual dashboard/workspace/patrol code, but no native MuJoCo model,
OpenGL window, device, control directory or service. All mission/report/image
artifacts live in TemporaryDirectory. The physical client is a strict spy.
"""
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import traceback
from types import SimpleNamespace as NS
from unittest.mock import patch

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

import numpy as np
from PySide6.QtCore import QByteArray, QBuffer, QIODevice
from PySide6.QtGui import QImage, QColor
from PySide6.QtWidgets import QApplication

from facility_dashboard_ui_check import (Camera, Option, Renderer, Pose,
                                         FacilityPose, Buffer, SpyClient)
from twin_dashboard import run_dashboard


class DepthRenderer(Renderer):
    """Synthetic fixture pixels only; no native render context or sensor."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.depth_enabled = False
        self.depth = np.full(self.image.shape[:2], 1.25, dtype=np.float32)
        self.depth_render_count = 0

    def enable_depth_rendering(self):
        self.depth_enabled = True

    def disable_depth_rendering(self):
        self.depth_enabled = False

    def render(self):
        assert not self.closed
        if self.depth_enabled:
            self.depth_render_count += 1
            return self.depth
        return self.image


class PatrolPose(FacilityPose):
    def __init__(self, name):
        super().__init__(name)
        self.mj = NS(MjvCamera=Camera, MjvOption=Option, Renderer=DepthRenderer)
        self.obstacles = []

    def camera_info(self):
        return {'name': 'fixture-camera', 'calibrated': False, 'source': 'simulation'}

    def set_obstacles(self, obstacles):
        self.obstacles = copy.deepcopy(obstacles)


def main():
    app = QApplication.instance() or QApplication([])
    errors, results, reports = [], {}, []
    spy = SpyClient()
    studio = Pose()
    original_open = Path.open

    def guard_open(path, mode='r', *args, **kwargs):
        if any(character in mode for character in 'wax+'):
            actual = Path(path).resolve()
            if actual.parts[:2] in (('/', 'run'), ('/', 'dev'), ('/', 'proc'), ('/', 'sys')):
                raise AssertionError('Unexpected protected write: '+str(actual))
        return original_open(path, mode, *args, **kwargs)

    def no_real_client(*args, **kwargs):
        raise AssertionError('The offline check must not instantiate the physical client')

    def wait_until(predicate, message, timeout=30.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            app.processEvents()
            if predicate():
                return
            time.sleep(.005)
        raise AssertionError(message)

    encoded = QByteArray()
    stream = QBuffer(encoded)
    stream.open(QIODevice.OpenModeFlag.WriteOnly)
    supplied_image = QImage(24, 16, QImage.Format.Format_RGB888)
    supplied_image.fill(QColor('#446C50'))
    assert supplied_image.save(stream, 'PNG')
    stream.close()
    image_bytes = bytes(encoded)

    with tempfile.TemporaryDirectory(prefix='dengo-patrol-ui-') as temporary:
        directory = Path(temporary)
        mapping = directory/'mapping.json'
        mapping.write_text('{}')
        digest = hashlib.sha256(json.dumps({}, sort_keys=True, allow_nan=False).encode()).hexdigest()
        stale_measurements = [False]

        def snapshot(*args):
            now = time.monotonic_ns()
            stamp = now-(2_000_000_000 if stale_measurements[0] else 20_000_000)
            def record(data):
                return {'valid': True, 'fresh': True, 'source_stamp_ns': stamp, 'data': data}
            modalities = {'zed': record({}), 'zed_depth': record({}),
                          'thermal': record({'temperature': {'available': False}}),
                          'wheel_odometry': record({'x_m': 2., 'y_m': 3., 'yaw_rad': .1, 'path_m': 4.}),
                          'zed_imu': dict(record({'yaw_rad': .1, 'vertical_wz_rad_s': 0., 'bias_ready': True}), yaw_valid=True),
                          'distance': dict(record({}), channels={key: {'valid': True, 'source_stamp_ns': stamp,
                              'distance_m': 1.5, 'direction_verified': True} for key in ('front', 'right', 'rear', 'left')})}
            return dict(schema_version=1, kind='digital_twin_snapshot', captured_monotonic_ns=now,
                        boot_id='offline-test', modalities=modalities, joint_positions_rad_m={}, mapping_sha256=digest,
                        image_refs={key: {'valid': True, 'source_stamp_ns': stamp, 'sha256': key+'-fixture'}
                                    for key in ('left', 'depth', 'thermal')},
                        base_pose={'valid': True, 'source_stamp_ns': stamp, 'xyz': [2., 3., 0.], 'yaw_rad': .1,
                                   'quaternion_wxyz': [math.cos(.05), 0., 0., math.sin(.05)],
                                   'identity': {'boot_id': 'offline-test', 'session_id': 'fake-odom', 'calibration_id': 'fixture'}})

        def inspect(window):
            try:
                w, f = window, window.facility
                w.resize(1024, 600)
                f.panel.scene_combo.setCurrentIndex(f.panel.scene_combo.findData('dog'))
                assert f.active and f.busy
                spy.forbid_commands = True
                before = len(spy.calls)
                wait_until(lambda: f.pose is not None and not f.busy, 'Facility did not load')
                assert w.tabs.tabText(4) == 'Data'
                assert not w.trial_execute_button.isEnabled()
                studio_frames = len(studio.applied)

                room = f.panel.room_combo.currentData()
                targets = [target['id'] for target in f.pose.scene['inspection_targets']
                           if target.get('room_id') == room and 'U' in target.get('compartment_id', '').split('-')][:3]
                assert len(targets) == 3
                f.panel.queue_header.click()
                for target in targets:
                    f.panel.target_combo.setCurrentIndex(f.panel.target_combo.findData(target))
                    f.panel.add_cage_button.click()
                assert f.panel.queued_target_ids() == targets
                f.panel.plan_patrol_button.click()
                wait_until(lambda: f.plan is not None and not f.busy, 'Patrol planning did not complete')
                assert f.plan['kind'] == 'dengo_patrol_mission'
                assert f.plan['requested_target_ids'] == targets
                ordered_targets = list(f.plan['target_ids'])
                assert set(ordered_targets) == set(targets)
                assert f.plan['hardware_execution_eligible'] is False
                assert f.panel.run_button.isEnabled()
                assert len(f.map._route) > 1

                # Same XY with a changed yaw is still a different starting pose.
                # Reject the saved route instead of teleporting the simulation.
                original_plan = copy.deepcopy(f.plan)
                original_frame = copy.deepcopy(f.execution_frame)
                rotated = copy.deepcopy(original_frame)
                changed_yaw = f.plan['start_pose_xyyaw'][2]+.2
                rotated['base_pose']['quaternion_wxyz'] = [math.cos(changed_yaw/2), 0., 0., math.sin(changed_yaw/2)]
                f.execution_frame = copy.deepcopy(rotated)
                f.pose.apply(rotated)
                f.panel.run_button.click()
                assert f.run is None and f.plan is None
                assert f.pose.frame() == rotated, 'Rejected start must not change the simulated pose'
                assert 'moved since planning' in f.panel.error_label.text()
                assert not list((directory/'results').rglob('result.json'))
                f.execution_frame = original_frame
                f.pose.apply(original_frame)
                f._planned(original_plan)
                results['yaw_only_start_mismatch_rejected_without_jump'] = True

                # Shared controls route to the simulated patrol, not the robot.
                w.prepare_current_plan()
                assert f.previewing and f.run.result_path is None
                f.tick(.1, time.monotonic()+1.)
                w.stop_current_plan()
                assert f.run.status()['state'] == 'stopped'
                assert not list((directory/'results').rglob('result.json'))
                f.panel.run_button.click()
                assert f.run is not None and not f.previewing
                f.tick(.1, time.monotonic()+2.)
                f.panel.pause_button.click()
                assert f.run.status()['state'] == 'paused'
                paused_elapsed = f.run.elapsed_s
                f.tick(.1, time.monotonic()+3.)
                assert f.run.elapsed_s == paused_elapsed

                # Native dialogs are stubbed, while the actual button paths and
                # JSON save/load/restore code execute inside this temp directory.
                mission_file = directory/'saved_mission.json'
                with patch('animalroom_workspace_tools.QFileDialog.getSaveFileName', return_value=(str(mission_file), 'JSON (*.json)')):
                    f.panel.save_mission_button.click()
                assert mission_file.exists()
                checkpoint_file = f.run.run_dir/'paused-checkpoint.json'
                checkpoint_file.write_bytes((f.run.run_dir/'checkpoint.json').read_bytes())
                w.stop_current_plan()
                with patch('animalroom_workspace_tools.QFileDialog.getOpenFileName', return_value=(str(mission_file), 'JSON (*.json)')):
                    f.panel.load_mission_button.click()
                wait_until(lambda: not f.busy and f.run is None, 'Saved mission did not load')
                assert f.plan['target_ids'] == ordered_targets
                assert f.panel.queued_target_ids() == ordered_targets
                with patch('animalroom_workspace_tools.QFileDialog.getOpenFileName', return_value=(str(checkpoint_file), 'JSON (*.json)')):
                    f.panel.restore_mission_button.click()
                wait_until(lambda: not f.busy and f.run is not None, 'Checkpoint did not restore')
                assert f.run.status()['state'] == 'paused'
                assert f.run.elapsed_s == paused_elapsed
                f.tick(.1, time.monotonic()+4.)
                assert f.run.elapsed_s == paused_elapsed
                f.panel.pause_button.click()
                assert f.run.status()['state'] == 'running'

                # Dynamic obstacles affect the simulation overlay only.
                f.validation_report = {'fixture': 'prior geometry report'}
                f.panel.obstacle_button.click()
                assert len(f.obstacles) == len(f.map._obstacles) == 1
                assert f.pose.obstacles == f.obstacles
                assert f.validation_report is None
                f.validation_report = {'fixture': 'prior obstacle geometry report'}
                f.panel.clear_obstacles_button.click()
                assert not f.obstacles and not f.map._obstacles
                assert not f.pose.obstacles
                assert f.validation_report is None
                results['obstacles_sync_geometry_and_invalidate_report'] = True
                if f.run.status()['state'] in ('paused', 'blocked'):
                    f.panel.pause_button.click()
                assert f.run.status()['state'] == 'running'

                # Each cage is allowed to reach its capture boundary; the actual
                # workspace writes fake RGB/depth and acknowledges before moving on.
                simulated_now = time.monotonic()+5.
                deadline = int(math.ceil(f.plan['duration_s']/.1))+500
                for step in range(deadline):
                    if f.run.status()['state'] == 'completed':
                        break
                    f.run.advance(.1)
                    # Compress ordinary GUI redraws, but always pass each
                    # observation boundary through the actual workspace.
                    if step % 10 == 0 or f.run.capture_pending:
                        simulated_now += .2
                        f.tick(0., simulated_now)
                    assert f.run.status()['state'] != 'blocked', f.run.status()
                assert f.run.status()['state'] == 'completed', f.run.status()
                f.tick(0., simulated_now+1.)
                status = f.run.status()
                assert status['completed_count'] == 3
                assert set(status['completed_target_ids']) == set(targets)
                assert status['skipped_count'] == 0
                assert not f.run.capture_pending
                assert f.renderer.depth_render_count == 3
                capture_results = []
                for path in (directory/'results').rglob('result.json'):
                    item = json.loads(path.read_text())
                    if 'synthetic_capture' in item:
                        capture_results.append(item)
                        assert item['synthetic_capture']['source'] == 'simulation'
                        assert item['synthetic_capture']['available'] is True
                        assert item['synthetic_capture']['thermal_available'] is False
                        assert Path(item['synthetic_capture']['rgb_path']).is_file()
                        assert np.load(item['synthetic_capture']['depth_path'], allow_pickle=False).ndim == 2
                assert len(capture_results) == 3

                # The Data tab never conflates physical samples with map replay.
                w.tabs.setCurrentIndex(4)
                f._refresh_measurements()
                assert f.modalities.state['simulation']['source'] == 'simulation'
                assert all(f.modalities.state['simulation']['images'].values())
                assert all(capture['target_id'] in targets and capture['captured_sim_s'] is not None
                           for capture in f.modalities.state['simulation']['captures'].values())
                assert f.modalities.state['measured']['source'] == 'measured'
                assert all(f.modalities.state['measured']['images'].values())
                assert not f.modalities.state['measured']['temperature_valid']
                assert not f.modalities.state['measured']['facility_localization_verified']
                stale_measurements[0] = True
                f._refresh_measurements()
                assert not any(f.modalities.state['measured']['images'].values())
                assert len(studio.applied) == studio_frames

                review_file = directory/'transfer_without_registration.json'
                f.export_transfer(review_file)
                assert review_file.exists(), f.panel.error_label.text()
                review = json.loads(review_file.read_text())
                assert review['hardware_execution_eligible'] is False
                assert not any(call in ('heartbeat', 'prepare', 'execute', 'stop') for call in spy.calls[before:])

                results.update(three_cage_queue=True, local_preview_no_artifact=True,
                               saved_mission_loaded=True, checkpoint_restored_paused=True,
                               explicit_resume=True, obstacles_added_and_cleared=True,
                               per_cage_rgb_depth_captures=3, capture_acknowledgments_complete=True,
                               source_separation=True, stale_measured_images_cleared=True,
                               transfer_review_no_execution=True, facility_command_calls=[])
                f.panel.reset_button.click()
                assert f.run is None
                spy.forbid_commands = False
                f.panel.scene_combo.setCurrentIndex(f.panel.scene_combo.findData('studio'))
                assert not f.active
                assert all(w.tabs.isTabEnabled(i) for i in range(3))
                w.tick()
                assert 'heartbeat' in spy.calls[before:]
                results['studio_restored'] = True
            except Exception:
                errors.append(traceback.format_exc())
                results['failure_context'] = {'window_error': window.error,
                    'panel_error': window.facility.panel.error_label.text(),
                    'state': window.facility.run.status() if window.facility.run else None,
                    'spy_calls': spy.calls}
            finally:
                spy.forbid_commands = False
                window.close()

        args = NS(duration_s=120., mapping=mapping, telemetry_dir=directory,
                  rate_hz=10, plan=None, report=None, screenshot=None,
                  windowed=True, display_mode=False, scenario='studio')
        with patch.object(Path, 'open', guard_open), patch('twin_motion_client.MotionPlanClient', no_real_client):
            run_dashboard(args, studio, Buffer(), snapshot, time.monotonic(), helpers={
                'PlanPlayback': None, 'read_image_bytes': lambda *args: image_bytes,
                'report_state': lambda *args, **kwargs: {},
                'save_report': lambda path, report: reports.append(report),
                'motion_client': spy, 'facility_loader': PatrolPose,
                'facility_results': directory/'results', 'display_settings_path': directory/'display.ini',
                'display_control_dir': directory, 'route_library_dir': directory/'routes',
                'on_window_ready': inspect})
        assert reports, 'Dashboard close did not save a report'
    results['physical_execution_requested'] = False
    results['errors'] = errors
    Path('/tmp/dengo-facility-patrol-ui-result.json').write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results))
    assert not errors, errors


if __name__ == '__main__':
    main()
