#!/usr/bin/env python3
"""Exercise actual Dengo facility UI with fake rendering and physical client.

Run with the existing .venv-whole-robot Python. All writes use temporary paths;
no real model, OpenGL context, services, devices or motion IPC are accessed.
The planner and deterministic mission replay are the production offline code.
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
from PySide6.QtCore import QPoint, QRect
from PySide6.QtWidgets import (QApplication, QPushButton, QLabel, QComboBox,
                               QProgressBar, QListWidget)

from animalroom_mission import plan_inspection
from twin_dashboard import run_dashboard


class Camera:
    def __init__(self):
        self.lookat = np.zeros(3)


class Option:
    def __init__(self):
        self.geomgroup = [1]*6


class Renderer:
    def __init__(self, *args, **kwargs):
        self.image = np.zeros((kwargs.get('height', 600), kwargs.get('width', 960), 3), dtype=np.uint8)
        self.image[:] = [254, 247, 233]
        self.closed = False

    def update_scene(self, *args, **kwargs):
        assert not self.closed

    def render(self):
        assert not self.closed
        return self.image

    def close(self):
        self.closed = True


class Pose:
    def __init__(self):
        self.mj = NS(MjvCamera=Camera, MjvOption=Option, Renderer=Renderer)
        self.model = NS(vis=NS(global_=NS(), quality=NS()), ngeom=1)
        self.data = None
        self.joints = {'joint': 0}
        self.applied = []

    def apply(self, frame):
        self.applied.append(copy.deepcopy(frame))
        return []


class FacilityPose(Pose):
    def __init__(self, name):
        super().__init__()
        file = 'assets/dogroom/scene.json' if name == 'dog' else 'assets/scene.json'
        self.scene = json.loads((ROOT/'external/innostar-animalroom-sim'/file).read_text())
        self.spawn = self.scene['robot_spawn']
        self.model.ngeom = 100
        self.doors = {d['id']: 0. for d in self.scene['doors']}
        self.door_fractions = self.doors
        self.environment_time = 0.
        x, y, yaw = self.spawn
        self._frame = {'joints': {}, 'base_pose': {'xyz': [x, y, 0.],
                       'quaternion_wxyz': [math.cos(yaw/2), 0., 0., math.sin(yaw/2)]}}

    def frame(self):
        return copy.deepcopy(self._frame)

    def apply(self, frame):
        super().apply(frame)
        self._frame = copy.deepcopy(frame)
        return []

    def set_door_fraction(self, name, fraction):
        assert name in self.doors
        assert 0 <= fraction <= 1
        self.doors[name] = fraction

    def set_environment_time(self, value):
        self.environment_time = value


class Buffer:
    def frame(self):
        return {'joints': {'joint': 0.}, 'base_pose': {'xyz': [0., 0., 0.],
                'quaternion_wxyz': [1., 0., 0., 0.]}}

    def update(self, snapshot):
        return {}


class SpyClient:
    """In-memory stand-in. A command while forbidden fails the check."""
    def __init__(self):
        self.submitted = []
        self.calls = []
        self.last_error = None
        self.inputs = {'active': False, 'awaiting_terminal': False}
        self.pending_prepare = None
        self.prepared = None
        self.blockers = []
        self.can_execute = False
        self.forbid_commands = False

    def _command(self, name):
        self.calls.append(name)
        if self.forbid_commands:
            raise AssertionError('Facility called physical client: '+name)
        return {'action': name, 'request_id': 'mock-'+name}

    def select(self, proposal):
        self.calls.append('select')

    def clear_selection(self):
        self.calls.append('clear')

    def invalidate_preview(self):
        self.calls.append('invalidate')

    def heartbeat(self):
        self._command('heartbeat')

    def prepare(self):
        return self._command('prepare')

    def execute(self):
        return self._command('execute')

    def stop(self):
        return self._command('stop')

    def poll(self):
        self.calls.append('poll')
        active = self.inputs['active'] or self.inputs['awaiting_terminal']
        return {'connected': True, 'input_connected': True,
                'stop_confirmed': not active, 'can_stop': active,
                'state': {'phase': 'running' if active else 'finished',
                          'stage': 'running' if active else 'idle',
                          'request_id': 'mock-request' if active else None,
                          'stop_confirmed': not active, 'last_execution': {}},
                'inputs': dict(self.inputs), 'prepared': self.prepared,
                'blockers': self.blockers, 'can_prepare': True,
                'can_execute': self.can_execute}

    def awaiting_submission_ack(self):
        return False

    def close(self):
        self.calls.append('close')


def main():
    app = QApplication.instance() or QApplication([])
    errors, results, reports = [], {}, []
    spy = SpyClient()
    studio = Pose()
    loader_calls, planner_calls = [], []
    original_open = Path.open

    def guard_open(path, mode='r', *args, **kwargs):
        if any(character in mode for character in 'wax+'):
            actual = Path(path).resolve()
            if actual.parts[:2] in (('/', 'run'), ('/', 'dev'), ('/', 'proc'), ('/', 'sys')):
                raise AssertionError('Unexpected protected write: '+str(actual))
        return original_open(path, mode, *args, **kwargs)

    def no_real_client(*args, **kwargs):
        raise AssertionError('The offline check must not instantiate the physical client')

    def wait_until(predicate, message, timeout=10.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            app.processEvents()
            if predicate():
                return
            time.sleep(.005)
        raise AssertionError(message)

    def pump(duration=.12):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            app.processEvents()
            time.sleep(.005)

    with tempfile.TemporaryDirectory(prefix='dengo-facility-ui-') as temporary:
        directory = Path(temporary)
        mapping = directory/'mapping.json'
        mapping.write_text('{}')
        digest = hashlib.sha256(json.dumps({}, sort_keys=True, allow_nan=False).encode()).hexdigest()

        def snapshot(*args):
            return dict(schema_version=1, kind='digital_twin_snapshot',
                captured_monotonic_ns=time.monotonic_ns(), boot_id='offline-test',
                modalities={}, joint_positions_rad_m={}, mapping_sha256=digest,
                base_pose={'valid': True, 'source_stamp_ns': time.monotonic_ns(),
                           'xyz': [0., 0., 0.], 'quaternion_wxyz': [1., 0., 0., 0.],
                           'identity': {'boot_id': 'offline-test', 'session_id': 'fake-odom', 'calibration_id': 'fixture'}})

        def loader(name):
            loader_calls.append(name)
            time.sleep(.03)  # Exercise the QThread result path.
            return FacilityPose(name)

        def planner(name, target, **kwargs):
            planner_calls.append((name, target))
            return plan_inspection(name, target, speed=.25, dwell_s=1., **kwargs)

        def inspect(window):
            try:
                w = window
                f = w.facility
                assert f is not None and not f.active and f.scenario == 'studio'
                assert f.panel.scene_combo.currentData() == 'studio'
                w.resize(1024, 600)
                pump()
                assert (w.width(), w.height()) == (1024, 600)

                f.panel.scene_combo.setCurrentIndex(f.panel.scene_combo.findData('dog'))
                assert f.active and f.busy
                w.set_presentation(True, persist=False)
                assert w.display_active and f.active and w.mode == 'sim'
                assert w.robot_display.presentation_source == 'simulation'
                w.set_presentation(False, persist=False)
                spy.forbid_commands = True
                before = len(spy.calls)
                wait_until(lambda: f.pose is not None and not f.busy, 'Asynchronous facility load did not complete')
                pump()
                assert loader_calls == ['dog']
                assert w.map_pages.currentWidget() is f.map
                assert not w.trial_execute_button.isEnabled()
                assert w.fullscreen_button.isEnabled()
                assert not any(w.tabs.isTabEnabled(i) for i in range(3))
                assert not any(w.tabs.isTabVisible(i) for i in range(3))
                assert [w.tabs.tabText(i) for i in (f.tab_index, f.data_tab_index, f.actions_tab_index)] == ['Plan', 'Observe', 'Actions']
                assert all(button.isEnabled() for button in w.nav_buttons)
                assert w.tabs.isTabVisible(f.actions_tab_index)
                for role, expected in ((0, f.tab_index), (1, f.data_tab_index),
                                       (2, f.actions_tab_index), (0, f.tab_index)):
                    w.nav_buttons[role].click()
                    assert w.tabs.currentIndex() == expected
                    assert w.nav_buttons[role].isChecked()
                assert not f.actions.buttons['run'].isEnabled()
                assert not any(call in ('heartbeat', 'prepare', 'execute', 'stop') for call in spy.calls[before:])
                studio_frames = len(studio.applied)

                # Actual host-added geometry controls and expanded patrol queue
                # must grow a scrollable sidebar, never overlap at touch height.
                f.panel.queue_header.click()
                f.validation_toggle.click()
                pump()
                scroll = w.tabs.widget(f.tab_index)
                assert scroll.verticalScrollBar().maximum() > 0
                assert f.panel.height() >= f.panel.minimumSizeHint().height()
                assert f.panel.details.height() >= f.panel.details.minimumSizeHint().height()
                assert f.panel.queue_body.height() >= f.panel.queue_body.minimumSizeHint().height()
                leaves = []
                for kind in (QPushButton, QLabel, QComboBox, QProgressBar, QListWidget):
                    for widget in f.panel.findChildren(kind):
                        if widget.isVisibleTo(f.panel) and widget.width() > 0 and widget.height() > 0:
                            leaves.append((widget, QRect(widget.mapTo(f.panel, QPoint(0, 0)), widget.size())))
                for index, (widget, rect) in enumerate(leaves):
                    for other, other_rect in leaves[index+1:]:
                        assert not rect.intersects(other_rect), (
                            f'Facility controls overlap: {widget.objectName() or widget.__class__.__name__} '
                            f'{rect} / {other.objectName() or other.__class__.__name__} {other_rect}')
                scroll.verticalScrollBar().setValue(0)
                pump()
                w.grab().save('/tmp/dengo-facility-scroll-top.png')
                scroll.verticalScrollBar().setValue(scroll.verticalScrollBar().maximum())
                pump()
                w.grab().save('/tmp/dengo-facility-scroll-bottom.png')
                results['expanded_sidebar_scrolls_without_overlap'] = True
                results['sidebar_scroll_maximum'] = scroll.verticalScrollBar().maximum()
                f.panel.queue_header.click()
                f.validation_toggle.click()
                scroll.verticalScrollBar().setValue(0)
                pump()

                # Direct calls cannot bypass disabled buttons in Facility mode.
                w.execute_current_plan()
                w.refresh_trial()
                assert not w.trial_execute_button.isEnabled()
                assert 'disconnected' in w.notice.text().lower()

                target = f.panel.selected_target_id()
                assert '-U-' in target
                f.panel.plan_button.click()
                wait_until(lambda: f.plan is not None and not f.busy, 'Cage planning did not complete')
                assert planner_calls == [('dog', target)]
                assert f.plan['hardware_execution_eligible'] is False
                assert len(f.map._route) == len(f.plan['waypoints_xy_m']) > 1
                assert f.panel.run_button.isEnabled() and f.panel.preview_button.isEnabled()
                assert f.actions.buttons['run'].isEnabled() and f.actions.buttons['preview'].isEnabled()

                # The shared Preview control stays local, and preview writes no result.
                w.prepare_current_plan()
                assert f.run is not None and f.previewing
                assert f.run.result_path is None
                elapsed = f.run.elapsed_s
                f.tick(.1, time.monotonic()+1.)
                assert f.run.elapsed_s > elapsed
                w.stop_current_plan()
                assert f.run.status()['state'] == 'stopped'

                # Full run, pause/resume and completion use only temporary artifacts.
                w.nav_buttons[2].click()
                f.actions.buttons['run'].click()
                assert f.run is not None and not f.previewing
                f.tick(.1, time.monotonic()+2.)
                f.actions.buttons['pause'].click()
                paused_elapsed = f.run.elapsed_s
                assert f.run.status()['state'] == 'paused'
                assert f.actions.buttons['pause'].text() == 'Resume'
                current_run = f.run
                # Navigation and full screen are presentation changes, never
                # scenario switches or implicit mission cancellation.
                for role, expected in ((1, f.data_tab_index), (0, f.tab_index),
                                       (2, f.actions_tab_index)):
                    w.nav_buttons[role].click()
                    assert w.tabs.currentIndex() == expected
                    assert f.run is current_run and f.run.status()['state'] == 'paused'
                w.set_presentation(True, persist=False)
                assert w.display_active and w.mode == 'sim' and f.active
                assert w.robot_display.robot_image.image is not None
                assert f.run is current_run and f.run.elapsed_s == paused_elapsed
                f.tick(.1, time.monotonic()+3.)
                assert f.run.elapsed_s == paused_elapsed
                w.set_presentation(False, persist=False)
                assert not w.display_active and w.mode == 'sim' and f.active
                assert f.run is current_run and f.run.status()['state'] == 'paused'
                results['facility_navigation_preserves_run'] = True
                results['facility_fullscreen_preserves_simulation'] = True
                f.tick(.1, time.monotonic()+3.)
                assert f.run.elapsed_s == paused_elapsed
                f.actions.buttons['pause'].click()
                assert f.run.status()['state'] == 'running'

                # A failed Facility render must pause the real workspace clock,
                # not only the legacy Studio preview flag. Exercise Window.tick
                # so the production error boundary and recovery are both covered.
                with patch.object(f.renderer, 'render', side_effect=RuntimeError('injected fixture render failure')) as broken_render:
                    f.last_render = 0.
                    w.last_tick = time.monotonic()-.1
                    w.tick()
                    assert broken_render.call_count == 1
                    assert f.run.status()['state'] == 'paused'
                    assert 'injected fixture render failure' in f.panel.error_label.text()
                    render_error_elapsed = f.run.elapsed_s
                    for _ in range(5):
                        w.last_tick = time.monotonic()-.1
                        w.tick()
                    assert f.run.elapsed_s == render_error_elapsed
                    assert f.run.status()['state'] == 'paused'
                    assert not f.run.result_path.exists(), 'Rendering failure falsely completed the mission'
                    checkpoint = json.loads((f.run.run_dir/'checkpoint.json').read_text())
                    assert checkpoint['status']['state'] == 'paused'
                    assert checkpoint['simulated_dwell_completed'] is False
                    assert not any(call in ('heartbeat', 'prepare', 'execute', 'stop') for call in spy.calls[before:])

                # Restoring rendering alone must not silently restart the run.
                f.last_render = 0.
                w.last_tick = time.monotonic()-.1
                w.tick()
                assert f.run.elapsed_s == render_error_elapsed
                assert f.run.status()['state'] == 'paused'
                assert f.panel.pause_button.isEnabled()
                f.panel.pause_button.click()
                assert f.run.status()['state'] == 'running'
                w.last_tick = time.monotonic()-.1
                w.tick()
                assert f.run.elapsed_s > render_error_elapsed
                results['render_error_pauses_without_false_completion'] = True
                results['render_error_requires_explicit_resume'] = True

                deadline = int(math.ceil(f.plan['duration_s']/.1))+5
                for _ in range(deadline):
                    if f.run.status()['state'] == 'completed':
                        break
                    f.run.advance(.1)
                assert f.run.status()['state'] == 'completed'
                f.tick(0., time.monotonic()+4.)
                saved = json.loads(f.run.result_path.read_text())
                assert saved['source'] == 'simulation'
                assert saved['simulated_dwell_completed'] is True
                assert saved['measured_sensor_data'] is False
                assert saved['physical_inspection_verified'] is False
                assert saved['hardware_execution_eligible'] is False
                assert str(f.run.result_path).startswith(str(directory))
                result_count = len(list((directory/'results').rglob('result.json')))
                assert result_count >= 1
                f.panel.stop_button.click()  # Disabled after completion, no command.
                assert not w.trial_execute_button.isEnabled()
                assert len(studio.applied) == studio_frames, 'Live robot pose leaked into facility rendering'

                # Root's actual UI remains at touch size; no native viewer opened.
                w.grab().save('/tmp/dengo-facility-dashboard.png')
                f.panel.reset_button.click()
                assert f.run is None and f.plan is None
                assert f.pose.frame()['base_pose']['xyz'][:2] == f.pose.spawn[:2]
                assert not f.map._route
                assert all(value == 0. for value in f.pose.doors.values())
                assert not any(call in ('heartbeat', 'prepare', 'execute', 'stop') for call in spy.calls[before:])
                results['facility_command_calls'] = [call for call in spy.calls[before:]
                                                    if call in ('heartbeat', 'prepare', 'execute', 'stop')]

                # Leaving the simulation deliberately restores the existing client UI.
                spy.forbid_commands = False
                f.panel.scene_combo.setCurrentIndex(f.panel.scene_combo.findData('studio'))
                pump()
                assert not f.active and f.scenario == 'studio'
                assert w.map_pages.currentWidget() is w.map
                assert w.fullscreen_button.isEnabled()
                assert all(w.tabs.isTabEnabled(i) for i in range(3))
                assert all(w.tabs.isTabVisible(i) for i in range(3))
                assert w.tabs.tabText(f.tab_index) == 'Facility' and w.tabs.tabText(f.data_tab_index) == 'Data'
                assert not w.tabs.isTabVisible(f.actions_tab_index)
                assert w.mode == 'live'
                assert 'heartbeat' in spy.calls[before:]
                # A fake-only Studio stop proves routing was restored.
                stops = spy.calls.count('stop')
                w.stop_current_plan()
                assert spy.calls.count('stop') == stops+1
                results.update(async_scene_switch=True, static_route_visible=True,
                    direct_execute_blocked=True, shared_preview_stop_local=True,
                    no_physical_client_heartbeat_in_facility=True,
                    pause_resume=True, simulated_result_saved=True,
                    simulation_identity_preserved=True, reset_to_spawn=True,
                    studio_controls_restored=True, result_count=result_count,
                    target=target, physical_execution_requested=False)
            except Exception:
                results['failure_context'] = {
                    'window_error': window.error,
                    'panel_error': window.facility.panel.error_label.text(),
                    'facility_active': window.facility.active,
                    'facility_busy': window.facility.busy,
                    'spy_calls': list(spy.calls),
                }
                errors.append(traceback.format_exc())
            finally:
                spy.forbid_commands = False
                window.close()

        args = NS(duration_s=30., mapping=mapping, telemetry_dir=directory,
                  rate_hz=10, plan=None, report=None, screenshot=None,
                  windowed=True, display_mode=False, scenario='studio')
        with patch.object(Path, 'open', guard_open), patch('twin_motion_client.MotionPlanClient', no_real_client):
            run_dashboard(args, studio, Buffer(), snapshot, time.monotonic(), helpers={
                'PlanPlayback': None, 'read_image_bytes': lambda *args: b'',
                'report_state': lambda *args, **kwargs: {},
                'save_report': lambda path, report: reports.append(report),
                'motion_client': spy, 'facility_loader': loader,
                'facility_planner': planner, 'facility_results': directory/'results',
                'display_settings_path': directory/'display.ini',
                'display_control_dir': directory, 'route_library_dir': directory/'routes',
                'on_window_ready': inspect})
        assert reports, 'Dashboard finish did not produce a report'
    results['errors'] = errors
    Path('/tmp/dengo-facility-ui-result.json').write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results))
    assert not errors, errors


if __name__ == '__main__':
    main()
