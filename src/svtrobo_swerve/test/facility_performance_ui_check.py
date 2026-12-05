#!/usr/bin/env python3
"""Offline lifecycle/performance regression for the actual Qt workspace.

All readers/renderers/physical clients are fixtures. No native model, device,
production IPC path, service or visible desktop window is opened.
"""
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import traceback
from types import SimpleNamespace as NS
from unittest.mock import patch

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

from PySide6.QtCore import QTimer, QByteArray, QBuffer, QIODevice
from PySide6.QtGui import QImage, QColor
from PySide6.QtWidgets import QApplication
from facility_dashboard_ui_check import Camera, Option, Renderer, Pose, Buffer, SpyClient
from twin_dashboard import run_dashboard


class CountRenderer(Renderer):
    instances = []

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.renders = 0
        self.delay_s = 0.
        self.instances.append(self)

    def render(self):
        self.renders += 1
        if self.delay_s:
            time.sleep(self.delay_s)
        return super().render()


class SmallFacilityPose(Pose):
    def __init__(self, scenario):
        super().__init__()
        self.mj = NS(MjvCamera=Camera, MjvOption=Option, Renderer=CountRenderer)
        self.scene = {'bounds': [-3., -3., 3., 3.], 'rooms': [], 'boxes': [],
                      'inspection_targets': [], 'doors': [], 'robot_spawn': [0., 0., 0.]}
        self.door_fractions = {}
        self._frame = {'joints': {}, 'base_pose': {'xyz': [0., 0., 0.],
                       'quaternion_wxyz': [1., 0., 0., 0.]}}

    def frame(self):
        return copy.deepcopy(self._frame)

    def apply(self, frame):
        self._frame = copy.deepcopy(frame)
        return []

    def set_environment_time(self, value):
        pass


class RunningFixture:
    def __init__(self, frame):
        self._frame = frame
        self.elapsed_s = 0.
        self.door_fractions = {}
        self.capture_pending = []
        self.state = 'running'

    def frame(self):
        return copy.deepcopy(self._frame)

    def advance(self, dt):
        self.elapsed_s += dt
        return self.frame()

    def status(self):
        return {'state': self.state, 'stage': 'navigate', 'elapsed_s': self.elapsed_s, 'progress': .1}

    def stop(self):
        self.state = 'stopped'


def main():
    app = QApplication.instance() or QApplication([])
    spy, studio = SpyClient(), Pose()
    studio.mj.Renderer = CountRenderer
    result, errors, reports = {}, [], []
    read_mode = ['normal']
    counts = {'reads': 0, 'active': 0, 'max_active': 0, 'decode': 0}
    mutex = threading.Lock()
    read_started, read_finished = threading.Event(), threading.Event()
    release_expiry_read = threading.Event()
    original_open = Path.open
    thread_ids, decode_ids = set(), set()
    gui_thread_id = threading.get_ident()

    def guard_open(path, mode='r', *args, **kwargs):
        if any(character in mode for character in 'wax+'):
            actual = Path(path).resolve()
            if actual.parts[:2] in (('/', 'run'), ('/', 'dev'), ('/', 'proc'), ('/', 'sys')):
                raise AssertionError('Unexpected protected write: '+str(actual))
        return original_open(path, mode, *args, **kwargs)

    def wait_until(predicate, text, timeout=5.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            app.processEvents()
            if predicate():
                return
            time.sleep(.003)
        raise AssertionError(text)

    def pump(seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            app.processEvents()
            time.sleep(.003)

    payload = QByteArray()
    buf = QBuffer(payload)
    buf.open(QIODevice.OpenModeFlag.WriteOnly)
    im = QImage(24, 16, QImage.Format.Format_RGB888)
    im.fill(QColor('#446C50'))
    assert im.save(buf, 'PNG')
    buf.close()

    with tempfile.TemporaryDirectory(prefix='dengo-performance-ui-') as temporary:
        temp = Path(temporary)
        mapping = temp/'mapping.json'
        mapping.write_text('{}')
        digest = hashlib.sha256(json.dumps({}, sort_keys=True, allow_nan=False).encode()).hexdigest()

        def snapshot(*args):
            with mutex:
                counts['reads'] += 1
                counts['active'] += 1
                counts['max_active'] = max(counts['max_active'], counts['active'])
            thread_ids.add(threading.get_ident())
            read_started.set()
            try:
                if read_mode[0] in ('slow', 'close'):
                    time.sleep(.2)
                if read_mode[0] == 'expiry':
                    release_expiry_read.wait(2.)
                if read_mode[0] == 'invalid':
                    raise ValueError('fixture invalid snapshot')
                now = time.monotonic_ns()
                return {'captured_monotonic_ns': now, 'boot_id': 'fixture', 'mapping_sha256': digest,
                        'joint_positions_rad_m': {},
                        'modalities': {key: {'valid': True, 'fresh': True, 'source_stamp_ns': now, 'data': {}}
                                       for key in ('zed', 'zed_depth', 'thermal')},
                        'image_refs': {key: {'valid': True, 'source_stamp_ns': now, 'sha256': key+'fixture'}
                                       for key in ('left', 'depth_left', 'depth', 'thermal')},
                        'base_pose': {'valid': False, 'xyz': [0., 0., 0.], 'quaternion_wxyz': [1., 0., 0., 0.]}}
            finally:
                with mutex:
                    counts['active'] -= 1
                read_finished.set()

        def image_reader(*args):
            counts['decode'] += 1
            decode_ids.add(threading.get_ident())
            return bytes(payload)

        def inspect(w):
            try:
                w.timer.stop()
                f = w.facility
                strip_visible = [False]
                strip_updates = []
                original_strip_visible = getattr(w, 'measured_strip_visible', None)
                original_strip_update = getattr(w, 'update_measured_strip', None)
                w.measured_strip_visible = lambda: strip_visible[0]
                def capture_strip(snapshot, images):
                    strip_updates.append((time.monotonic(), snapshot, images))
                    if original_strip_update is not None:
                        original_strip_update(snapshot, images)
                w.update_measured_strip = capture_strip
                first_studio = w.renderer
                assert first_studio is not None and not first_studio.closed
                w.tick()
                assert first_studio.renders >= 1
                f.select_scene('dog')
                spy.forbid_commands = True
                before = len(spy.calls)
                wait_until(lambda: f.pose is not None and not f.busy, 'Facility load incomplete')
                assert first_studio.closed and w.renderer is None
                assert f.renderer is not None
                assert w.camera.distance == 3.3 and w.camera.elevation == -22.

                # No optional consumer visible means no telemetry reads.
                baseline = counts['reads']
                for _ in range(5):
                    f.last_measurement = 0.
                    w.tick()
                pump(.05)
                assert counts['reads'] == baseline
                assert f.measurement_job is None

                # Idle rendering stays at 1 Hz, while dragging invalidates it.
                f.last_render = 0.
                origin = time.monotonic()
                f.tick(0., origin)
                rendered = f.renderer.renders
                for offset in (.1, .3, .7, .99):
                    f.tick(0., origin+offset)
                assert f.renderer.renders == rendered
                f.tick(0., origin+1.01)
                assert f.renderer.renders == rendered+1
                w.camera_changed()
                f.tick(0., origin+1.02)
                assert f.renderer.renders == rendered+2
                assert w.facility_view.currentData() == 'orbit'
                f.reset_camera()
                assert w.facility_view.currentData() == 'auto' and w.follow.isChecked()

                # Deliberately slow rendering adjusts the moving-scene interval.
                f.run = RunningFixture(f.pose.frame())
                f.render_cost = .15
                f.renderer.delay_s = .01
                f.last_render = 0.
                f.tick(.01, origin+2.)
                assert 1./15. <= f.render_interval <= .25
                assert f.render_interval > 1./15.
                f.renderer.delay_s = 0.
                f.run = None

                # The bottom strip requests the same worker while Data is
                # hidden; cached values keep aging during a slow replacement.
                assert not f.modalities.isVisible()
                strip_visible[0] = True
                baseline = counts['reads']
                f.last_measurement = 0.
                w.tick()
                wait_until(lambda: f.measurement_job is None, 'Strip read did not retire')
                assert counts['reads'] == baseline+1 and strip_updates
                assert strip_updates[-1][2]
                assert 'depth_left' in strip_updates[-1][2]
                read_mode[0] = 'expiry'
                release_expiry_read.clear()
                read_started.clear()
                f.last_measurement = 0.
                w.tick()
                wait_until(read_started.is_set, 'Strip expiry read never started')
                forwarded_before = len(strip_updates)
                f.last_measurement_display = 0.
                w.tick()
                assert len(strip_updates) > forwarded_before
                assert f.measurement_job is not None and f.measurement_job.isRunning()
                release_expiry_read.set()
                wait_until(lambda: f.measurement_job is None, 'Strip expiry read did not retire')
                strip_visible[0] = False
                read_mode[0] = 'normal'
                result['strip_updates_with_data_hidden'] = True
                result['strip_cached_state_forwarded_during_pending_read'] = True
                if original_strip_visible is not None:
                    w.measured_strip_visible = original_strip_visible
                    w.set_presentation(True, persist=False)
                    assert not w.measured_strip_visible() and not f.modalities.isVisible()
                    baseline = counts['reads']
                    for _ in range(4):
                        f.last_measurement = 0.
                        w.tick()
                    pump(.02)
                    assert counts['reads'] == baseline and f.measurement_job is None
                    w.set_presentation(False, persist=False)
                    w.measured_strip_visible = lambda: strip_visible[0]
                    result['fullscreen_hidden_consumers_have_no_reads'] = True

                # Both Window.tick and Facility.tick request reads, but only a
                # single worker starts. A GUI QTimer still fires during slow IO.
                w.tabs.setCurrentIndex(4)
                app.processEvents()
                assert f.modalities.isVisible()
                read_mode[0] = 'slow'
                f.measured_versions.clear()  # Force decoding to check its thread.
                decode_ids.clear()
                decoded_before = counts['decode']
                read_started.clear()
                read_finished.clear()
                baseline = counts['reads']
                f.last_measurement = 0.
                ticks = []
                heartbeat = QTimer(w)
                heartbeat.setInterval(5)
                heartbeat.timeout.connect(lambda: ticks.append(time.monotonic()))
                heartbeat.start()
                w.tick()
                wait_until(read_started.is_set, 'Background read never started')
                for _ in range(4):
                    f.last_measurement = 0.
                    w.tick()
                pump(.06)
                assert len(ticks) >= 3, 'GUI timer blocked by telemetry IO'
                assert not read_finished.is_set()
                assert counts['reads'] == baseline+1
                assert counts['max_active'] == 1
                wait_until(lambda: f.measurement_job is None, 'Background read did not retire')
                heartbeat.stop()
                assert all(f.modalities.state['measured']['images'].values())
                assert decode_ids and gui_thread_id not in decode_ids
                assert counts['decode'] == decoded_before+4

                # An already displayed fresh frame must expire by its own
                # timestamp while a slower replacement read remains in flight.
                read_mode[0] = 'expiry'
                release_expiry_read.clear()
                read_started.clear()
                read_finished.clear()
                f.last_measurement = 0.
                w.tick()
                wait_until(read_started.is_set, 'Expiry read never started')
                assert all(f.modalities.state['measured']['images'].values())
                def old_frames_expired():
                    w.tick()
                    return not any(f.modalities.state['measured']['images'].values())
                wait_until(old_frames_expired, 'Cached fresh images did not expire during pending read', timeout=1.3)
                assert not read_finished.is_set()
                assert f.measurement_job is not None and f.measurement_job.isRunning()
                assert all(tile.image is None for tile in f.modalities.measured_tiles.values())
                assert not any(source['valid'] for source in f.modalities.state['measured']['streams'].values())
                release_expiry_read.set()
                wait_until(lambda: f.measurement_job is None, 'Expiry read did not retire')
                assert all(f.modalities.state['measured']['images'].values())
                result['cached_images_expire_during_pending_read'] = True
                result['fresh_result_replaces_expired_images'] = True

                # Invalid later reads clear the last successful images/models.
                read_mode[0] = 'invalid'
                f.last_measurement = 0.
                w.tick()
                wait_until(lambda: f.measurement_job is None, 'Invalid read did not retire')
                assert not f.measured_images and not f.measured_versions
                assert not any(f.modalities.state['measured']['images'].values())
                assert all(tile.image is None for tile in f.modalities.measured_tiles.values())
                read_mode[0] = 'normal'

                # Leaving Facility lazily creates a fresh Studio renderer only
                # when needed. Then switch back before checking shutdown wait.
                w.tabs.setCurrentIndex(f.tab_index)
                prior_facility = f.renderer
                spy.forbid_commands = False
                f.select_scene('studio')
                assert prior_facility.closed
                assert w.renderer is None
                w.tick()
                assert w.renderer is not None and w.renderer is not first_studio
                assert w.renderer.renders >= 1
                second_studio = w.renderer
                f.select_scene('dog')
                spy.forbid_commands = True
                before_second = len(spy.calls)
                wait_until(lambda: f.pose is not None and not f.busy, 'Second Facility load incomplete')
                assert second_studio.closed and w.renderer is None
                w.tabs.setCurrentIndex(4)
                app.processEvents()
                read_mode[0] = 'close'
                read_started.clear()
                read_finished.clear()
                f.last_measurement = 0.
                w.tick()
                wait_until(read_started.is_set, 'Close-wait read never started')
                closing_job = f.measurement_job
                start = time.monotonic()
                w.close()
                waited = time.monotonic()-start
                assert read_finished.is_set() and not closing_job.isRunning()
                assert waited >= .1, f'Close did not wait for active worker: {waited}'
                assert not any(call in ('heartbeat', 'prepare', 'execute', 'stop') for call in spy.calls[before_second:])
                result.update(hidden_data_has_no_reads=True, one_background_worker=True,
                              gui_timer_fires_during_slow_read=True, decode_off_gui_thread=True,
                              invalid_read_clears_images=True, close_waited_for_worker=True,
                              close_wait_ms=round(waited*1000, 2), idle_render_throttled=True,
                              camera_drag_invalidates=True, adaptive_render_interval=True,
                              studio_renderer_released_and_recreated=True,
                              physical_execution_requested=False, max_parallel_reads=counts['max_active'],
                              first_facility_commands=[call for call in spy.calls[before:before_second]
                                                       if call in ('prepare', 'execute', 'stop')])
            except Exception:
                errors.append(traceback.format_exc())
                result['failure_context'] = {'window_error': w.error, 'reads': counts,
                                             'panel_error': w.facility.panel.error_label.text()}
            finally:
                spy.forbid_commands = False
                w.close()

        args = NS(duration_s=30., mapping=mapping, telemetry_dir=temp, rate_hz=10,
                  plan=None, report=None, screenshot=None, windowed=True, display_mode=False, scenario='studio')
        def no_client(*args, **kwargs):
            raise AssertionError('No real client may be instantiated')
        with patch.object(Path, 'open', guard_open), patch('twin_motion_client.MotionPlanClient', no_client):
            run_dashboard(args, studio, Buffer(), snapshot, time.monotonic(), helpers={
                'PlanPlayback': None, 'read_image_bytes': image_reader,
                'report_state': lambda *args, **kwargs: {}, 'save_report': lambda path, report: reports.append(report),
                'motion_client': spy, 'facility_loader': SmallFacilityPose, 'facility_results': temp/'results',
                'display_settings_path': temp/'display.ini', 'display_control_dir': temp,
                'route_library_dir': temp/'routes', 'on_window_ready': inspect})
        assert reports
    result['errors'] = errors
    print(json.dumps(result))
    output = ROOT/'log/performance_20261205/facility_performance_ui_result.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2)+'\n')
    assert not errors, errors


if __name__ == '__main__':
    main()
