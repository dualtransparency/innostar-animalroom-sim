#!/usr/bin/env python3
"""Offline touch dashboard integration; fake renderer/client, temporary files only.

Run with .venv-whole-robot/bin/python; no ROS, services, devices or real IPC.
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
from types import SimpleNamespace as NS

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import numpy as np
from PySide6.QtCore import QTimer, QRect
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication, QMainWindow, QComboBox, QScrollArea
from twin_dashboard import run_dashboard
from digital_twin_viewer import read_image_bytes
from twin_presets import ROUTES
from twin_route_library import make_route_record, save_route, load_route


class Camera:
    def __init__(self):self.lookat = np.zeros(3)


class Option:
    def __init__(self):self.geomgroup = [1]*6


class Renderer:
    def __init__(self, *args, **kwargs):self.image = np.zeros((600, 960, 3), dtype=np.uint8)
    def update_scene(self, *args, **kwargs):pass
    def render(self):return self.image
    def close(self):pass


class Pose:
    def __init__(self):
        self.mj = NS(MjvCamera=Camera, MjvOption=Option, Renderer=Renderer)
        self.model = NS(vis=NS(global_=NS(), quality=NS()));self.data = None;self.joints = {'joint': 0}
    def apply(self, frame):return []


class Buffer:
    def frame(self):return {'joints': {'joint': 0.}, 'base_pose': {'xyz': [0., 0., 0.], 'quaternion_wxyz': [1., 0., 0., 0.]}}
    def update(self, snapshot):return {}


class SpyClient:
    def __init__(self):
        self.submitted = [];self.last_error = None;self.calls = []
        self.inputs = {'active': False, 'awaiting_terminal': False};self.last_execution = {}
        self.state_extra = {};self.prepared = None;self.pending_prepare = None;self.blockers = [];self.can_execute = False
    def select(self, proposal):
        if self.inputs['active'] or self.inputs['awaiting_terminal']:
            raise ValueError('当前计划仍在执行')
        self.calls.append('select')
    def clear_selection(self):self.calls.append('clear')
    def invalidate_preview(self):self.calls.append('invalidate')
    def heartbeat(self):self.calls.append('heartbeat')
    def poll(self):
        active=self.inputs['active'] or self.inputs['awaiting_terminal']
        return {'connected': True,'input_connected':True,'stop_confirmed':not active,'can_stop':active,
                'state': {'phase': 'running' if active else 'finished', 'stage': 'running' if active else 'idle', 'request_id': 'mock-request' if active else None,
                          'stop_confirmed': not active, 'last_execution': self.last_execution, **self.state_extra},
                'prepared':copy.deepcopy(self.prepared),'blockers':copy.deepcopy(self.blockers),'can_execute':self.can_execute,
                'inputs': dict(self.inputs), 'can_prepare': True}
    def awaiting_submission_ack(self):return False
    def close(self):self.calls.append('close')
    def prepare(self):self.calls.append('prepare');return {'command': 'prepare'}
    def execute(self):raise AssertionError('No physical execution allowed')
    def stop(self):self.calls.append('stop');return {'command': 'stop'}


app = QApplication([])
errors = [];results = {};position = [0., 0., 0.]


def controls_visible(window):
    """Core actions must remain fully on-screen and unobscured by scrolling."""
    for control in (window.trial_preview_button, window.trial_execute_button, window.trial_stop_button):
        assert control.isVisible() and control.height() >= 52, (control.text(), control.size())
        rect = QRect(control.mapTo(window, control.rect().topLeft()), control.size())
        assert window.rect().contains(rect), (control.text(), rect, window.rect())
        assert window.childAt(rect.center()) is control, (control.text(), 'obscured')


def enclosing_scroll(widget):
    while widget is not None:
        if isinstance(widget, QScrollArea):return widget
        widget = widget.parentWidget()
    raise AssertionError('Route buttons need a scrollable container')


with tempfile.TemporaryDirectory(prefix='svt-route-ui-') as directory:
    directory = Path(directory)
    mapping = directory/'mapping.json';mapping.write_text('{}')
    # An old presentation preference must not hide the new autonomous home page.
    settings = directory/'display.ini';settings.write_text('[display]\nfullscreen=true\n')
    digest = hashlib.sha256(json.dumps({}, sort_keys=True, allow_nan=False).encode()).hexdigest()

    def snapshot(*args):
        x, y, yaw = position
        return dict(schema_version=1, kind='digital_twin_snapshot', captured_monotonic_ns=time.monotonic_ns(),
                    boot_id='test', modalities={}, joint_positions_rad_m={}, mapping_sha256=digest,
                    base_pose={'valid': True, 'source_stamp_ns': time.monotonic_ns()-100_000_000,
                               'xyz': [x, y, 0.], 'quaternion_wxyz': [math.cos(yaw/2), 0., 0., math.sin(yaw/2)],
                               'identity': {'boot_id': 'test', 'session_id': 'odom', 'calibration_id': 'cal'}})

    spy = SpyClient()
    args = NS(duration_s=8., mapping=mapping, telemetry_dir=directory, rate_hz=10, plan=None,
              report=None, screenshot=None, windowed=False, display_mode=False)

    def inspect():
        try:
            w = next(w for w in app.topLevelWidgets() if isinstance(w, QMainWindow) and w.isVisible())
            assert not w.display_active, 'A stored presentation preference hid the autonomous home page'
            assert w.tabs.currentIndex() == 0 and w.tabs.tabText(0) == 'Plan'
            assert w.current_proposal is None, 'Startup must not select the old forward action'
            assert not w.route_editor.header.isChecked() and not w.map.editable
            assert not any(combo.isVisible() for combo in w.findChildren(QComboBox)), 'No dropdown on the home page'
            assert not any(call in spy.calls for call in ('select', 'prepare', 'stop'))
            # Pair only hash-verified rectified RGB/depth from one source.
            image_snap=snapshot();stamp=image_snap['captured_monotonic_ns']
            image_snap['modalities']={'zed_depth':dict(valid=True,fresh=True,source_stamp_ns=stamp,
                data=dict(kind='zed_depth',available=True,unit='m',method='opencv_sgbm_cpu',observed_fps=5.))}
            refs={}
            for index,key in enumerate(('left','depth_left','depth','thermal')):
                file=directory/(key+'.jpg');image=QImage(32,24,QImage.Format.Format_RGB888)
                image.fill(0x200000*(index+1));assert image.save(str(file))
                refs[key]=dict(valid=True,path=str(file),sha256=hashlib.sha256(file.read_bytes()).hexdigest(),source_stamp_ns=stamp)
            image_snap['image_refs']=refs;w.snapshot=image_snap;w.refresh_images()
            assert set(w.images)=={'left','depth','thermal'}
            assert w.images['left'].full_image is w.image_cache['depth_left']
            assert w.images['depth'].full_image is not None
            assert 'rectified' in w.vision_image_labels['left'].text()
            refs['depth']['sha256']='f'*64;w.refresh_images()
            assert w.images['left'].full_image is w.image_cache['left']
            assert w.images['depth'].full_image is None and 'depth_left' not in w.image_cache
            assert w.images['thermal'].full_image is not None
            assert 'unrectified' in w.vision_image_labels['left'].text()
            w.snapshot = snapshot()
            w.refresh_images()
            w.resize(1024, 600);app.processEvents()
            assert (w.width(), w.height()) == (1024, 600)
            controls_visible(w)

            # Every fixed route is a direct, large button; loading alone cannot move hardware.
            for item in ROUTES:
                key = ('template', item['id'])
                tile = w.route_tiles[key]
                assert tile.isVisible() and tile.height() >= 60, (key, tile.size())
                tile.click()
                assert w.selected_route_tile == key and tile.isChecked(), key
                assert w.current_proposal['source']['id'] == item['id']
                assert w.current_proposal['source']['title'] == item['title']
                assert w.goals and not w.map.editable
            assert 'prepare' not in spy.calls and 'stop' not in spy.calls

            # Switching the selected route revokes an old preview, and an active task rejects replacement.
            w.compiled_key = ('old-session', 'old-ticket', 'old-hash')
            w.trial_execute_button.setEnabled(True)
            w.route_tiles[('template', ROUTES[0]['id'])].click()
            assert w.compiled_key is None and not w.trial_execute_button.isEnabled()
            selected = w.selected_route_tile;proposal = copy.deepcopy(w.current_proposal);goals = copy.deepcopy(w.goals)
            spy.inputs['active'] = True
            w.route_tiles[('template', ROUTES[1]['id'])].click()
            assert w.selected_route_tile == selected and w.current_proposal == proposal and w.goals == goals
            assert w.route_tiles[selected].isChecked()
            assert not w.route_tiles[('template', ROUTES[1]['id'])].isChecked()
            spy.inputs['active'] = False

            # Preserve existing route editing/library coverage.
            w.new_custom_route()
            assert w.current_proposal is None and not w.goals and w.mode == 'sim' and w.map.editable
            assert w.speed.minimum() == .03 and w.speed.maximum() == .5
            w.speed.setValue(.5)
            w.add_goal(4., 0.);w.add_goal(4., 1.)
            assert w.goals == [(4., 0.), (4., 1.)], (w.goals, w.error)
            assert w.current_proposal['motion']['upper_body_cue'] == 'gentle_wave'
            w.route_cue.setChecked(False)
            assert w.current_proposal['motion']['upper_body_cue'] == 'none'
            w.route_cue.setChecked(True)
            w.route_name.setText('跨起点复用');w.save_current_route()
            paths = list((directory/'routes').glob('*.json'))
            assert len(paths) == 1
            saved_key = ('saved', str(paths[0]))
            assert saved_key in w.route_tiles, 'Saving must immediately expose a route button'
            position[:] = [10., 20., math.pi/2];w.snapshot = snapshot()
            assert not w.route_origin_current()
            w.route_editor.header.setChecked(False)
            w.route_tiles[saved_key].click()
            assert w.selected_route_tile == saved_key and str(w.saved_route_path) == str(paths[0])
            assert not w.map.editable
            assert math.dist(w.goals[0], [10., 24.]) < 1e-9
            assert math.dist(w.goals[1], [9., 24.]) < 1e-9
            assert math.dist(w.current_proposal['motion']['reference_pose_xyyaw'], [10., 20., math.pi/2]) < 1e-9
            assert w.route_origin_current()
            assert w.speed.value() == .5 and w.current_proposal['motion']['speed_m_s'] == .5
            assert 'prepare' not in spy.calls
            w.trial_preview_button.click();assert spy.calls.count('prepare') == 1
            w.undo_goal();assert len(w.goals) == 1
            position[:] = [-2., -3., 0.];w.snapshot = snapshot();w.reanchor_route()
            assert math.dist(w.goals[0], [2., -3.]) < 1e-9
            frozen = copy.deepcopy(w.goals);spy.inputs['active'] = True;w.new_custom_route();assert w.goals == frozen
            spy.inputs['active'] = False;w.new_custom_route()
            assert not w.goals and w.route_reference_snapshot['base_pose']['xyz'] == [-2., -3., 0.]
            w.add_goal(-1., -3.);w.clear_goals()
            assert w.current_proposal is None and w.route_reference_snapshot is None
            checkpoint = dict(schema_version=1, kind='interrupted_route', boot_id='test',
                              odometry_identity={'boot_id': 'test', 'session_id': 'odom', 'calibration_id': 'cal'},
                              remaining_targets_xyyaw=[[-2., -3., 0.], [-1., -3., 0.], [-1., -2., 0.]],
                              next_segment_index=0, automatic_resume_allowed=False, stop_confirmed=True,
                              requires_new_preview=True, upper_body_cue='gentle_wave')
            checkpoint_path = directory/'interrupted_route.json';checkpoint_path.write_text(json.dumps(checkpoint))
            spy.last_execution = {'phase': 'aborted', 'stop_confirmed': True, 'result': {'checkpoint_path': str(checkpoint_path)}}
            w.refresh_trial();w.load_interrupted_route()
            assert w.goals == [[-1., -3.], [-1., -2.]], (w.goals, w.error)
            assert w.current_proposal['source']['title'] == '继续中断路线'

            # Long names and many saved routes must scroll independently of the action controls.
            for index in range(18):
                name = f'{index:02d}'+('长名称巡游路线'*12)[:78]
                record = make_route_record(name, [(-1., -3.), (-1., -2.)], snapshot(), speed=.12)
                save_route(directory/'routes', record)
            w.refresh_saved_routes()
            saved_keys = [key for key in w.route_tiles if key[0] == 'saved']
            assert len(saved_keys) == 19
            w.route_editor.header.setChecked(False)
            w.tabs.setCurrentIndex(0);w.resize(1024, 600);app.processEvents()
            assert not w.map.editable
            assert (w.width(), w.height()) == (1024, 600)
            assert w.tabs.height() >= 200, w.tabs.height()
            controls_visible(w)
            stop_position = w.trial_stop_button.mapTo(w, w.trial_stop_button.rect().topLeft())
            scroll = enclosing_scroll(w.route_tiles[saved_keys[-1]])
            bar = scroll.verticalScrollBar()
            assert bar.maximum() > 0, 'Many saved routes must be reachable by scrolling'
            bar.setValue(bar.maximum());app.processEvents()
            controls_visible(w)
            assert w.trial_stop_button.mapTo(w, w.trial_stop_button.rect().topLeft()) == stop_position
            long_key = next(key for key in saved_keys if key != saved_key)
            scroll.ensureWidgetVisible(w.route_tiles[long_key]);app.processEvents()
            w.route_tiles[long_key].click();app.processEvents()
            assert w.selected_route_tile == long_key
            assert w.current_proposal['source']['title'] == load_route(long_key[1])['name']
            assert (w.width(), w.height()) == (1024, 600)
            controls_visible(w)
            assert spy.calls.count('prepare') == 1, 'Selecting buttons must not auto-prepare'
            bar.setValue(0);app.processEvents()
            w.grab().save('/tmp/svt-touch-dashboard.png')

            # Missed terminal recovery must fit on a 1024x600 touch screen.
            spy.last_execution={'phase':'aborted','stop_confirmed':True,
                                'result':{'error':'arms stopped: Speed: can0:1'}}
            w.trial_local_message='停止请求已提交 · 等待停车确认'
            w.refresh_trial();app.processEvents()
            assert w.trial_local_message=='' and not w.trial_stop_button.isEnabled()
            assert 'Left arm J1' in w.trial_execution_status.text()
            assert 'Speed: can0:1' in w.trial_execution_status.toolTip()
            assert w.trial_execution_status.height()==38
            assert not w.route_editor.header.isChecked()
            scroll.ensureWidgetVisible(w.route_cue);app.processEvents()
            assert w.route_cue.isVisible()
            assert w.route_cue.isChecked(), 'Recovery must not silently disable arm cues'
            controls_visible(w)
            w.grab().save('/tmp/svt-touch-abort-recovery.png')

            # Advisory warnings never masquerade as blockers or obscure Stop.
            spy.prepared={'eligible':True,'warnings':[{'code':'arm_start_advisory','message':'右肘从实测15.8°起步；旧近零姿态仅作提示。'}]}
            spy.can_execute=True;w.refresh_trial();app.processEvents()
            assert 'ready' in w.trial_execution_status.text()
            assert 'initial elbow angle' in w.trial_execution_status.text()
            assert '15.8°' in w.trial_blocker_text.toPlainText()
            assert w.trial_execution_status.height()==38
            controls_visible(w)
            spy.blockers=[{'code':'wheel_fault','message':'轮组故障'}]
            w.refresh_trial();app.processEvents()
            assert 'Wheel fault' in w.trial_execution_status.text()
            assert 'initial elbow angle' not in w.trial_execution_status.text()
            controls_visible(w)
            spy.blockers=[];spy.can_execute=False;spy.prepared=None
            spy.inputs['active']=True
            spy.state_extra={'stage':'limbs_degrading','upper_body_warning':'Speed: can0:1','upper_body_skipped':True}
            w.refresh_trial();app.processEvents()
            assert 'task retained' in w.trial_execution_status.text()
            assert w.trial_stop_button.isEnabled()
            controls_visible(w)
            spy.state_extra['stage']='base_only_continuing'
            w.refresh_trial();app.processEvents()
            assert 'base-only continuation' in w.trial_execution_status.text()
            assert 'arm / hand expression stopped' in w.trial_execution_status.text()
            controls_visible(w)
            w.grab().save('/tmp/svt-touch-upper-warning.png')
            spy.state_extra={}

            spy.inputs['active']=True;w.refresh_trial()
            w.set_presentation(True, persist=False);app.processEvents()
            assert w.robot_display.stop_button.isVisible() and w.robot_display.stop_button.isEnabled()
            before = spy.calls.count('stop');w.robot_display.stop_button.click()
            assert spy.calls.count('stop') == before+1
            assert 'Stop request submitted' in w.robot_display.stop_status.text()
            w.grab().save('/tmp/svt-touch-fullscreen.png')
            w.set_presentation(False, persist=False)
            assert w.tabs.currentIndex() == 0
            controls_visible(w)
            results.update(autonomous_home=True, presentation_preference_does_not_hide_home=True,
                           no_visible_dropdown=True, direct_fixed_and_saved_buttons=True,
                           selection_revokes_preview=True, active_selection_preserved=True,
                           large_library_scroll_keeps_stop_visible=True, relative_save_reload=True,
                           explicit_reanchor=True, new_origin_after_finished=True,
                           beyond_old_three_metre_limit=True, active_edit_blocked=True, undo_clear=True,
                           cue_in_proposal=True, checkpoint_keeps_absolute_remaining_targets=True,
                           missed_terminal_recovery_visible=True,arm_cue_accessible_without_editor=True,
                           upper_warning_nonblocking=True,upper_degradation_visible=True,
                           explicit_preview_and_fullscreen_stop=True, depth_hash_failure_falls_back_to_raw_left=True,
                           calls=list(spy.calls))
        except Exception:
            import traceback
            errors.append(traceback.format_exc())
        finally:
            for window in list(app.topLevelWidgets()):
                if isinstance(window, QMainWindow):window.close()

    QTimer.singleShot(200, inspect)
    run_dashboard(args, Pose(), Buffer(), snapshot, time.monotonic(), helpers={
        'PlanPlayback': None, 'read_image_bytes': read_image_bytes,
        'report_state': lambda *a, **k: {}, 'save_report': lambda *a: None, 'motion_client': spy,
        'display_settings_path': settings, 'display_control_dir': directory,
        'route_library_dir': directory/'routes'})
results['errors'] = errors
Path('/tmp/svt-touch-ui-result.json').write_text(json.dumps(results, ensure_ascii=False, indent=2))
print(json.dumps(results, ensure_ascii=False))
assert not errors, errors
