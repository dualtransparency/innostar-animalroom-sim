#!/usr/bin/env python3
"""Check Welfare integration against the real dashboard with isolated fixtures."""
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import traceback
from types import SimpleNamespace as NS
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
from PySide6.QtCore import QTimer
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication, QScrollArea
from facility_dashboard_ui_check import Pose, Buffer, FacilityPose, SpyClient
from animalroom_mission import plan_inspection
from test_welfare_media_ui import FakeBackend
from twin_dashboard import run_dashboard


def main():
    app = QApplication.instance() or QApplication([])
    errors, reports = [], []
    spy = SpyClient()
    screenshots = Path(os.environ.get('WELFARE_CHECK_OUTPUT', '/tmp/dengo-welfare-ui-check'))
    screenshots.mkdir(parents=True, exist_ok=True)

    def pump(duration=.05):
        until = time.monotonic()+duration
        while time.monotonic()<until:
            app.processEvents()
            time.sleep(.005)

    def wait_for(predicate):
        until = time.monotonic()+8
        while not predicate() and time.monotonic()<until:
            pump()
        assert predicate(), 'Fixture did not finish loading'

    with tempfile.TemporaryDirectory(prefix='welfare-dashboard-') as tmp:
        directory = Path(tmp)
        mapping = directory/'mapping.json'
        mapping.write_text('{}')
        digest = hashlib.sha256(b'{}').hexdigest()

        def snapshot(*args):
            return dict(schema_version=1, kind='digital_twin_snapshot',
                captured_monotonic_ns=time.monotonic_ns(), boot_id='welfare-offline',
                modalities={}, joint_positions_rad_m={}, mapping_sha256=digest,
                base_pose={'valid':True, 'source_stamp_ns':time.monotonic_ns(),
                           'xyz':[0.,0.,0.], 'quaternion_wxyz':[1.,0.,0.,0.],
                           'identity':{'boot_id':'welfare-offline', 'session_id':'fake', 'calibration_id':'fake'}})

        def inspect(w):
            try:
                assert w.welfare is not None, w.welfare_error
                assert w.facility.tab_index==3 and w.welfare_tab_index==6
                w.resize(1280, 800)
                w.nav_buttons[4].click()
                pump()
                assert w.tabs.currentIndex()==w.welfare_tab_index
                assert w.nav_buttons[4].isChecked()
                assert w.welfare.backend is None and not w.welfare.is_playing
                assert w.welfare.transport.isVisible()
                assert not w.welfare.isAncestorOf(w.welfare.transport)
                page = w.tabs.widget(w.welfare_tab_index)
                scroll = page.findChild(QScrollArea)
                assert scroll is not None and scroll.verticalScrollBar().maximum()>0
                before = len(spy.calls)
                w.set_mode('sim')
                w.compiled_key=('fixture-preview','unchanged')
                w.await_preview_render=('fixture-pending','unchanged')
                w.welfare.track.setCurrentIndex(w.welfare.track.findData('V06'))
                w.welfare.start_button.click()
                assert w.welfare.is_playing
                assert w.welfare_display_active and not w.display_active
                assert w.pages.currentWidget() is w.welfare.presentation
                assert w.mode=='sim' and w.compiled_key==('fixture-preview','unchanged')
                assert w.await_preview_render==('fixture-pending','unchanged')
                assert w.welfare.animal_display is None
                assert not w.welfare.session.active['choice_observed']
                w.welfare.backend.frame.emit(QImage(str(ROOT/'assets/welfare/media/S01.jpg')))
                w.welfare.backend.position.emit(10000)
                w.welfare.backend.audio_level.emit(-23.)
                w.welfare.backend.status_changed.emit('Playing')
                w.welfare._tick()
                pump()
                assert not w.welfare.presentation.controls.isVisible()
                before_surface_size = w.welfare.presentation.surface.size()
                w.welfare.presentation.show_controls()
                pump()
                assert w.welfare.presentation.stop_button.isVisible()
                assert w.welfare.presentation.surface.size()==before_surface_size
                assert '00:10' in w.welfare.presentation.time_label.text()
                w.grab().save(str(screenshots/'welfare_media_fullscreen.png'))
                w.set_welfare_presentation(False)
                assert w.mode=='sim' and w.compiled_key==('fixture-preview','unchanged')
                assert w.await_preview_render==('fixture-pending','unchanged')
                w.await_preview_render=None;w.compiled_key=None
                assert not w.welfare_display_active
                assert w.pages.currentIndex()==0
                scroll.verticalScrollBar().setValue(scroll.verticalScrollBar().maximum())
                assert w.welfare.stop_button.isVisible(), 'Stop button scrolled away'
                w.nav_buttons[0].click()
                pump()
                assert not w.welfare.is_playing
                assert w.welfare.preview.image.isNull()
                assert not any(c in ('prepare','execute','stop') for c in spy.calls[before:])
                w.facility.select_scene('dog')
                wait_for(lambda:w.facility.pose is not None and not w.facility.busy)
                w.facility.panel.plan_button.click()
                wait_for(lambda:w.facility.plan is not None and not w.facility.busy)
                w.facility.start()
                mission=w.facility.run
                assert mission is not None
                w.facility.toggle_pause()
                assert mission.status()['state']=='paused'
                before = len(spy.calls)
                w.nav_buttons[4].click()
                pump()
                assert w.tabs.currentIndex()==w.welfare_tab_index
                assert w.nav_buttons[4].isChecked()
                assert w.facility.active and w.facility.scenario=='dog'
                w.set_presentation(True, persist=False)
                w.set_presentation(False, persist=False)
                assert w.facility.active
                w.welfare.start_program('quiet_recovery')
                assert w.welfare_display_active and w.welfare.is_busy
                assert not w.welfare.is_playing
                assert w.facility.run is mission and mission.status()['state']=='paused'
                w.welfare.presentation.exit_button.click()
                assert not w.welfare_display_active and not w.welfare.is_busy
                assert w.facility.run is mission and mission.status()['state']=='paused'
                assert w.welfare.program.status()['phase']=='cancelled'
                w.nav_buttons[1].click()
                assert w.tabs.currentIndex()==w.facility.data_tab_index
                assert not w.nav_buttons[4].isChecked()
                w.nav_buttons[4].click()
                scroll.verticalScrollBar().setValue(0)
                pump()
                w.resize(1400,900);pump()
                w.grab().save(str(screenshots/'welfare_dashboard.png'))
                assert not any(c in ('prepare','execute','stop') for c in spy.calls[before:])
                # Even a failing optional player cleanup must release existing clients.
                w.welfare.close_player()
                w.welfare.close_player=lambda: (_ for _ in ()).throw(RuntimeError('injected cleanup failure'))
            except Exception:
                errors.append(traceback.format_exc())
            finally:
                w.close()

        args = NS(duration_s=15., mapping=mapping, telemetry_dir=directory, rate_hz=10,
                  plan=None, report=None, screenshot=None, windowed=True,
                  display_mode=False, scenario='studio', welfare=False)
        with patch('twin_motion_client.MotionPlanClient', side_effect=AssertionError('Physical client constructed')):
            run_dashboard(args, Pose(), Buffer(), snapshot, time.monotonic(), helpers={
                'PlanPlayback':None, 'read_image_bytes':lambda *args:b'',
                'report_state':lambda *args, **kw:{}, 'save_report':lambda _,r:reports.append(r),
                'motion_client':spy, 'facility_loader':FacilityPose,
                'facility_planner':lambda name,target,**kw:plan_inspection(name,target,speed=.25,dwell_s=1.,**kw),
                'facility_results':directory/'missions', 'welfare_state_dir':directory/'welfare',
                'welfare_backend_factory':FakeBackend, 'display_settings_path':directory/'display.ini',
                'display_control_dir':directory, 'route_library_dir':directory/'routes',
                'on_window_ready':inspect})
        assert reports, 'Existing shutdown/report path skipped'
        assert reports[-1]['welfare_player']['error']=='Player shutdown: injected cleanup failure'
    result = {'passed':not errors, 'errors':errors, 'physical_execution_requested':False,
              'audio_device_opened':False, 'checks':['navigation','fixed_stop_footer',
              'no_motion_coupling','integrated_media_fullscreen','decoder_status_visible',
              'fullscreen_preserves_preview_and_mission','cleanup_isolation']}
    (screenshots/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
    assert not errors, errors


if __name__=='__main__':
    main()
