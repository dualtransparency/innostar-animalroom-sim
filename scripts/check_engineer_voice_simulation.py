#!/usr/bin/env python3
"""Visible, audible simulation-only acceptance check; no physical client.

Opens the production MuJoCo scene/planner/UI and leaves the completed simulation
visible. Only this explicitly invoked checker starts a simulated task. Normal
Studio startup continues to require operator action.
"""
import fcntl
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_ROOT = ROOT/'log/engineer_speech_workflow'
OUTPUT = OUTPUT_ROOT/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
TARGET = 'OBS-1307-L-U-1'
EXPECTED_FLOW = {
    'sim_started', 'sim_paused', 'sim_resumed', 'sim_completed',
    'sim_walking', 'sim_door_open', 'sim_door_close', 'sim_room_arrived',
    'sim_cage_arrived', 'sim_gesture', 'sim_observing',
    'journey_progress', 'journey_summary', 'walking_comment', 'robot_status',
}


def main():
    OUTPUT.mkdir(parents=True,exist_ok=False)
    lock = open(Path(os.environ.get('XDG_RUNTIME_DIR',f'/run/user/{os.getuid()}'))/'svtrobo-twin-viewer.lock','a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    (OUTPUT_ROOT/'latest.txt').write_text(str(OUTPUT)+'\n')
    print(json.dumps({'output_dir':str(OUTPUT)}),flush=True)
    from PySide6.QtCore import QTimer
    import digital_twin_viewer as viewer
    import twin_dashboard
    from animalroom_mission import plan_inspection
    from engineer_voice import EngineerVoice
    started=time.monotonic()
    trace={'kind':'visible_simulation_workflow_speech_check','physical_client_constructed':False,
           'physical_commands_sent':False,'events':[],'speech':[],
           'playback_receipts':[],'transitions':[],'camera_preview_checks':[],
           'expected_flow_keys':sorted(EXPECTED_FLOW)}
    original=twin_dashboard.run_dashboard

    class TestVoice(EngineerVoice):
        def __init__(self,parent,**unused):
            super().__init__(parent,settings_path=OUTPUT/'test-voice.ini',enabled_default=True)
            self.set_enabled(True);self.set_volume(100)
            self.changed.connect(self.record)
        def record(self,state):
            if state['phase']=='speaking' or state.get('error'):
                event=self._current
                record=dict(t=round(time.monotonic()-started,3),**state)
                record['key']=state.get('last_key') or (event.key if event else None)
                trace['speech'].append(record)
                print(json.dumps({'speech':record},ensure_ascii=False),flush=True)
        def _player_finished(self,process,code):
            event=self._current
            if process is self.player and event is not None:
                receipt=dict(t=round(time.monotonic()-started,3),key=event.key,
                             text=event.text,exit_code=code,
                             cancelled=bool(self._discard_current),
                             completed=code==0 and not self._discard_current)
                trace['playback_receipts'].append(receipt)
                print(json.dumps({'playback_receipt':receipt},ensure_ascii=False),flush=True)
            return super()._player_finished(process,code)
        def notify(self,key,**fields):
            assert fields.get('context') != 'physical','No physical events permitted in this check'
            trace['events'].append(dict(t=round(time.monotonic()-started,3),key=key,**fields))
            return super().notify(key,**fields)

    def planner(scenario,target,**kwargs):
        assert scenario=='dog' and target==TARGET
        return plan_inspection(scenario,target,speed=.25,dwell_s=10.,gesture=True,**kwargs)

    def ready(window):
        assert window.trial_client is None
        facility=window.facility
        phase=['loading'];due=[0.];last=[None];completed=[False];status_read=[False]
        timer=QTimer(window);timer.setInterval(100)
        window._voice_simulation_check_timer=timer
        def camera_preview(enabled, *, persist=False):
            before=facility.run.status() if facility.run else None
            window.set_camera_preview(enabled,persist=persist)
            assert window.camera_preview_enabled is enabled
            assert window.camera_preview_toggle.isChecked() is enabled
            after=facility.run.status() if facility.run else None
            assert before==after,'Camera preview changed the mission'
            assert window.trial_client is None
            trace['camera_preview_checks'].append(dict(enabled=enabled,
                mission_unchanged=before==after,physical_client_absent=True,
                t=round(time.monotonic()-started,3)))
        def finish(error=None):
            timer.stop()
            if completed[0]:return
            completed[0]=True
            if error and facility.run:
                facility.stop()  # Only simulation; trial_client remains None.
            trace.update(passed=error is None,error=error,elapsed_wall_s=round(time.monotonic()-started,3),
                         status=facility.run.status() if facility.run else None,
                         voice=window.engineer_voice.status(),
                         physical_client_absent=window.trial_client is None,
                         voice_integration_error=window.engineer_voice_error)
            trace['completed_speech_keys']=sorted({s['key'] for s in trace['playback_receipts'] if s['completed']})
            trace['workflow_events']=[e for e in trace['events'] if e['key'] in EXPECTED_FLOW or
                                      e['key'] in ('sim_animal_visible','sim_animal_unconfirmed')]
            if facility.plan:
                trace['plan_summary']={key:facility.plan[key] for key in ('scenario','distance_m','duration_s','plan_hash')}
            trace['journey_snapshot']=window.engineer_voice.sim_progress.snapshot()
            trace['display_travelled_m']=facility.travelled_m
            trace['camera_preview_enabled']=window.camera_preview_enabled
            (OUTPUT/'result.json').write_text(json.dumps(trace,ensure_ascii=False,indent=2)+'\n')
            window.grab().save(str(OUTPUT/'completed.png'))
            print(json.dumps({'finished':trace['passed'],'error':error,'status':trace['status']},ensure_ascii=False),flush=True)
        def tick():
            try:
                now=time.monotonic()
                assert window.trial_client is None and not facility.execution.active
                if now-started>280:raise TimeoutError('Simulation/speech check timed out')
                state=facility.run.status() if facility.run else {}
                stamp=(state.get('state'),state.get('stage'),state.get('stage_index'))
                if stamp!=last[0]:
                    last[0]=stamp
                    trace['transitions'].append(dict(t=round(now-started,3),**state))
                    print(json.dumps({'simulation':stamp,'elapsed':state.get('elapsed_s')},ensure_ascii=False),flush=True)
                if phase[0]=='loading' and facility.pose is not None and not facility.busy:
                    room=facility.panel.room_combo.findData('1307')
                    if room>=0:facility.panel.room_combo.setCurrentIndex(room)
                    target=facility.panel.target_combo.findData(TARGET)
                    if target>=0:facility.panel.target_combo.setCurrentIndex(target)
                    facility.prepare(TARGET);phase[0]='planning'
                elif phase[0]=='planning' and not facility.busy and facility.plan:
                    due[0]=now+3.5;phase[0]='plan_ready'
                elif phase[0]=='plan_ready' and now>=due[0]:
                    camera_preview(False)
                    facility.start();assert facility.run is not None;phase[0]='running'
                elif (phase[0]=='running' and state.get('elapsed_s',0)>=12. and
                      any(s['key']=='sim_walking' and s['completed'] for s in trace['playback_receipts'])):
                    facility.toggle_pause();assert facility.run.status()['state']=='paused'
                    due[0]=now+10.;phase[0]='paused'
                    window.grab().save(str(OUTPUT/'paused.png'))
                elif phase[0]=='paused' and not status_read[0] and now>=due[0]-7.:
                    camera_preview(True)
                    window.engineer_voice.status_button.click()
                    status_read[0]=True
                elif phase[0]=='paused' and now>=due[0]:
                    camera_preview(False)
                    facility.toggle_pause();assert facility.run.status()['state']=='running'
                    phase[0]='resumed'
                elif phase[0]=='resumed' and state.get('state')=='completed':
                    due[0]=now+1.;phase[0]='completed'
                elif (phase[0]=='completed' and now>=due[0] and
                      window.engineer_voice.status()['phase']=='ready' and
                      not window.engineer_voice.queue.items and
                      window.engineer_voice.player is None):
                    assert not window.engineer_voice_error,window.engineer_voice_error
                    assert not any(s.get('error') for s in trace['speech']),trace['speech']
                    heard=[s['text'] for s in trace['playback_receipts'] if s['completed']]
                    assert all('仿真' not in s and '真机' not in s for s in heard),heard
                    assert any('Dengo' in s for s in heard),'Dengo introduction missing'
                    emitted={e['key'] for e in trace['events']}
                    spoken={s['key'] for s in trace['playback_receipts'] if s['completed']}
                    assert EXPECTED_FLOW <= emitted,('Workflow event missing',sorted(EXPECTED_FLOW-emitted))
                    assert EXPECTED_FLOW <= spoken,('Workflow playback incomplete',sorted(EXPECTED_FLOW-spoken))
                    if 'sim_animal_visible' in emitted:
                        assert 'sim_animal_visible' in spoken,'Visible-animal announcement did not finish'
                    journey=window.engineer_voice.sim_progress.snapshot()
                    assert journey['distance_complete'],journey
                    assert abs(journey['distance_m']-facility.travelled_m)<.01,(journey,facility.travelled_m)
                    trace['animal_visibility']={
                        'announced_visible':'sim_animal_visible' in emitted,
                        'events':[e for e in trace['events'] if e['key'] in
                                  ('sim_animal_visible','sim_animal_unconfirmed')],
                        'physical_detection_claimed':False,
                    }
                    camera_preview(False,persist=True)
                    assert [c['enabled'] for c in trace['camera_preview_checks']]==[False,True,False,False]
                    finish()
                if facility.display_error:raise RuntimeError(facility.display_error)
                if getattr(facility,'_voice_narration_error',None):
                    raise RuntimeError(facility._voice_narration_error)
            except Exception as exc:
                finish(type(exc).__name__+': '+str(exc))
        timer.timeout.connect(tick);timer.start()

    def dashboard(*args,**kwargs):
        helpers=kwargs['helpers']
        assert helpers.get('motion_client','unexpected') is None
        helpers.update(engineer_voice_factory=TestVoice,on_window_ready=ready,
                       facility_planner=planner,facility_results=OUTPUT/'mission')
        return original(*args,**kwargs)

    with (patch('twin_dashboard.run_dashboard',dashboard),
          patch('twin_motion_client.MotionPlanClient.__init__',
                side_effect=AssertionError('Physical client forbidden during simulation check'))):
        return viewer.main(['--simulation-only','--windowed','--scenario','dog',
                            '--report',str(OUTPUT/'desktop_report.json')])


if __name__=='__main__':
    raise SystemExit(main())
