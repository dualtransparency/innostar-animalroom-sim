"""Real Qt asynchronous speech orchestration, using silent temporary processes.

The fake player only writes a receipt. No sound device, microphone, network,
robot client or control IPC is opened by these tests.
"""
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import wave
from types import SimpleNamespace

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))

from PySide6.QtCore import QProcess, QTimer
from PySide6.QtWidgets import QApplication
from engineer_voice import EngineerVoice


WORKER = r'''
import json, pathlib, sys, time
base=pathlib.Path(sys.argv[1])
for line in sys.stdin:
    request=json.loads(line)
    with (base/'requests.jsonl').open('a') as stream:
        stream.write(json.dumps(request,ensure_ascii=False)+'\n')
    mode=(base/'mode').read_text().strip()
    if mode=='delay':time.sleep(.25)
    if mode=='timeout':time.sleep(30)
    if mode=='malformed':print('{not json}',flush=True);continue
    if mode=='oversized':print('x'*70000,flush=True);continue
    if mode=='error':print(json.dumps({'id':request['id'],'error':'injected synthesis error'}),flush=True);continue
    path=base/'cache'/'sample.wav'
    if mode=='outside':path=base/'outside.wav'
    if mode=='wrong_type':path=None
    reply={'id':request['id'],'path':str(path) if path else None,'duration_s':.1,'synthesis_ms':2.}
    if mode=='stale':
        print(json.dumps({**reply,'id':'old-generation'}),flush=True)
        time.sleep(.15)
    print(json.dumps(reply),flush=True)
'''

PLAYER = r'''
import json,pathlib,sys,time
base=pathlib.Path(sys.argv[1])
with (base/'plays.jsonl').open('a') as stream:
    stream.write(json.dumps({'wav':sys.argv[-1]})+'\n')
delay=float((base/'player_delay').read_text())
time.sleep(delay)
'''


class Clock:
    def __init__(self):self.now=100.
    def __call__(self):return self.now
    def advance(self,seconds):self.now+=seconds


class EngineerVoiceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app=QApplication.instance() or QApplication([])

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='engineer-voice-offline-')
        self.directory=Path(self.temp.name)
        self.cache=self.directory/'cache';self.cache.mkdir()
        self.settings=self.directory/'voice.ini'
        self.mode('normal')
        (self.directory/'player_delay').write_text('.01')
        (self.directory/'worker.py').write_text(WORKER)
        (self.directory/'player.py').write_text(PLAYER)
        self.wav(self.cache/'sample.wav')
        self.wav(self.directory/'outside.wav')
        self.clock=Clock()
        self.voices=[]
        self.audio_guard=patch('engineer_voice.shutil.which',side_effect=AssertionError('Real audio lookup forbidden'))
        self.audio_guard.start()
        self.voice=self.make_voice()

    def tearDown(self):
        for voice in self.voices:
            voice.close()
            if voice._panel is not None:
                voice._panel.close();voice._panel.deleteLater()
            voice.deleteLater()
        self.pump(.03)
        self.audio_guard.stop()
        self.temp.cleanup()

    @staticmethod
    def wav(path):
        with wave.open(str(path),'wb') as stream:
            stream.setnchannels(1);stream.setsampwidth(2);stream.setframerate(22050)
            stream.writeframes(b'\0\0'*2205)

    def make_voice(self,**kwargs):
        defaults=dict(settings_path=self.settings,cache_dir=self.cache,clock=self.clock,
                      worker_command=[sys.executable,'-u',str(self.directory/'worker.py'),str(self.directory)],
                      player_command=[sys.executable,str(self.directory/'player.py'),str(self.directory)])
        defaults.update(kwargs)
        voice=EngineerVoice(**defaults);self.voices.append(voice)
        return voice

    def mode(self,value):
        (self.directory/'mode').write_text(value)

    def records(self,name):
        path=self.directory/(name+'.jsonl')
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []

    def pump(self,seconds=.03):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            self.app.processEvents();time.sleep(.002)

    def until(self,predicate,timeout=3.):
        end=time.monotonic()+timeout
        while not predicate() and time.monotonic()<end:self.pump(.01)
        self.assertTrue(predicate(),self.voice.status())

    def dispatch(self,key='test',**kwargs):
        self.assertTrue(self.voice.notify(key,**kwargs))
        self.voice._tick()

    def played(self,count=1):
        self.until(lambda:len(self.records('plays'))>=count)
        self.until(lambda:self.voice._current is None and self.voice.player is None)

    def test_constructor_and_panel_are_lazy_no_worker_or_audio(self):
        panel=self.voice.panel()
        self.assertIs(panel,self.voice.panel())
        self.assertIsNone(self.voice.worker)
        self.assertIsNone(self.voice.player)
        self.assertEqual(self.records('requests'),[])
        self.assertEqual(self.records('plays'),[])
        self.assertTrue(self.voice.status()['local_only'])

    def test_delayed_synthesis_does_not_block_qt_or_notify(self):
        self.mode('delay')
        ticks=[];timer=QTimer();timer.setInterval(10);timer.timeout.connect(lambda:ticks.append(1));timer.start()
        try:
            start=time.monotonic();self.dispatch()
            self.assertLess(time.monotonic()-start,.2)
            self.played()
            self.assertGreater(len(ticks),5)
            self.assertEqual(self.voice.status()['phase'],'ready')
            self.assertEqual(self.voice.status()['last_text'],'Dengo 语音播报已就绪。')
            self.assertEqual(self.voice.status()['synthesis_ms'],2.)
        finally:timer.stop()

    def test_details_never_enter_synthesizer_protocol(self):
        self.dispatch('planning_failed',details={'secret':'DO_NOT_SPEAK','reason':'raw traceback'})
        self.played()
        request=self.records('requests')[0]
        self.assertEqual(set(request),{'id','text'})
        self.assertNotIn('DO_NOT_SPEAK',json.dumps(request))
        self.assertNotIn('traceback',request['text'])

    def test_dynamic_door_slots_are_sanitized_before_synthesizer_protocol(self):
        self.dispatch('sim_door_open',context='simulation',run_id='run',
                      details={'source':'simulation','door_id':'D-1307',
                               'text':'DO_NOT_SPEAK','secret':'sk-secret'})
        self.played()
        request=self.records('requests')[0]
        self.assertEqual(set(request),{'id','text'})
        self.assertIn('一三零七房门',request['text'])
        self.assertNotIn('DO_NOT_SPEAK',request['text'])
        self.assertNotIn('sk-',request['text'])
        self.assertEqual(self.voice.status()['last_key'],'sim_door_open')
        self.assertEqual(self.voice.status()['completed_key'],'sim_door_open')

    def test_unverified_animal_visibility_never_starts_speech_worker(self):
        self.assertFalse(self.voice.notify('sim_animal_visible',context='simulation',
            details={'source':'simulation','candidate_visible':True}))
        self.voice._tick()
        self.assertIsNone(self.voice.worker)
        self.assertEqual(self.records('requests'),[])
        self.assertEqual(self.records('plays'),[])

    def test_status_without_physical_data_speaks_unavailable(self):
        self.voice.observe_physical_progress({}, {})
        self.assertTrue(self.voice.speak_status())
        self.played()
        self.assertIn('当前状态暂不可用',self.voice.status()['last_text'])
        self.assertEqual(self.voice.status()['error'],'')

    def test_status_uses_canonical_run_and_pause_clears_it(self):
        run=SimpleNamespace(run_id='engine-run',frame=lambda:{'base_pose':{'xyz':[0,0,0]}})
        status=dict(source='simulation',hardware_execution_eligible=False,state='running',
                    stage='navigate',elapsed_s=0.,progress=0.)
        self.voice.observe_simulation(run,status,run_id='ui-run')
        self.voice.speak_status()
        self.assertEqual(self.voice.queue.items[0].run_id,'ui-run')
        self.voice.notify('sim_paused',context='simulation',run_id='ui-run')
        self.assertEqual([e.key for e in self.voice.queue.items],['sim_paused'])

    def test_new_run_clears_old_summary_and_comment(self):
        details=dict(source='simulation',state='running',stage='navigate',
                     distance_m=2.,distance_complete=True,variant='continuing')
        self.voice._progress_source('simulation','old-run')
        for key in ('journey_summary','walking_comment'):
            self.voice.notify(key,context='simulation',run_id='old-run',details=details)
        self.voice._progress_source('simulation','new-run')
        self.assertEqual(self.voice.queue.items,[])

    def test_updates_setting_does_not_disable_critical_announcements(self):
        self.voice.set_progress_updates(False)
        self.assertFalse(self.make_voice().progress_updates)
        self.assertTrue(self.voice.notify('feedback_lost',context='physical',run_id='run'))
        self.assertTrue(self.voice.enabled)

    def test_state_transition_interrupts_playing_progress(self):
        (self.directory/'player_delay').write_text('30')
        self.dispatch('walking_comment',context='simulation',run_id='run',
                      details=dict(source='simulation',state='running',stage='navigate',variant='continuing'))
        self.until(lambda:len(self.records('plays'))==1)
        (self.directory/'player_delay').write_text('.01')
        self.voice.notify('sim_door_open',context='simulation',run_id='run')
        self.played(2)
        self.assertEqual(self.voice.status()['completed_key'],'sim_door_open')

    def test_next_activity_does_not_cut_off_current_activity_playback(self):
        (self.directory/'player_delay').write_text('.3')
        self.dispatch('sim_walking',context='simulation',run_id='run')
        self.until(lambda:len(self.records('plays'))==1)
        first=self.voice.player
        completed=[]
        self.voice.changed.connect(lambda state:completed.append(state.get('completed_key')))
        self.assertTrue(self.voice.notify('sim_door_open',context='simulation',run_id='run'))
        self.pump(.04)
        self.assertIs(self.voice.player,first)
        self.assertFalse(self.voice._discard_current)
        self.played(2)
        self.assertIn('sim_walking',completed)
        self.assertEqual(self.voice.status()['completed_key'],'sim_door_open')
        self.assertEqual(len(self.records('plays')),2)

    def test_activity_does_not_cancel_state_and_milestones_do_not_cancel_each_other(self):
        self.mode('delay')
        self.dispatch('sim_started',context='simulation',run_id='run')
        self.until(lambda:len(self.records('requests'))==1)
        for key in ('sim_door_open','sim_room_arrived','sim_cage_arrived'):
            self.assertTrue(self.voice.notify(key,context='simulation',run_id='run'))
        self.assertFalse(self.voice._discard_current)
        self.played(4)
        self.assertEqual(len(self.records('plays')),4)
        texts=[r['text'] for r in self.records('requests')]
        self.assertTrue(any('Dengo 开始执行任务' in text for text in texts))
        self.assertTrue(any('房间' in text for text in texts))
        self.assertTrue(any('笼位' in text for text in texts))

    def test_pause_interrupts_activity_playback_and_drops_queued_stage_messages(self):
        (self.directory/'player_delay').write_text('30')
        self.dispatch('sim_walking',context='simulation',run_id='run')
        self.until(lambda:len(self.records('plays'))==1)
        player_pid=self.voice.player.processId()
        self.voice.notify('sim_door_open',context='simulation',run_id='run')
        self.voice.notify('sim_cage_arrived',context='simulation',run_id='run')
        (self.directory/'player_delay').write_text('.01')
        self.voice.notify('sim_paused',context='simulation',run_id='run')
        self.played(2)
        self.assertFalse(Path(f'/proc/{player_pid}').exists())
        self.assertEqual(len(self.records('requests')),2)
        self.assertEqual(self.voice.status()['completed_key'],'sim_paused')
        self.assertEqual(self.voice.queue.items,[])

    def test_silence_during_synthesis_discards_late_reply(self):
        self.mode('delay');self.dispatch()
        self.until(lambda:len(self.records('requests'))==1)
        self.voice.silence()
        self.until(lambda:self.voice._pending_id is None and self.voice._current is None)
        self.assertEqual(self.records('plays'),[])
        self.assertEqual(self.voice.queue.items,[])
        self.mode('normal');self.dispatch('planning_ready')
        self.played()

    def test_resumed_state_retires_inflight_pause_despite_lower_priority(self):
        self.mode('delay')
        self.dispatch('obstacle_paused',context='physical',run_id='same-run')
        self.until(lambda:len(self.records('requests'))==1)
        self.assertTrue(self.voice.notify('obstacle_resuming',context='physical',run_id='same-run'))
        self.until(lambda:len(self.records('requests'))==2)
        self.played()
        self.assertEqual(len(self.records('plays')),1)
        self.assertIn('继续原任务',self.voice.status()['last_text'])

    def test_critical_warning_preempts_current_routine_playback(self):
        (self.directory/'player_delay').write_text('30')
        self.dispatch('planning_ready',context='planning',run_id='draft')
        self.until(lambda:len(self.records('plays'))==1)
        player_pid=self.voice.player.processId()
        (self.directory/'player_delay').write_text('.01')
        self.assertTrue(self.voice.notify('feedback_lost',context='physical',run_id='active'))
        self.played(2)
        self.assertFalse(Path(f'/proc/{player_pid}').exists())
        self.assertIn('执行反馈中断',self.voice.status()['last_text'])

    def test_disable_cancels_playback_rejects_new_events_and_persists(self):
        (self.directory/'player_delay').write_text('30')
        self.dispatch();self.until(lambda:len(self.records('plays'))==1)
        player_pid=self.voice.player.processId()
        self.voice.set_enabled(False)
        self.until(lambda:self.voice.player is None and self.voice._current is None)
        self.assertFalse(Path(f'/proc/{player_pid}').exists())
        self.assertFalse(self.voice.notify('planning_ready'))
        self.assertEqual(self.voice.queue.items,[])
        second=self.make_voice()
        self.assertFalse(second.enabled)

    def test_zero_volume_mutes_and_saved_volume_restores(self):
        self.voice.set_volume(0)
        self.assertFalse(self.voice.notify('test'))
        self.assertIsNone(self.voice.worker)
        self.voice.set_volume(63)
        self.assertEqual(self.make_voice().volume,63)

    def test_welfare_suppresses_routine_but_allows_warning_and_explicit_test(self):
        self.voice.set_media_busy(True)
        self.assertFalse(self.voice.notify('planning_ready'))
        self.assertTrue(self.voice.notify('test'))
        self.voice.silence()
        self.dispatch('stop_unconfirmed',context='physical',run_id='a')
        self.played()
        self.assertIn('停止状态未确认',self.voice.status()['last_text'])

    def test_entering_welfare_discards_inflight_routine_and_queued_low_priority(self):
        self.mode('delay');self.dispatch('planning_ready')
        self.until(lambda:len(self.records('requests'))==1)
        self.voice.notify('agent_ready',context='planning',run_id='other')
        self.voice.set_media_busy(True)
        self.until(lambda:self.voice._pending_id is None and self.voice._current is None)
        self.assertEqual(self.records('plays'),[])
        self.assertEqual(self.voice.queue.items,[])

    def test_unknown_reply_id_is_ignored_then_valid_reply_plays_once(self):
        self.mode('stale');self.dispatch()
        self.until(lambda:len(self.records('requests'))==1)
        self.pump(.04)
        self.assertEqual(self.records('plays'),[])
        self.assertIsNotNone(self.voice._pending_id)
        self.played()
        self.assertEqual(len(self.records('plays')),1)

    def test_expired_event_reply_is_never_played(self):
        self.mode('delay');self.dispatch('planning_started')
        self.until(lambda:len(self.records('requests'))==1)
        self.clock.advance(6.)
        self.until(lambda:self.voice._pending_id is None and self.voice._current is None)
        self.assertEqual(self.records('plays'),[])

    def test_synthesis_timeout_kills_own_worker_and_next_event_can_recover(self):
        self.mode('timeout');self.dispatch()
        self.until(lambda:len(self.records('requests'))==1)
        worker_pid=self.voice.worker.processId()
        self.clock.advance(9.);self.voice._tick()
        self.until(lambda:self.voice.worker is None)
        self.assertFalse(Path(f'/proc/{worker_pid}').exists())
        self.assertIsNone(self.voice._current)
        self.assertIsNone(self.voice._pending_id)
        self.assertIn('timed out',self.voice.status()['error'])
        self.mode('normal');self.dispatch('planning_ready');self.played()

    def test_invalid_json_and_oversized_reply_fail_without_hanging(self):
        for mode in ('malformed','oversized'):
            with self.subTest(mode=mode):
                self.mode(mode);self.clock.advance(8.)
                self.dispatch()
                self.until(lambda:self.voice.status()['phase']=='unavailable')
                self.until(lambda:self.voice.worker is None)
                self.assertIsNone(self.voice._current)
                self.assertIsNone(self.voice._pending_id)
                self.assertEqual(self.records('plays'),[])

    def test_invalid_wav_reply_is_contained_and_does_not_stick_current_event(self):
        for mode in ('outside','wrong_type'):
            with self.subTest(mode=mode):
                self.mode(mode);self.clock.advance(8.);self.dispatch()
                self.until(lambda:self.voice.status()['phase']=='unavailable')
                self.assertIsNone(self.voice._current)
                self.assertIsNone(self.voice._pending_id)
                self.assertEqual(self.records('plays'),[])
        self.mode('normal');self.dispatch('planning_ready');self.played()

    def test_worker_error_is_visible_and_next_event_still_works(self):
        self.mode('error');self.dispatch()
        self.until(lambda:self.voice.status()['phase']=='unavailable')
        self.assertIn('injected synthesis error',self.voice.status()['error'])
        self.mode('normal');self.dispatch('planning_ready');self.played()

    def test_missing_worker_never_looks_up_real_audio(self):
        voice=self.make_voice(worker_command=['/no-such-speech-python'])
        self.assertTrue(voice.notify('test'));voice._tick()
        self.assertEqual(voice.status()['phase'],'unavailable')
        self.assertIsNone(voice.worker)
        self.assertIsNone(voice._current)

    def test_failed_player_start_is_contained(self):
        self.voice.player_command=['/no-such-fake-player']
        self.dispatch()
        self.until(lambda:self.voice.status()['phase']=='unavailable')
        self.assertIsNone(self.voice.player)
        self.assertIsNone(self.voice._current)

    def test_playback_timeout_reaps_player_without_blocking_future_events(self):
        (self.directory/'player_delay').write_text('30')
        self.dispatch();self.until(lambda:len(self.records('plays'))==1)
        player_pid=self.voice.player.processId()
        self.clock.advance(24.);self.voice._tick()
        self.until(lambda:self.voice.player is None)
        self.assertFalse(Path(f'/proc/{player_pid}').exists())
        self.assertIsNone(self.voice._current)
        self.assertIn('timed out',self.voice.status()['error'])
        (self.directory/'player_delay').write_text('.01')
        self.dispatch('planning_ready');self.played(2)

    def test_close_reaps_only_owned_processes_and_prevents_new_requests(self):
        self.mode('delay');self.dispatch()
        self.until(lambda:self.voice.worker is not None and self.voice.worker.state()==QProcess.ProcessState.Running)
        worker_pid=self.voice.worker.processId()
        self.voice.close();self.pump(.03)
        self.assertFalse(Path(f'/proc/{worker_pid}').exists())
        self.assertIsNone(self.voice.worker)
        self.assertIsNone(self.voice.player)
        self.assertFalse(self.voice.timer.isActive())
        self.assertFalse(self.voice.notify('planning_ready'))
        self.assertTrue(self.voice.status()['closed'])
        self.voice.close()


if __name__=='__main__':
    unittest.main()
