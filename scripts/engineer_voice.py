"""Optional, asynchronous Mandarin engineering announcements for Studio.

Consumes events and existing snapshots. No robot client, control file writes,
network, microphone, or hardware-command interface. Failure stays in this panel.
"""
from functools import wraps
import json
import math
from pathlib import Path
import shutil
import time
import wave

from PySide6.QtCore import QObject, QProcess, QSettings, QTimer, Signal
from PySide6.QtWidgets import (QCheckBox, QHBoxLayout, QLabel, QPushButton,
                               QSpinBox, QVBoxLayout, QWidget)

from engineer_speech_events import AnnouncementQueue, SpeechTransitions, announcement, INTERRUPTING
from engineer_speech_progress import ProgressNarrator
from engineer_physical_narration import PhysicalNarrator

ROOT = Path(__file__).resolve().parents[1]


def isolated(method):
    """Speech must never interrupt the caller's planning or control update."""
    @wraps(method)
    def call(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        except Exception as exc:
            self._fail(type(exc).__name__+': '+str(exc)[:180])
            return False
    return call


class EngineerVoice(QObject):
    changed = Signal(dict)

    def __init__(self, parent=None, *, settings_path=None, enabled_default=True,
                 worker_command=None, player_command=None, cache_dir=None,
                 clock=time.monotonic):
        super().__init__(parent)
        self.clock = clock
        self.settings = QSettings(str(settings_path or Path.home()/'.config/dengo/engineer-voice.ini'),
                                  QSettings.Format.IniFormat)
        self.enabled = self.settings.value('enabled', enabled_default, type=bool)
        self.volume = max(0,min(100,self.settings.value('volume',100,type=int)))
        self.worker_command = list(worker_command or [
            str(Path.home()/'.local/share/dengo/speech-tools/bin/python'),
            '-u',str(ROOT/'scripts/engineer_speech_worker.py')])
        self.player_command = list(player_command) if player_command else None
        self.cache_dir = Path(cache_dir or Path.home()/'.cache/dengo/speech').resolve()
        self.queue = AnnouncementQueue(clock=clock)
        try:
            boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        except OSError:
            boot_id = None
        self.transitions = SpeechTransitions(clock=clock,boot_id=boot_id)
        self.sim_progress = ProgressNarrator(clock=clock)
        self.physical_progress = PhysicalNarrator(clock=clock,boot_id=boot_id)
        self.progress_updates = self.settings.value('progress_updates',True,type=bool)
        self._progress_context = None
        self._progress_identity = None
        self._progress_run_id = ''
        self.worker = self.player = None
        self._current = None
        self._discard_current = False
        self._request_id = 0
        self._pending_id = None
        self._deadline = 0.
        self._play_deadline = 0.
        self._buffer = bytearray()
        self._phase = 'ready'
        self._error = ''
        self._last_text = ''
        self._last_key = ''
        self._completed_key = ''
        self._last_synthesis_ms = None
        self._media_busy = False
        self._closed = False
        self._panel = None
        self._last_signature = None
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._tick)
        self.timer.start()

    def panel(self):
        if self._panel is not None:
            return self._panel
        self._panel = QWidget()
        self._panel.setObjectName('engineerVoicePanel')
        layout = QVBoxLayout(self._panel)
        layout.setContentsMargins(8,5,8,5)
        layout.setSpacing(3)
        row = QHBoxLayout()
        self.toggle = QCheckBox('Engineer voice · 中文')
        self.toggle.setChecked(self.enabled)
        self.toggle.toggled.connect(self.set_enabled)
        row.addWidget(self.toggle,1)
        self.volume_control = QSpinBox()
        self.volume_control.setRange(0,100)
        self.volume_control.setSuffix('%')
        self.volume_control.setValue(self.volume)
        self.volume_control.setToolTip('Speech stream volume; system volume is unchanged')
        self.volume_control.valueChanged.connect(self.set_volume)
        row.addWidget(self.volume_control)
        self.test_button = QPushButton('Test')
        self.test_button.clicked.connect(lambda:self.notify('test'))
        self.test_button.setToolTip('Speak one test sentence; no robot movement')
        row.addWidget(self.test_button)
        self.stop_button = QPushButton('Silence')
        self.stop_button.clicked.connect(self.silence)
        self.stop_button.setToolTip('Cancel speech only; does not stop the robot')
        row.addWidget(self.stop_button)
        layout.addLayout(row)
        updates_row = QHBoxLayout()
        self.updates_toggle = QCheckBox('Progress & conversation')
        self.updates_toggle.setChecked(self.progress_updates)
        self.updates_toggle.toggled.connect(self.set_progress_updates)
        self.updates_toggle.setToolTip('Occasional distance updates and short walking commentary')
        updates_row.addWidget(self.updates_toggle,1)
        self.status_button = QPushButton('Status')
        self.status_button.setToolTip('Read the current task state and available trip estimate; no robot commands')
        self.status_button.clicked.connect(self.speak_status)
        updates_row.addWidget(self.status_button)
        layout.addLayout(updates_row)
        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        self.status_label.setStyleSheet('color:#6C5B50;font-size:11px;')
        layout.addWidget(self.status_label)
        self._last_signature = None
        self._refresh_panel()
        return self._panel

    @isolated
    def set_enabled(self, enabled):
        self.enabled = bool(enabled)
        self.settings.setValue('enabled',self.enabled)
        self.settings.sync()
        if not self.enabled:
            self.silence()
        self._refresh_panel()

    @isolated
    def set_volume(self, volume):
        self.volume = max(0,min(100,int(volume)))
        self.settings.setValue('volume',self.volume)
        self.settings.sync()
        if not self.volume:
            self.silence()
        self._refresh_panel()

    @isolated
    def set_media_busy(self, busy):
        busy = bool(busy)
        if busy and not self._media_busy:
            self.queue.items = [e for e in self.queue.items if e.priority >= 90]
            if self._current and self._current.priority < 90:
                self._cancel_current()
        self._media_busy = busy
        self._refresh_panel()

    @isolated
    def notify(self, event_key, *, context='system', run_id='', details=None):
        # Only enum/ID slots in explicit simulation templates are accepted;
        # free model output, paths and raw error text never enter TTS.
        event = announcement(event_key,context=context,run_id=run_id,now=self.clock(),details=details)
        return self._submit(event)

    @isolated
    def observe_motion(self, view):
        for event in self.transitions.observe_motion(view):
            self._submit(event)

    @isolated
    def observe_facility(self, status):
        if isinstance(status,dict) and status.get('run_id'):
            self._progress_source('physical',str(status['run_id']))
        for event in self.transitions.observe_facility(status):
            self._submit(event)

    @isolated
    def set_progress_updates(self, enabled):
        self.progress_updates = bool(enabled)
        self.settings.setValue('progress_updates',self.progress_updates)
        self.settings.sync()
        if not self.progress_updates:
            self._clear_progress()
        self._refresh_panel()

    def _clear_progress(self):
        self.queue.items = [e for e in self.queue.items if e.channel not in ('progress','journey_summary')]
        if self._current and self._current.channel in ('progress','journey_summary'):
            self._cancel_current()

    def _progress_source(self, context, run_id):
        identity = (context,run_id)
        if self._progress_identity != identity:
            self._clear_progress()
        self._progress_identity = identity
        self._progress_context = context
        self._progress_run_id = run_id

    @isolated
    def observe_simulation(self, run, status, *, run_id=''):
        self._progress_source('simulation',run_id or str(getattr(run,'run_id','')))
        for event in self.sim_progress.observe_simulation(run,status):
            if self.progress_updates:
                self.notify(event['key'],context='simulation',run_id=run_id or event['run_id'],
                            details=event['details'])

    @isolated
    def observe_physical_progress(self, view, odom):
        events = self.physical_progress.observe(view,odom)
        self._progress_source('physical',self.physical_progress.snapshot().get('run_id',''))
        for event in events:
            if self.progress_updates:
                self.notify(event['key'],context='physical',run_id=event['run_id'],details=event['details'])

    @isolated
    def speak_status(self):
        context = self._progress_context or 'simulation'
        narrator = self.physical_progress if context == 'physical' else self.sim_progress
        details = narrator.snapshot()
        details['source'] = context
        age = details.get('age_s')
        if (type(age) not in (int,float) or not math.isfinite(age) or
                not 0 <= age <= (.5 if context == 'physical' else 2.) or
                context == 'physical' and details.get('run_id') != self._progress_run_id):
            details['available'] = False
        return self.notify('robot_status',context=context,run_id=self._progress_run_id,details=details)

    def _submit(self, event):
        if (self._closed or not self.enabled or not self.volume or event is None or
                (self._media_busy and event.priority < 90 and event.key != 'test')):
            return False
        if not self.queue.offer(event):
            return False
        self._error = ''
        current = self._current
        clears_alert = event.key in {'stop_confirmed','execution_finished','execution_aborted',
                                     'facility_completed','facility_cancelled'}
        same_run = bool(current and event.context == current.context and
                        (event.run_id == current.run_id or not current.run_id))
        interrupt = bool(current and ((event.priority >= 90 and current.priority < 90) or
                         (same_run and current.channel == 'progress' and
                          event.channel in ('state','activity','milestone','journey_summary')) or
                         (same_run and event.key in INTERRUPTING and
                          (current.priority < 90 or event.priority >= 90 or clears_alert)) or
                         (same_run and event.channel == current.channel and event.channel != 'milestone' and
                          event.key != current.key and
                          (current.priority < 90 or event.priority >= 90 or clears_alert) and
                          not (event.channel == 'activity' and self.player is not None))))
        if interrupt:
            self._cancel_current()
        self._refresh_panel()
        return True

    def _cancel_current(self):
        self._discard_current = True
        if self.player is not None:
            self.player.kill()
        # A synthesis already in flight can finish without blocking; its reply
        # is discarded. It has a bounded timeout and can never replay old speech.
        if self._pending_id is None and self.player is None:
            self._current = None

    @isolated
    def silence(self):
        self.queue.clear()
        self._cancel_current()
        self._phase = 'ready'
        self._refresh_panel()

    @isolated
    def _tick(self):
        if self._closed:
            return
        if self.player is not None and self.clock() > self._play_deadline:
            self.player.kill()
            self._discard_current = True
            self._fail('Audio playback timed out')
            return
        if self._pending_id is not None and self.clock() > self._deadline:
            self._fail('Speech synthesis timed out')
            if self.worker is not None:
                self.worker.kill()
            return
        if self._current is not None or self._pending_id is not None or self.player is not None:
            return
        if not self.enabled or not self.volume:
            self.queue.clear()
            return
        event = self.queue.take()
        if event is None:
            return
        if self._media_busy and event.priority < 90 and event.key != 'test':
            return
        self._current = event
        self._discard_current = False
        self._phase = 'synthesizing'
        self._request_id += 1
        self._pending_id = str(self._request_id)
        self._deadline = self.clock()+8.
        self._request = json.dumps({'id':self._pending_id,'text':event.text},ensure_ascii=False)+'\n'
        if self.worker is None:
            self._start_worker()
        elif self.worker.state() == QProcess.ProcessState.Running:
            self.worker.write(self._request.encode('utf-8'))
        self._refresh_panel()

    def _start_worker(self):
        if not self.worker_command or not Path(self.worker_command[0]).is_file():
            self._fail('Speech tools missing; run scripts/setup_engineer_speech.sh')
            return
        process = QProcess(self)
        self.worker = process
        self._buffer.clear()
        process.started.connect(lambda:self._worker_started(process))
        process.readyReadStandardOutput.connect(lambda:self._worker_output(process))
        process.readyReadStandardError.connect(lambda:process.readAllStandardError())
        process.errorOccurred.connect(lambda error:self._worker_error(process,error))
        process.finished.connect(lambda *args:self._worker_finished(process))
        process.start(self.worker_command[0],self.worker_command[1:])

    @isolated
    def _worker_started(self, process):
        if process is self.worker and self._pending_id is not None and not self._closed:
            process.write(self._request.encode('utf-8'))

    @isolated
    def _worker_output(self, process):
        if process is not self.worker:
            return
        self._buffer.extend(bytes(process.readAllStandardOutput()))
        if len(self._buffer) > 65536:
            self._fail('Speech worker response too large');process.kill();return
        while b'\n' in self._buffer:
            line, _, tail = self._buffer.partition(b'\n');self._buffer=bytearray(tail)
            try:
                response=json.loads(line)
            except (ValueError,UnicodeError):
                self._fail('Invalid speech worker response');process.kill();return
            if not isinstance(response,dict) or response.get('id') != self._pending_id:
                continue
            self._pending_id = None
            if response.get('error'):
                self._fail(str(response['error'])[:180]);return
            event=self._current
            if (event is None or self._discard_current or not self.enabled or
                    event.expires <= self.clock() or self._closed):
                self._current=None;self._phase='ready';self._refresh_panel();return
            path=self._validated_wav(response.get('path'))
            self._last_synthesis_ms=response.get('synthesis_ms')
            self._play(path,event)

    def _validated_wav(self, value):
        if not isinstance(value,str):
            raise ValueError('Speech worker did not return a WAV file')
        path=Path(value)
        if (path.is_symlink() or path.resolve().parent != self.cache_dir or
                path.suffix != '.wav' or not path.is_file() or path.stat().st_size > 2_000_000):
            raise ValueError('Speech WAV path or size invalid')
        with wave.open(str(path),'rb') as stream:
            rate=stream.getframerate()
            if (stream.getnchannels()!=1 or stream.getsampwidth()!=2 or rate not in (16000,22050,24000)
                    or not 0 < stream.getnframes()/rate <= 20.):
                raise ValueError('Speech WAV format or length invalid')
        return path

    def _play(self, path, event):
        if self.player_command is None:
            executable=shutil.which('paplay')
            if not executable:
                self._fail('PulseAudio playback tool is unavailable');return
            command=[executable,'--client-name=Dengo Engineer Voice',
                     '--stream-name=Engineering announcements','--property=media.role=event',
                     '--volume='+str(round(self.volume/100.*65536))]
        else:
            command=list(self.player_command)
        process=QProcess(self)
        self.player=process
        process.readyReadStandardError.connect(lambda:process.readAllStandardError())
        process.readyReadStandardOutput.connect(lambda:process.readAllStandardOutput())
        process.finished.connect(lambda code,*args:self._player_finished(process,code))
        process.errorOccurred.connect(lambda error:self._player_error(process,error))
        self._phase='speaking';self._last_text=event.text;self._last_key=event.key
        self._play_deadline=self.clock()+23.
        process.start(command[0],command[1:]+[str(path)])
        self._refresh_panel()

    @isolated
    def _player_finished(self, process, code):
        if process is not self.player:
            return
        self.player=None;process.deleteLater()
        if code == 0 and not self._discard_current and self._current is not None:
            self._completed_key=self._current.key
        if code != 0 and not self._discard_current and not self._closed:
            self._error='Audio playback failed; check the selected system output'
        self._current=None;self._phase='unavailable' if self._error else 'ready'
        self._refresh_panel()

    @isolated
    def _player_error(self, process, error):
        if process is not self.player:
            return
        if error == QProcess.ProcessError.FailedToStart:
            self.player=None;process.deleteLater()
            self._fail('Unable to start audio playback')

    @isolated
    def _worker_error(self, process, error):
        if process is self.worker and error == QProcess.ProcessError.FailedToStart:
            self.worker=None;process.deleteLater();self._fail('Unable to start local speech worker')

    @isolated
    def _worker_finished(self, process):
        if process is not self.worker:
            return
        self.worker=None;process.deleteLater()
        if self._pending_id is not None:
            self._fail('Speech worker stopped')

    def _fail(self, message):
        self._error=str(message)[:180];self._phase='unavailable'
        self._pending_id=None;self._current=None
        self._refresh_panel()

    def status(self):
        return dict(enabled=self.enabled,volume=self.volume,phase=self._phase,error=self._error,
                    last_text=self._last_text,last_key=self._last_key,completed_key=self._completed_key,
                    queued=len(self.queue.items),media_busy=self._media_busy,
                    synthesis_ms=self._last_synthesis_ms,language='zh-CN',voice='huayan-medium',
                    local_only=True,closed=self._closed,progress_updates=self.progress_updates)

    def _refresh_panel(self):
        state=self.status()
        signature=(self.enabled,self.volume,self._phase,self._error,self._last_text,self._media_busy,self._completed_key,self.progress_updates)
        if signature == self._last_signature:
            return
        self._last_signature=signature
        if self._panel is not None:
            self.toggle.blockSignals(True);self.toggle.setChecked(self.enabled);self.toggle.blockSignals(False)
            self.test_button.setEnabled(self.enabled and not self._closed and self.volume>0)
            self.status_button.setEnabled(self.enabled and not self._closed and self.volume>0 and not self._media_busy)
            state_text=('Off' if not self.enabled else 'Welfare active · routine speech paused' if
                        self._media_busy and self._phase=='ready' else self._phase.title())
            self.status_label.setText(self._error or state_text+(' · '+self._last_text if self._last_text else ' · local Chinese voice'))
        self.changed.emit(state)

    @isolated
    def close(self):
        if self._closed:
            return
        self._closed=True;self.timer.stop();self.queue.clear()
        self._pending_id=None;self._current=None
        for name in ('player','worker'):
            process=getattr(self,name);setattr(self,name,None)
            if process is not None:
                process.terminate()
                if not process.waitForFinished(150):
                    process.kill();process.waitForFinished(150)
                process.deleteLater()
        self._phase='closed';self._refresh_panel()
