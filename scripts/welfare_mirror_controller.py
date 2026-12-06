"""Read-only thermal mirror orchestration; optional CPU inference in a child.

No camera handle, robot client, microphone, audio output or network is opened.
The existing thermal collector owns capture. One worker request may be in flight.
"""
import base64
import json
from pathlib import Path
import time

import numpy as np
from PySide6.QtCore import QObject, QProcess, QTimer, Signal
from PySide6.QtGui import QImage

from welfare_mirror_source import ThermalMirrorSource


class MirrorController(QObject):
    changed = Signal(dict)
    frame_ready = Signal(QImage)

    def __init__(self, canvas, parent=None, *, telemetry_dir=None, source=None,
                 worker_python=None, clock=time.monotonic, worker_enabled=True):
        super().__init__(parent)
        self.canvas = canvas
        self.source = source or ThermalMirrorSource(**({'telemetry_dir':telemetry_dir} if telemetry_dir else {}))
        self.clock = clock
        self.worker_python = Path(worker_python or Path.home()/'.local/share/dengo/mirror-tools/bin/python')
        self.worker_enabled = worker_enabled
        self.worker_script = Path(__file__).with_name('welfare_mirror_detector.py')
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._poll)
        self.active = False
        self.process = None
        self._pending = None
        self._buffer = bytearray()
        self._next_detection = 0.
        self._last_status = 0.
        self._generation = 0
        self._detections = []
        self._detector_note = 'Detection starts when frames arrive'
        self._inference_ms = None
        self._frame_state = {'live':False,'message':'Not started'}
        self._frames = 0
        self._mode = 'live'
        self._detector_mode = 'human_face'
        self._started = 0.
        self._demo_x, self._demo_y = np.meshgrid(np.linspace(-1,1,192), np.linspace(-1,1,256))

    def start(self, *, source_mode='live', effect='thermal', detector_mode='human_face'):
        if source_mode not in ('live','demo') or detector_mode not in ('human_face','warm_region'):
            raise ValueError('Unknown mirror input/detector mode')
        self.stop()
        self._generation += 1
        self.active = True
        self._mode, self._detector_mode = source_mode, detector_mode
        self._started = self.clock()
        self._next_detection = 0.
        self._frames = 0
        self._last_status = 0.
        self._detector_note = 'Detection starts when frames arrive'
        self._inference_ms = None
        self.canvas.start({'effect':effect})
        self.timer.setInterval(100)
        self.timer.start()
        self._poll()

    def _demo(self):
        # Deliberate operator-only flow fixture, never a substitute for live data.
        t = self.clock()-self._started
        x = self._demo_x - .17*np.sin(t*.55)
        y = self._demo_y
        head = np.exp(-((x/.25)**2+((y+.42)/.22)**2)*2)
        body = np.exp(-((x/.43)**2+((y-.3)/.65)**2)*2)
        eyes = np.exp(-(((x-.085)/.027)**2+((y+.46)/.035)**2)*2)
        eyes += np.exp(-(((x+.085)/.027)**2+((y+.46)/.035)**2)*2)
        gray = np.clip(30+185*np.maximum(head,body)-48*eyes,0,255).astype(np.uint8)
        return {'live':True,'new_frame':True,'gray8':gray,'frame_id':f'demo:{self._generation}:{self._frames}',
                'stamp_ns':int(self.clock()*1e9),'age_s':0.,'reason':'demo',
                'message':'DEMO · synthetic thermal silhouette; not a live camera'}

    def _poll(self):
        if not self.active:
            return
        now = self.clock()
        previously_live = self._frame_state.get('live',False)
        if self._pending and now-self._pending['sent']>1.5:
            self._detector_note = 'Detection timed out; mirror remains available'
            self._stop_worker()
            self._next_detection = now+5.
        try:
            state = self._demo() if self._mode=='demo' else self.source.read_frame()
            self._frame_state = {k:v for k,v in state.items() if k!='gray8'}
            self.canvas.set_camera_state(self._frame_state)
            gray = state.get('gray8')
            if state.get('live') and gray is not None:
                self.timer.setInterval(100)
                if state.get('new_frame'):
                    array = np.ascontiguousarray(gray, dtype=np.uint8)
                    h,w = array.shape
                    image = QImage(array.data,w,h,array.strides[0],QImage.Format.Format_Grayscale8).copy()
                    stamp = state['stamp_ns']/1e9
                    self.canvas.set_frame(image,frame_id=state['frame_id'],timestamp=stamp)
                    self.frame_ready.emit(image)
                    self._frames += 1
                    if self.worker_enabled and not self._pending and now>=self._next_detection:
                        self._request_detection(array,state['frame_id'],stamp)
            else:
                self.timer.setInterval(500)
                self._detections = []
                self.canvas.set_detections([],timestamp=now)
                if previously_live:
                    self.frame_ready.emit(QImage())
        except Exception as exc:
            self._frame_state = {'live':False,'reason':'read_error','message':str(exc)[:200]}
            self.canvas.set_camera_state(self._frame_state)
            self.timer.setInterval(500)
            if previously_live:
                self.frame_ready.emit(QImage())
        if now-self._last_status>=.2:
            self._last_status = now
            self.changed.emit(self.status())

    def _ensure_worker(self):
        if self.process and self.process.state()!=QProcess.ProcessState.NotRunning:
            return self.process.state()==QProcess.ProcessState.Running
        if not self.worker_python.is_file() or not self.worker_script.is_file():
            self._detector_note = 'Detector not installed; mirror and manual effects remain available'
            self._next_detection = self.clock()+5.
            return False
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.ProcessChannelMode.SeparateChannels)
        process.readyReadStandardOutput.connect(lambda:self._read_worker(process))
        process.readyReadStandardError.connect(lambda:process.readAllStandardError())
        process.finished.connect(lambda *_:self._worker_finished(process))
        process.errorOccurred.connect(lambda *_:self._worker_error(process))
        self.process = process
        self._buffer.clear()
        process.start(str(self.worker_python),['-u',str(self.worker_script)])
        return False

    def _request_detection(self, gray, frame_id, stamp):
        if not self._ensure_worker():
            return
        now = self.clock()
        request = {'frame_id':str(frame_id),'width':gray.shape[1],'height':gray.shape[0],
                   'gray_b64':base64.b64encode(gray.tobytes()).decode('ascii'),'mode':self._detector_mode}
        self._pending = {'id':str(frame_id),'stamp':stamp,'sent':now,'generation':self._generation}
        self._next_detection = now+.5
        self.process.write((json.dumps(request,separators=(',',':'))+'\n').encode('utf-8'))

    def _read_worker(self, process):
        if process is not self.process:
            process.readAllStandardOutput()
            return
        self._buffer.extend(bytes(process.readAllStandardOutput()))
        if len(self._buffer)>65536:
            self._detector_note = 'Invalid detector response; mirror remains available'
            self._stop_worker()
            self._next_detection = self.clock()+5.
            return
        while b'\n' in self._buffer:
            line,_,rest = self._buffer.partition(b'\n')
            self._buffer = bytearray(rest)
            pending = self._pending
            if not pending:
                continue
            try:
                data = json.loads(line)
                if data.get('frame_id')!=pending['id']:
                    continue
                self._pending = None
                self._detector_note = str(data.get('message') or data.get('detector') or 'Detection available')[:220]
                self._inference_ms = data.get('inference_ms')
                if (not self.active or pending['generation']!=self._generation or
                        self.clock()-pending['stamp']>.8 or not self._frame_state.get('live')):
                    continue
                boxes = data.get('detections',[])
                self._detections = boxes[:3] if isinstance(boxes,list) else []
                self.canvas.set_detections(self._detections,timestamp=pending['stamp'])
            except (ValueError,TypeError,AttributeError):
                self._pending = None
                self._detector_note = 'Invalid detector reply; mirror remains available'

    def _worker_finished(self, process):
        if process is self.process:
            self._pending = None
            self.process = None
            self._next_detection = self.clock()+5.
        process.deleteLater()

    def _worker_error(self, process):
        if process is self.process:
            self._detector_note = 'Detector unavailable: '+process.errorString()[:160]
            self._pending = None
            self._next_detection = self.clock()+5.
            if process.state()==QProcess.ProcessState.NotRunning:
                self.process = None
                process.deleteLater()

    def _stop_worker(self):
        process,self.process = self.process,None
        self._pending = None
        self._buffer.clear()
        if process:
            if process.state()!=QProcess.ProcessState.NotRunning:
                process.terminate()
                if not process.waitForFinished(150):
                    process.kill()
                    process.waitForFinished(150)
            process.deleteLater()

    def trigger_effect(self):
        if self.active:
            self.canvas.trigger_effect(full_frame=True)

    def status(self):
        return {'active':self.active,'input':self._mode,'detector_mode':self._detector_mode,
                'frame_count':self._frames,'camera':dict(self._frame_state),
                'canvas':self.canvas.status(),'detector_message':self._detector_note,
                'inference_ms':self._inference_ms,'pending_detection':bool(self._pending),
                'detections':list(self._detections)}

    def stop(self):
        self.active = False
        self._generation += 1
        self.timer.stop()
        self._stop_worker()
        self._detections = []
        self.canvas.stop()
        self.frame_ready.emit(QImage())
