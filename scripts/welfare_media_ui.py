"""Animal enrichment playback in the existing Qt workspace.

This module has no robot, ROS, CAN, navigation or cloud interfaces. Qt Multimedia
is loaded only for an explicitly started audio/video segment. A single decoder
feeds the operator preview and the optional clean animal display. Still images
and all controls work without the optional multimedia dependency.
"""
from pathlib import Path
from datetime import datetime
import math
import time
import textwrap

from PySide6.QtCore import QObject, Qt, QEvent, QTimer, QUrl, Signal, QRectF
from PySide6.QtGui import QImage, QPainter, QColor
from PySide6.QtWidgets import (QApplication, QWidget, QLabel, QPushButton,
                               QToolButton, QVBoxLayout, QHBoxLayout, QFormLayout,
                               QComboBox, QCheckBox, QLineEdit, QPlainTextEdit,
                               QProgressBar, QGroupBox, QSizePolicy, QGridLayout, QStackedWidget)

from welfare_media import WelfareSession, load_catalog, media_path
from welfare_program import WelfareProgram, load_programs, resolve_program
from welfare_music_ui import MusicPlayerArtwork


def pcm_level_dbfs(buffer):
    """Bounded decoded-PCM measurement; never a microphone or room SPL value."""
    import numpy as np
    from PySide6.QtMultimedia import QAudioFormat
    sample_format = buffer.format().sampleFormat()
    types = {QAudioFormat.SampleFormat.UInt8: ('u1', 128.),
             QAudioFormat.SampleFormat.Int16: ('i2', 32768.),
             QAudioFormat.SampleFormat.Int32: ('i4', 2147483648.),
             QAudioFormat.SampleFormat.Float: ('f4', 1.)}
    if not buffer.isValid() or sample_format not in types or buffer.sampleCount() <= 0:
        return -120.
    dtype, scale = types[sample_format]
    samples = np.frombuffer(buffer.constData(), dtype=dtype,
                            count=min(2048, buffer.sampleCount())).astype(np.float64)
    if sample_format == QAudioFormat.SampleFormat.UInt8:
        samples -= 128.
    samples /= scale
    samples = np.nan_to_num(samples, nan=0., posinf=1., neginf=-1.)
    rms = float(np.sqrt(np.mean(np.square(np.clip(samples, -1., 1.)))))
    return max(-120., min(0., 20.*math.log10(max(rms, 1e-6))))


def _clock_text(seconds):
    seconds = max(0, int(seconds))
    return f'{seconds//60:02d}:{seconds%60:02d}'


def select_segment_audio_output(audio_output, default_audio_output, *, muted=False):
    """Select the current system default once, before a new segment starts.

    Selection is not proof of audible sound. The callable is injected for
    device-free tests, and is never evaluated for decode-only backends.
    """
    if audio_output is None:
        return {'name':'Disabled · decode only', 'available':False, 'decode_only':True}
    device = default_audio_output()
    if device.isNull():
        audio_output.setMuted(True)
        if not muted:
            raise RuntimeError('No system audio output is available. Select an output device before starting audible media.')
        return {'name':'No audio output · muted media', 'available':False, 'decode_only':False}
    audio_output.setDevice(device)
    selected = audio_output.device()
    if selected.isNull() or selected.id()!=device.id():
        raise RuntimeError('The selected system audio output could not be assigned to this player.')
    return {'name':selected.description() or 'System default output',
            'available':True, 'decode_only':False}


class MediaSurface(QWidget):
    """Aspect-preserving frame display with no text, controls or animations."""

    def __init__(self, parent=None, *, cover=False):
        super().__init__(parent)
        self.image = QImage()
        self.cover = bool(cover)
        self.setMinimumSize(100, 120)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent)

    def set_image(self, image=None):
        self.image = QImage(image) if image is not None else QImage()
        self.update()

    def image_rect(self):
        if self.image.isNull():
            return QRectF()
        mode = Qt.AspectRatioMode.KeepAspectRatioByExpanding if self.cover else Qt.AspectRatioMode.KeepAspectRatio
        size = self.image.size().scaled(self.size(), mode)
        return QRectF((self.width()-size.width())/2, (self.height()-size.height())/2,
                      size.width(), size.height())

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#000000'))
        if not self.image.isNull():
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            painter.drawImage(self.image_rect(), self.image)


class AnimalDisplay(QWidget):
    """A clean, movable presentation window. Closing always stops its session."""
    closed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent, Qt.WindowType.Window)
        self.setWindowTitle('Dengo · Animal display')
        self.resize(960, 540)
        self.setStyleSheet('background: #000000;')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.surface = MediaSurface(cover=True)
        self.surface.setCursor(Qt.CursorShape.BlankCursor)
        layout.addWidget(self.surface)

    def toggle_fullscreen(self):
        self.showNormal() if self.isFullScreen() else self.showFullScreen()

    def mouseDoubleClickEvent(self, event):
        self.toggle_fullscreen()
        event.accept()

    def keyPressEvent(self, event):
        # During a segment the application's filter consumes Space/Escape first.
        if event.key() == Qt.Key.Key_F11:
            self.toggle_fullscreen()
            event.accept()
        elif event.key() == Qt.Key.Key_Escape:
            self.showNormal() if self.isFullScreen() else self.close()
            event.accept()
        else:
            super().keyPressEvent(event)

    def closeEvent(self, event):
        self.surface.set_image()
        self.closed.emit()
        event.accept()


class MediaPresentation(QWidget):
    """Media page embedded in the Studio's own fullscreen stack."""
    exit_requested = Signal()
    stop_requested = Signal()
    interaction_requested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('welfarePresentation')
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet('''
            QWidget#welfarePresentation { background:#000000; }
            QWidget#welfarePresentation QLabel { color:#F5F2E9; background:transparent; }
            QWidget#welfarePresentation QPushButton { background:#202630; color:#F5F2E9;
                border:1px solid #59616E; border-radius:8px; padding:9px 18px; }
            QWidget#welfarePresentation QPushButton#stopMediaPresentation { background:#A52323; border-color:#C94B4B; }
            QWidget#welfarePresentation QProgressBar { background:#333A45; border:0; min-height:5px; max-height:5px; }
            QWidget#welfarePresentation QProgressBar::chunk { background:#9CBCE6; }
        ''')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.surface = MediaSurface(cover=True)
        self.canvas_pages = QStackedWidget()
        self.canvas_pages.addWidget(self.surface)
        layout.addWidget(self.canvas_pages, 1)
        self.mirror_canvas = None
        # Operator controls are an overlay: revealing them never resizes or
        # reframes the animal-facing canvas.
        self.controls = QWidget(self)
        self.controls.setObjectName('welfareMediaControls')
        self.controls.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        # This widget is reparented into the Studio's page stack. Give the
        # control surface its own painted background instead of inheriting the
        # main window's cream palette underneath otherwise-white text.
        self.controls.setStyleSheet('''
            QWidget#welfareMediaControls { background:#171C24; color:#F5F2E9;
                border-top:1px solid #343E4B; }
            QWidget#welfareMediaControls QLabel { color:#F5F2E9;
                background:transparent; border:0; }
        ''')
        body = QVBoxLayout(self.controls)
        body.setContentsMargins(24, 12, 24, 15)
        body.setSpacing(7)
        row = QHBoxLayout()
        titles = QVBoxLayout()
        self.title = QLabel('Media experience')
        self.title.setStyleSheet('font-size:22px;font-weight:600;')
        self.title.setWordWrap(True)
        self.subtitle = QLabel('No media playing')
        self.subtitle.setWordWrap(True)
        titles.addWidget(self.title)
        titles.addWidget(self.subtitle)
        row.addLayout(titles, 1)
        self.stop_button = QPushButton('Stop media')
        self.stop_button.setObjectName('stopMediaPresentation')
        self.stop_button.clicked.connect(self.stop_requested)
        self.exit_button = QPushButton('Back to Studio')
        self.exit_button.clicked.connect(self.exit_requested)
        self.interaction_button = QPushButton('Try mirror effect')
        self.interaction_button.clicked.connect(self.interaction_requested)
        self.interaction_button.hide()
        row.addWidget(self.interaction_button)
        row.addWidget(self.stop_button)
        row.addWidget(self.exit_button)
        body.addLayout(row)
        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setTextVisible(False)
        body.addWidget(self.progress)
        metrics = QHBoxLayout()
        self.time_label = QLabel('00:00 / 00:00')
        self.level_label = QLabel('No decoded signal')
        self.level_label.setToolTip('Level measured from decoded digital samples; not room sound pressure or proof of audible playback.')
        self.level = QProgressBar()
        self.level.setFixedWidth(110)
        self.level.setRange(0, 600)
        self.level.setTextVisible(False)
        metrics.addWidget(self.time_label)
        metrics.addStretch()
        metrics.addWidget(self.level_label)
        metrics.addWidget(self.level)
        self.clean_button = QPushButton('Clean image')
        self.clean_button.clicked.connect(self.hide_controls)
        metrics.addWidget(self.clean_button)
        body.addLayout(metrics)
        self.output_label = QLabel('Audio output selected when playback starts')
        self.output_label.setWordWrap(True)
        body.addWidget(self.output_label)
        self.controls.hide()
        self.controls_timer = QTimer(self)
        self.controls_timer.setSingleShot(True)
        self.controls_timer.setInterval(5000)
        self.controls_timer.timeout.connect(self.hide_controls)
        self.surface.setCursor(Qt.CursorShape.BlankCursor)
        self.surface.installEventFilter(self)

    def _place_controls(self):
        width = max(1, self.width())
        self.controls.setFixedWidth(width)
        hint = self.controls.layout().heightForWidth(width)
        height = max(self.controls.sizeHint().height(), hint)
        height = min(self.height(), height)
        self.controls.setGeometry(0, max(0, self.height()-height), width, height)
        self.controls.raise_()

    def show_controls(self):
        self._place_controls()
        self.controls.show()
        self.surface.setCursor(Qt.CursorShape.ArrowCursor)
        if self.mirror_canvas is not None:
            self.mirror_canvas.setCursor(Qt.CursorShape.ArrowCursor)
        self.controls_timer.start()

    def hide_controls(self):
        self.controls_timer.stop()
        self.controls.hide()
        self.surface.setCursor(Qt.CursorShape.BlankCursor)
        if self.mirror_canvas is not None:
            self.mirror_canvas.setCursor(Qt.CursorShape.BlankCursor)

    def show_mirror(self, enabled):
        if enabled and self.mirror_canvas is None:
            from welfare_mirror_ui import MirrorCanvas
            self.mirror_canvas = MirrorCanvas()
            self.mirror_canvas.installEventFilter(self)
            self.mirror_canvas.exit_requested.connect(self.exit_requested)
            self.canvas_pages.addWidget(self.mirror_canvas)
        self.canvas_pages.setCurrentWidget(self.mirror_canvas if enabled else self.surface)
        self.interaction_button.setVisible(bool(enabled))
        self.hide_controls()
        return self.mirror_canvas

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._place_controls()

    def eventFilter(self, watched, event):
        if watched in (self.surface,self.mirror_canvas) and event.type() == QEvent.Type.MouseButtonRelease:
            self.hide_controls() if self.controls.isVisible() else self.show_controls()
            return True
        return False

    def set_state(self, state):
        self.title.setText(state.get('title') or 'Media experience')
        self.subtitle.setText(state.get('description') or 'No media playing')
        self.time_label.setText(state.get('time_text') or '00:00 / 00:00')
        self.progress.setValue(round(1000*max(0., min(1., state.get('progress', 0.)))))
        dbfs = state.get('audio_dbfs')
        self.level_label.setText(state.get('signal_text') or 'No decoded signal')
        self.level.setValue(round(10*max(0., min(60., 60.+dbfs))) if dbfs is not None else 0)
        self.output_label.setText(state.get('output_text') or 'Audio output selected when playback starts')
        self.stop_button.setEnabled(bool(state.get('busy')))
        if self.controls.isVisible():
            self._place_controls()


class QtMediaBackend(QObject):
    """Lazy native decoder. ``audio_enabled=False`` supports silent test runs."""
    frame = Signal(QImage)
    ended = Signal()
    failed = Signal(str)
    position = Signal(int)
    duration = Signal(int)
    audio_level = Signal(float)
    status_changed = Signal(str)
    output_changed = Signal(str)

    def __init__(self, parent=None, *, audio_enabled=True):
        super().__init__(parent)
        from PySide6.QtMultimedia import QMediaPlayer, QVideoSink, QAudioOutput, QAudioBufferOutput, QMediaDevices
        self._active = False
        self._generation = 0
        self._QMediaPlayer = QMediaPlayer
        self._default_audio_output = QMediaDevices.defaultAudioOutput
        self.output_status = {'name':'Not selected', 'available':False, 'decode_only':not audio_enabled}
        self.player = QMediaPlayer(self)
        self.sink = QVideoSink(self)
        self.player.setVideoSink(self.sink)
        self.buffers = QAudioBufferOutput(self)
        self.player.setAudioBufferOutput(self.buffers)
        self.buffers.audioBufferReceived.connect(self._audio_buffer)
        self._last_level = 0.
        self.audio = QAudioOutput(self) if audio_enabled else None
        if self.audio is not None:
            self.audio.setMuted(True)
            self.audio.setVolume(0.)
            self.player.setAudioOutput(self.audio)
        self.player.setLoops(1)
        self.sink.videoFrameChanged.connect(self._frame)
        self.player.mediaStatusChanged.connect(self._media_status)
        self.player.errorOccurred.connect(self._error)
        self.player.positionChanged.connect(self._position)
        self.player.durationChanged.connect(self._duration)
        self.player.playbackStateChanged.connect(self._playback_state)

    def play(self, path, *, volume=20, muted=False, video=False):
        self.stop()
        # A QAudioOutput created before a USB hotplug can retain its previous
        # device. Refresh only here; never migrate output during playback.
        try:
            self.output_status = select_segment_audio_output(
                self.audio, self._default_audio_output, muted=muted)
        except Exception as exc:
            self.output_status = {'name':'Unavailable: '+str(exc), 'available':False, 'decode_only':False}
            self.output_changed.emit(self.output_status['name'])
            raise
        self.output_changed.emit(self.output_status['name'])
        if self.audio is not None:
            self.audio.setMuted(bool(muted))
            self.audio.setVolume(float(volume)/100.)
        self._active = True
        self._last_level = 0.
        self.status_changed.emit('Loading')
        self.player.setSource(QUrl.fromLocalFile(str(Path(path).resolve())))
        self.player.play()

    def _frame(self, frame):
        if self._active and frame.isValid():
            image = frame.toImage()
            if not image.isNull():
                self.frame.emit(image)

    def _media_status(self, status):
        if self._active and status == self._QMediaPlayer.MediaStatus.EndOfMedia:
            # Leave the native status callback before changing source for the
            # next track. A stop/new play in that interval invalidates this EOF.
            self._active = False
            generation = self._generation
            QTimer.singleShot(0, lambda:self.ended.emit()
                              if generation==self._generation else None)
        elif self._active:
            labels = {self._QMediaPlayer.MediaStatus.LoadingMedia:'Loading',
                      self._QMediaPlayer.MediaStatus.BufferingMedia:'Buffering',
                      self._QMediaPlayer.MediaStatus.StalledMedia:'Waiting for media',
                      self._QMediaPlayer.MediaStatus.BufferedMedia:'Playing'}
            if status in labels:
                self.status_changed.emit(labels[status])

    def _playback_state(self, state):
        if self._active and state == self._QMediaPlayer.PlaybackState.PlayingState:
            self.status_changed.emit('Playing')

    def _audio_buffer(self, buffer):
        now = time.monotonic()
        if not self._active or now-self._last_level < .1:
            return
        self._last_level = now
        self.audio_level.emit(pcm_level_dbfs(buffer))

    def _error(self, error, message):
        if self._active and error != self._QMediaPlayer.Error.NoError:
            detail = str(message) or str(error)
            self.output_status['error'] = detail
            self.failed.emit(detail+' · selected output: '+self.output_status['name'])

    def _position(self, position):
        if self._active:
            self.position.emit(position)

    def _duration(self, duration):
        if self._active and duration > 0:
            self.duration.emit(duration)

    def stop(self):
        self._active = False
        self._generation += 1
        try:
            if self.audio is not None:
                self.audio.setMuted(True)
        finally:
            try:
                self.player.stop()
            finally:
                self.player.setSource(QUrl())

    def close(self):
        try:
            self.stop()
        finally:
            self.player.setAudioOutput(None)
            self.player.setAudioBufferOutput(None)
            self.player.setVideoSink(None)


class WelfarePanel(QWidget):
    """Operator-triggered experiences with no robot or autonomous sensor hooks.

    The host adds ``presentation`` to its fullscreen stack and connects
    ``presentation_requested``. Set ``presentation_active`` before hiding this
    panel so its own fullscreen transition does not cancel the program.
    """
    playback_changed = Signal(bool)
    presentation_requested = Signal()

    def __init__(self, parent=None, *, session=None, root=None, state_dir=None,
                 backend_factory=None, telemetry_dir=None, mirror_factory=None):
        super().__init__(parent)
        self.setObjectName('welfarePanel')
        # Native desktop palettes can inherit light text from the 3D cards.
        # Keep this cream operator panel readable without restyling the viewer.
        self.setStyleSheet('''
            QWidget#welfarePanel QLabel { color:#302A24; background:transparent; }
            QWidget#welfarePanel QLabel#subtle { color:#786653; }
            QWidget#welfarePanel QLabel#eyebrow { color:#786653; }
        ''')
        self.root = root
        self.session = session or WelfareSession(root=root, state_dir=state_dir)
        self.catalog = load_catalog(root=root)
        self.items = {item['id']: item for item in self.catalog['items']}
        self.program = WelfareProgram(self.session, root=root)
        self.program_catalog = load_programs(root=root)
        self.backend_factory = backend_factory or QtMediaBackend
        self.backend = None
        self.telemetry_dir = telemetry_dir
        self.mirror_factory = mirror_factory
        self.mirror_controller = None
        self.animal_display = None
        self.presentation = MediaPresentation()
        self.presentation.stop_requested.connect(lambda: self.stop('manual'))
        self.presentation.interaction_requested.connect(self.trigger_mirror_effect)
        self.presentation_active = False
        self._closed = False
        self._stopping = False
        self._active_item = None
        self._program_active = False
        self._last_session_id = None
        self._duration_s = 60.
        self._feedback = ''
        self._history_cache = []
        self._position_s = 0.
        self._decoder_status = 'Ready'
        self._audio_dbfs = None
        self._audio_level_at = 0.
        self._active_settings = {}
        self._output_name = 'Not selected'
        self._music_mode = False
        self._music_art = MusicPlayerArtwork(root=root)
        self._music_epoch = None
        self._music_state = {}
        self.music_timer = QTimer(self)
        self.music_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.music_timer.setInterval(33)
        self.music_timer.timeout.connect(self._animate_music)
        self._build_ui()
        self._reload_tracks()
        self._refresh_history()
        self.timer = QTimer(self)
        self.timer.setInterval(200)
        self.timer.timeout.connect(self._tick)
        self.timer.start()
        QApplication.instance().installEventFilter(self)

    @property
    def is_playing(self):
        return self.session.active is not None

    @property
    def is_busy(self):
        return (self._active_item is not None or self._program_active or
                bool(self.mirror_controller and self.mirror_controller.active))

    def status(self):
        result = dict(self.session.status())
        result.update(program=self.program.status(), presentation_active=self.presentation_active,
                      animal_display_open=bool(self.animal_display and self.animal_display.isVisible()),
                      backend_initialized=self.backend is not None, feedback=self._feedback,
                      decoder_status=self._decoder_status, decoder_position_s=self._position_s,
                      audio_dbfs=self._audio_dbfs, audio_output_name=self._output_name,
                      audio_output_status=dict(getattr(self.backend,'output_status',{})),
                      music_player_visible=self._music_mode)
        result['mirror_game'] = self.mirror_controller.status() if self.mirror_controller else {'active':False}
        return result

    def set_presentation_active(self, enabled):
        self.presentation_active = bool(enabled)
        if enabled:
            self.presentation.hide_controls()
        self._update_controls()

    def _label(self, text, name=None):
        item = QLabel(text)
        item.setWordWrap(True)
        if name:
            item.setObjectName(name)
        return item

    def _button(self, title, callback, name=None):
        item = QPushButton(title)
        item.setMinimumHeight(36)
        if name:
            item.setObjectName(name)
        item.clicked.connect(callback)
        return item

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(10)
        layout.addWidget(self._label('WELFARE / EXPERIENCE PROGRAMS', 'eyebrow'))
        layout.addWidget(self._label('Choose an experience', 'section'))
        layout.addWidget(self._label('Click a program to play its sequence in Studio full screen. '
                                     'Your click starts the experience; it does not claim an animal has consented.', 'subtle'))
        self.species = QComboBox()
        for item in self.catalog['species']:
            self.species.addItem(item.get('label', item['id']), item['id'])
        species_row = QFormLayout()
        species_row.addRow('Animal', self.species)
        layout.addLayout(species_row)
        self.program_grid = QGridLayout()
        self.program_grid.setSpacing(8)
        self.program_buttons = {}
        layout.addLayout(self.program_grid)
        self.program_details = self._label('Programs describe an observed situation, not a diagnosis or a verified treatment.', 'subtle')
        layout.addWidget(self.program_details)
        mirror_box = QGroupBox('Mirror interaction')
        mirror_box.setObjectName('welfareMirrorCard')
        mirror_box.setStyleSheet('''
            QGroupBox#welfareMirrorCard { color:#302A24; background:#FCF5E9;
                border:1px solid #D8C7B3; border-radius:10px; margin-top:12px; padding-top:8px; }
            QGroupBox#welfareMirrorCard::title { subcontrol-origin:margin;
                subcontrol-position:top left; left:12px; padding:0 4px; color:#302A24; }
        ''')
        mirror_layout = QVBoxLayout(mirror_box)
        mirror_layout.addWidget(self._label('A circular mirror appears for 5 seconds, then blends into a centered thermal reflection. Change effects during the game.', 'subtle'))
        self.mirror_input = QComboBox()
        self.mirror_input.addItem('Live thermal camera','live')
        self.mirror_input.addItem('Demo · synthetic silhouette','demo')
        self.mirror_detector = QComboBox()
        self.mirror_detector.addItem('Human face · test model','human_face')
        self.mirror_detector.addItem('Warm regions · any subject','warm_region')
        self.mirror_effect = QComboBox()
        for label,key in (('Thermal spotlight','thermal'),('Gentle trail','trail'),
                          ('Floating treats','food'),('Soft halo','halo'),('Mirror only','plain')):
            self.mirror_effect.addItem(label,key)
        self.mirror_effect.currentIndexChanged.connect(self._change_mirror_effect)
        mirror_form = QFormLayout()
        mirror_form.addRow('Input',self.mirror_input)
        mirror_form.addRow('Detection',self.mirror_detector)
        mirror_form.addRow('Interaction',self.mirror_effect)
        mirror_layout.addLayout(mirror_form)
        self.mirror_start = self._button('Start mirror game',self.start_mirror,'routeTile')
        self.mirror_trigger = self._button('Preview interaction effect',self.trigger_mirror_effect)
        self.mirror_note = self._label('Detection guides effects without visible boxes. Heat colors and treats are visual effects; human-face detection on thermal images is experimental.', 'subtle')
        mirror_layout.addWidget(self.mirror_start)
        mirror_layout.addWidget(self.mirror_trigger)
        mirror_layout.addWidget(self.mirror_note)
        layout.insertWidget(4,mirror_box)
        self.timeline = self._label('No program running', 'value')
        layout.addWidget(self.timeline)
        self.preview = MediaSurface()
        self.preview.setFixedHeight(120)
        layout.addWidget(self.preview)
        self.preview_caption = self._label('No media playing', 'subtle')
        layout.addWidget(self.preview_caption)
        screen_row = QHBoxLayout()
        self.display_fullscreen = self._button('Studio full screen', self.show_animal_fullscreen)
        self.display_button = self._button('Second screen', self.open_animal_display)
        screen_row.addWidget(self.display_fullscreen)
        screen_row.addWidget(self.display_button)
        layout.addLayout(screen_row)

        self.manual_toggle = QToolButton()
        self.manual_toggle.setText('Individual media & observation settings')
        self.manual_toggle.setCheckable(True)
        self.manual_toggle.setObjectName('cardHeader')
        layout.addWidget(self.manual_toggle)
        self.manual_box = QGroupBox()
        manual = QVBoxLayout(self.manual_box)
        self.track = QComboBox()
        self.track.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.track.setMinimumContentsLength(14)
        self.track.setMaxVisibleItems(12)
        self.still = QComboBox()
        self.still.addItem('Pet music player · default', 'pet_player')
        for key in ('S00', 'S01', 'S02'):
            self.still.addItem(key+' · '+self.items[key]['title'], key)
        self.gain = QComboBox()
        for percent in (5, 10, 20):
            self.gain.addItem(str(percent)+'%', percent)
        self.gain.setCurrentIndex(2)
        self.duration = QComboBox()
        self.duration.addItem('Full track / video', 'full')
        self.duration.addItem('60 seconds', 60)
        self.duration.addItem('30 seconds', 30)
        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        form.addRow('Media', self.track)
        self.still_label = QLabel('Music display')
        form.addRow(self.still_label, self.still)
        self.gain_label = QLabel('Player gain')
        form.addRow(self.gain_label, self.gain)
        form.addRow('Playback length', self.duration)
        manual.addLayout(form)
        self.details = self._label('', 'subtle')
        manual.addWidget(self.details)
        self.mute = QCheckBox('Mute video · visual comparison')
        self.social = QCheckBox('Enable selected social footage')
        self.consent = QCheckBox('Animal choice observed · optional record')
        self.consent.setToolTip('Optional observation. An operator click authorizes playback; an unchecked box is recorded as no confirmed animal choice.')
        self.social.setToolTip('Optional social programs remain individually enabled; stop for avoidance or conflict.')
        for checkbox in (self.mute, self.social, self.consent):
            manual.addWidget(checkbox)
        self.review_note = self._label('V02 remains staff-review material and is not available for animal presentation.', 'subtle')
        manual.addWidget(self.review_note)
        manual.addWidget(self._label('Digital gain and decoded audio level are not room sound-pressure measurements.', 'subtle'))
        layout.addWidget(self.manual_box)
        self.manual_box.hide()
        self.manual_toggle.toggled.connect(self.manual_box.setVisible)

        self.transport = QWidget()
        footer = QVBoxLayout(self.transport)
        footer.setContentsMargins(0, 8, 0, 0)
        footer.setSpacing(7)
        self.state_label = self._label('Ready · select a program', 'value')
        footer.addWidget(self.state_label)
        self.playback_detail = self._label('Nothing is playing', 'subtle')
        footer.addWidget(self.playback_detail)
        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setTextVisible(False)
        footer.addWidget(self.progress)
        level_row = QHBoxLayout()
        self.level_label = self._label('Decoded audio · idle', 'subtle')
        self.level_label.setToolTip('Level measured from decoded digital samples; not room sound pressure or proof of audible playback.')
        self.level = QProgressBar()
        self.level.setRange(0, 600)
        self.level.setFixedWidth(70)
        self.level.setTextVisible(False)
        level_row.addWidget(self.level_label, 1)
        level_row.addWidget(self.level)
        footer.addLayout(level_row)
        self.output_label = self._label('Audio output selected when playback starts', 'subtle')
        footer.addWidget(self.output_label)
        buttons = QHBoxLayout()
        self.start_button = self._button('Play selected media', self.start_segment, 'primary')
        self.start_button.setStyleSheet('QPushButton:disabled { background:#EEE5D7; color:#9B8D7C; border-color:#DDD0BD; }')
        self.stop_button = self._button('Stop experience', lambda:self.stop('manual'), 'stopTrial')
        buttons.addWidget(self.start_button)
        buttons.addWidget(self.stop_button)
        footer.addLayout(buttons)
        self.start_button.hide()
        self.manual_toggle.toggled.connect(self.start_button.setVisible)
        self.feedback = self._label('', 'warning')
        self.feedback.hide()
        footer.addWidget(self.feedback)
        layout.addWidget(self.transport)
        self.observation_toggle = QToolButton()
        self.observation_toggle.setText('Observation record & recent sessions')
        self.observation_toggle.setCheckable(True)
        self.observation_toggle.setObjectName('cardHeader')
        layout.addWidget(self.observation_toggle)
        self.observation_box = QGroupBox()
        observation_layout = QVBoxLayout(self.observation_box)
        info = QFormLayout()
        self.animal_id = QLineEdit()
        self.animal_id.setPlaceholderText('Individual / group / cage ID')
        self.caregiver = QLineEdit()
        self.caregiver.setPlaceholderText('Caregiver')
        info.addRow('Identity', self.animal_id)
        info.addRow('Observer', self.caregiver)
        observation_layout.addLayout(info)
        self.observations = {}
        for key, title in (('before', 'Before · baseline and context'),
                           ('during', 'During · visible behavior / peer response'),
                           ('after', 'After · recovery / reason to stop')):
            field = QPlainTextEdit()
            field.setPlaceholderText(title)
            field.setMaximumHeight(62)
            self.observations[key] = field
            observation_layout.addWidget(field)
        self.outcome = QComboBox()
        for title, value in (('Continue observing', 'observe'), ('Retain as an option', 'retain'),
                             ('Withdraw and review', 'withdraw'), ('Unable to observe', 'unobserved')):
            self.outcome.addItem(title, value)
        observation_layout.addWidget(self.outcome)
        observation_layout.addWidget(self._button('Save observation', self.save_observation))
        self.no_choice = self._button('Record no choice · remain quiet', self.record_no_choice)
        observation_layout.addWidget(self.no_choice)
        self.history = self._label('No sessions recorded yet.', 'subtle')
        self.history.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        observation_layout.addWidget(self.history)
        layout.addWidget(self.observation_box)
        self.observation_box.hide()
        self.observation_toggle.toggled.connect(self.observation_box.setVisible)
        layout.addStretch(1)
        self.species.currentIndexChanged.connect(self._reload_tracks)
        self.track.currentIndexChanged.connect(self._track_changed)
        self.social.toggled.connect(self._update_controls)
        self._selection_controls = (self.species, self.track, self.still, self.gain,
                                    self.duration, self.mute, self.social, self.consent,
                                    self.animal_id, self.caregiver, self.no_choice)

    def _reload_tracks(self, *unused):
        if self.is_busy:
            return
        species = self.species.currentData()
        self.track.blockSignals(True)
        self.track.clear()
        for item in self.catalog['items']:
            if species in item['species'] and item.get('gate') != 'review' and item['id'] != 'V02':
                self.track.addItem(item['id']+' · '+item['title'], item['id'])
        self.track.blockSignals(False)
        self._build_program_cards()
        self._track_changed()

    def _build_program_cards(self):
        while self.program_grid.count():
            item = self.program_grid.takeAt(0)
            if item.widget():
                item.widget().deleteLater()
        self.program_buttons.clear()
        species = self.species.currentData()
        available = [p for p in self.program_catalog['programs'] if species in p['species']]
        for index, program in enumerate(available):
            key = program['id']
            title = '\n'.join(textwrap.wrap(program['title'], width=18))
            hint = {
                'calm_listening':'Calm / routine',
                'nature_exploration':'Curious / explore',
                'visual_curiosity':'Visual interest',
                'familiar_environment':'Known preference',
                'quiet_recovery':'Rest / alert / unsure',
                'social_observation':'Social interest',
                'image_sound_comparison':'Compare sensations',
            }.get(key, ' / '.join(program.get('scenarios',[])[:2]).replace('_',' '))
            if hint:
                title += '\n'+hint
            button = self._button(title, lambda checked=False,k=key:self.start_program(k), 'routeTile')
            button.setMinimumHeight(68)
            try:
                resolved = resolve_program(key, species, root=self.root)
                timeline = ' → '.join(('Quiet' if step['kind']=='quiet' else step['media_id'])+
                                      f' {step["duration_s"]:g}s' for step in resolved['steps'])
                button.setToolTip(program.get('description', '')+'\n'+timeline)
            except (ValueError,OSError) as exc:
                button.setToolTip(program.get('description', '')+'\nUnavailable: '+str(exc))
            self.program_grid.addWidget(button, index//2, index%2)
            self.program_buttons[key] = button

    def take_transport(self):
        self.layout().removeWidget(self.transport)
        self.transport.setParent(None)
        return self.transport

    def _selected(self):
        return self.items.get(self.track.currentData())

    def _track_changed(self, *unused):
        item = self._selected()
        self.consent.setChecked(False)
        self.mute.setChecked(False)
        self.still.setCurrentIndex(0)
        audio = bool(item and item['kind']=='audio')
        video = bool(item and item['kind']=='video')
        self.still.setVisible(audio)
        self.still_label.setVisible(audio)
        self.gain.setVisible(audio or video)
        self.gain_label.setVisible(audio or video)
        self.mute.setVisible(video)
        self.details.setText('Video with its own sound; mute for a visual comparison.' if video else
                             'Music opens the pet player. Select S00 explicitly for a dark screen.' if audio else
                             'Silent, stationary image. S00 is an optional dark screen.')
        self.review_note.setVisible(self.species.currentData()=='rhesus')
        self._update_controls()

    def _ensure_backend(self):
        if self.backend is None:
            backend = self.backend_factory(self)
            backend.frame.connect(self._on_frame)
            backend.ended.connect(lambda:self._end_segment('file_ended'))
            backend.failed.connect(self._on_error)
            for signal, callback in (('position', self._on_position), ('duration', self._on_duration),
                                     ('audio_level', self._on_level),
                                     ('status_changed', self._on_backend_status),
                                     ('output_changed',self._on_output_changed)):
                if hasattr(backend, signal):
                    getattr(backend, signal).connect(callback)
            self.backend = backend
        return self.backend

    def _context(self):
        context = {'animal_id':self.animal_id.text().strip(), 'caregiver':self.caregiver.text().strip(),
                   'species':self.species.currentData(), 'media_id':self.track.currentData(),
                   'outcome':self.outcome.currentData(), 'session_id':self._last_session_id}
        context.update({key:field.toPlainText().strip() for key,field in self.observations.items()})
        return context

    def start_program(self, identifier):
        if self._closed or self.is_busy:
            return
        try:
            resolved = resolve_program(identifier, self.species.currentData(), root=self.root)
            if resolved.get('requires_social_enable') and not self.social.isChecked():
                self.manual_toggle.setChecked(True)
                self._set_feedback('Enable selected social footage below, then click this program again.')
                return
            self.program.start(identifier, self.species.currentData(), operator_requested=True,
                               social_enabled=self.social.isChecked(), context=self._context())
            self._program_active = True
            timeline = ' → '.join(('Quiet' if step['kind']=='quiet' else step['media_id'])+
                                  f' {step["duration_s"]:g}s' for step in resolved['steps'])
            self.program_details.setText(resolved.get('description', '')+'\n'+timeline)
            self._set_feedback('')
            self.presentation_requested.emit()
            self._advance_program()
            self._update_controls()
        except Exception as exc:
            self.stop('program_error')
            self._set_feedback('Unable to start experience: '+str(exc))

    def start_mirror(self):
        if self._closed or self.is_busy:
            return
        try:
            canvas = self.presentation.show_mirror(True)
            if self.mirror_controller is None:
                from welfare_mirror_controller import MirrorController
                factory = self.mirror_factory or MirrorController
                self.mirror_controller = factory(canvas,self,telemetry_dir=self.telemetry_dir)
                self.mirror_controller.changed.connect(self._mirror_changed)
                self.mirror_controller.frame_ready.connect(self.preview.set_image)
            self.mirror_controller.start(source_mode=self.mirror_input.currentData(),
                detector_mode=self.mirror_detector.currentData(),effect=self.mirror_effect.currentData())
            self.session.record_observation({'event':'mirror_start','session_id':None,
                'input':self.mirror_input.currentData(),'detector':self.mirror_detector.currentData(),
                'effect':self.mirror_effect.currentData(),'operator_requested':True})
            self._set_feedback('')
            self.presentation_requested.emit()
            self._update_controls()
        except Exception as exc:
            self.stop('mirror_error')
            self._set_feedback('Unable to start mirror: '+str(exc))

    def _mirror_changed(self, state):
        if not self._closed:
            self.mirror_note.setText(str(state.get('camera',{}).get('message',''))+'\n'+
                                     str(state.get('detector_message','')))
            self._update_controls()

    def trigger_mirror_effect(self):
        if self.mirror_controller and self.mirror_controller.active:
            self.mirror_controller.trigger_effect()

    def _change_mirror_effect(self, *unused):
        # Change only the existing renderer: preserve the current feed, intro,
        # worker and elapsed time rather than restarting the mirror session.
        if self.mirror_controller and self.mirror_controller.active:
            self.mirror_controller.canvas.set_effect(self.mirror_effect.currentData())
            self._mirror_changed(self.mirror_controller.status())

    def start_segment(self):
        if self._closed or self.is_busy:
            return
        item = self._selected()
        if not item:
            return
        display_choice = self.still.currentData()
        length = self.duration.currentData()
        full = length == 'full' and item['kind'] in ('audio','video')
        settings = dict(media_id=item['id'], still_id='S00' if display_choice=='pet_player' else display_choice,
                        visual_mode='pet_player' if display_choice=='pet_player' else 'still',
                        volume=self.gain.currentData(), muted=self.mute.isChecked(),
                        playback_mode='full' if full else 'timed',
                        duration_s=None if full else 60 if length=='full' else length)
        try:
            # A standalone selection starts a fresh UI context; the finished
            # program remains in the history, not as this selection's title.
            self.program = WelfareProgram(self.session,root=self.root)
            self._begin_media(settings, initiation='operator', context=self._context(),
                              social_enabled=self.social.isChecked())
        except Exception as exc:
            self.stop('playback_error')
            self._set_feedback('Unable to play media: '+str(exc))

    def _begin_media(self, settings, *, initiation, context, social_enabled=False):
        item = self.items[settings['media_id']]
        music_mode = item['kind']=='audio' and settings.get('visual_mode','pet_player')=='pet_player'
        still_id = item['id'] if item['kind']=='still' else settings.get('still_id', 'S00')
        image = QImage()
        if not music_mode and item['kind']!='video' and still_id!='S00':
            image = QImage(str(media_path(still_id, root=self.root)))
            if image.isNull():
                raise ValueError('The selected still image could not be decoded.')
        context = dict(context or {})
        context.pop('session_id', None)
        context['visual_mode'] = ('pet_player' if music_mode else 'video' if item['kind']=='video' else 'still')
        if music_mode:
            context['illustration'] = 'beagle' if self.species.currentData()=='beagle' else 'cynomolgus'
        active = self.session.start(item['id'], self.species.currentData(),
            initiation=initiation, consent=self.consent.isChecked() if initiation=='operator' else False,
            social_enabled=social_enabled, volume=settings.get('volume',20), muted=settings.get('muted',False),
            still_id=still_id, duration_s=settings.get('duration_s'),
            playback_mode=settings.get('playback_mode'), context=context)
        self._last_session_id = active['session_id']
        self._active_item = item
        self._active_settings = dict(settings)
        continuing_music = music_mode and self._music_mode and self._music_epoch is not None
        self._music_mode = music_mode
        if music_mode:
            if not continuing_music:
                self._music_epoch = time.monotonic()
            self.music_timer.start()
        else:
            self._stop_music_animation()
        self._duration_s = float(active['duration_s'])
        self._active_settings['playback_mode'] = active['playback_mode']
        self._position_s = 0.
        self._audio_dbfs = None
        self._decoder_status = 'Loading' if item['kind']!='still' else 'Silent image'
        if not music_mode:
            self._set_image(image)
        self._refresh_music_frame(self._playback_display(), force=True)
        self.consent.setChecked(False)
        self._set_feedback('')
        self.playback_changed.emit(True)
        if initiation=='program':
            self.program.media_started(active['session_id'])
        else:
            # The host makes its integrated media page visible before output.
            self.presentation_requested.emit()
        if item['kind'] in ('audio','video'):
            self._ensure_backend().play(media_path(item,root=self.root), volume=settings.get('volume',20),
                                       muted=settings.get('muted',False), video=item['kind']=='video')
        self._update_controls()

    def _advance_program(self):
        if not self._program_active:
            return
        command = self.program.tick()
        if command and command.get('action')=='play':
            self._begin_media(command['step'], initiation='program', context=command.get('context'),
                              social_enabled=command.get('social_enabled',False))
        elif command and command.get('action')=='quiet':
            self._set_image()
            self._audio_dbfs = None
        state = self.program.status()
        self._program_active = state.get('phase') not in ('idle','completed','cancelled')
        if command and command.get('action')=='completed':
            self.social.setChecked(False)
            self._set_feedback('Experience completed. Choose another experience when ready.')
            self._refresh_history()

    def _set_image(self, image=None):
        self.preview.set_image(image)
        self.presentation.surface.set_image(image)
        if self.animal_display is not None:
            self.animal_display.surface.set_image(image)

    def _refresh_music_frame(self, state, *, force=False):
        if not self._music_mode or not self._active_item or self._active_item['kind']!='audio':
            return
        self._music_state = dict(state)
        if force:
            self._animate_music()

    def _animate_music(self):
        # One shared canvas; the 30 Hz animation clock never writes telemetry,
        # history or files. It continues through a track handoff rather than
        # jumping back to pose zero with the next decoder position.
        if not self._music_mode or self._music_epoch is None or self._closed:
            return
        state = dict(self._music_state,
                     animation_time_s=max(0., time.monotonic()-self._music_epoch))
        self._set_image(self._music_art.frame(state, self.species.currentData()))

    def _stop_music_animation(self):
        self.music_timer.stop()
        self._music_mode = False
        self._music_epoch = None
        self._music_state = {}

    def _on_frame(self, image):
        if self._active_item and self._active_item['kind']=='video':
            self._set_image(image)

    def _on_position(self, milliseconds):
        if self._active_item is None:
            return
        self._position_s = max(0., milliseconds/1000.)
        self.session.update_playback(self._position_s)
        if self._active_settings.get('playback_mode')=='timed' and milliseconds>=self._duration_s*1000:
            self._end_segment('time_limit')
        else:
            self._update_controls()

    def _on_duration(self, milliseconds):
        if self._active_item is None or milliseconds <= 0:
            return
        self.session.update_playback(self._position_s, duration_s=milliseconds/1000.)
        if self._active_settings.get('playback_mode')=='full':
            self._duration_s = milliseconds/1000.
        self._update_controls()

    def _on_level(self, dbfs):
        if self._active_item is not None and isinstance(dbfs,(int,float)) and math.isfinite(dbfs):
            self._audio_dbfs = max(-120.,min(0.,dbfs))
            self._audio_level_at = time.monotonic()

    def _on_backend_status(self, text):
        if self._active_item is not None:
            self._decoder_status = str(text)
            self._update_controls()

    def _on_output_changed(self, name):
        self._output_name = str(name)
        self._update_controls()

    def _on_error(self, message):
        if self.is_busy:
            self.stop('playback_error')
            self._set_feedback('Playback stopped: '+str(message))

    def _silence(self, *, keep_music=False):
        try:
            if self.backend is not None:
                self.backend.stop()
        finally:
            if not keep_music:
                self._stop_music_animation()
                self._set_image()
            self._active_item = None
            self._audio_dbfs = None
            self._decoder_status = 'Stopped'

    def _end_segment(self, reason):
        if self._active_item is None or self._stopping:
            return
        self._stopping = True
        next_step = None
        if self._program_active and self.program.program:
            steps = self.program.program['steps']
            index = self.program.step_index+1
            next_step = steps[index] if index<len(steps) else None
        keep_music = bool(self._music_mode and reason in self.program.NORMAL_ENDS and
            next_step and next_step.get('kind')=='media' and
            self.items.get(next_step.get('media_id'),{}).get('kind')=='audio' and
            next_step.get('visual_mode','pet_player')=='pet_player')
        try:
            self._silence(keep_music=keep_music)
            self.session.stop(reason, observation=self.observations['during'].toPlainText().strip())
            self.playback_changed.emit(False)
            self.consent.setChecked(False)
            if self._program_active:
                self.program.media_ended(reason)
            else:
                self.social.setChecked(False)
                self._set_feedback('Segment ended. Ready for the next selection.')
            self._refresh_history()
            self._update_controls()
        except Exception as exc:
            self.program.cancel('session_error')
            self._program_active = False
            self._stop_music_animation()
            self._set_image()
            try:
                self.session.stop('session_error')
            except Exception:
                pass
            self._set_feedback('Media session error: '+str(exc))
        finally:
            self._stopping = False
        # Start the next media only after releasing the cleanup guard. A
        # synchronous decoder error in the new segment must be able to stop it.
        try:
            self._advance_program()
            self._update_controls()
        except Exception as exc:
            self.stop('playback_error')
            self._set_feedback('Unable to play next media: '+str(exc))

    def stop(self, reason='manual'):
        if self._stopping:
            return
        self._stopping = True
        was_busy = self.is_busy
        errors = []
        try:
            if self.mirror_controller and self.mirror_controller.active:
                try:
                    self.mirror_controller.stop()
                    self.session.record_observation({'event':'mirror_stop','session_id':None,'reason':reason})
                except Exception as exc:
                    errors.append(str(exc))
            self.presentation.show_mirror(False)
            try:
                self._silence()
            except Exception as exc:
                errors.append(str(exc))
            self.program.cancel(reason)
            self._program_active = False
            try:
                self.session.stop(reason, observation=self.observations['during'].toPlainText().strip())
            except Exception as exc:
                errors.append(str(exc))
            self.consent.setChecked(False)
            self.social.setChecked(False)
            self.mute.setChecked(False)
            if was_busy:
                self.playback_changed.emit(False)
                self._set_feedback('Stopped. The remaining program is cancelled; no automatic restart.')
                self._refresh_history()
            self._update_controls()
        finally:
            self._stopping = False
        if errors:
            self._set_feedback('Media stop warning: '+'; '.join(errors))

    def _tick(self):
        if self._closed:
            return
        try:
            status = self.session.status()
            if self._active_item is not None and status.get('time_limit_reached',False):
                self._end_segment('time_limit')
            self._advance_program()
            self._update_controls()
        except Exception as exc:
            self.stop('session_error')
            self._set_feedback('Experience error: '+str(exc))

    def _set_feedback(self, message):
        self._feedback = message
        self.feedback.setText(message)
        self.feedback.setVisible(bool(message))

    def _playback_display(self):
        if self.mirror_controller and self.mirror_controller.active:
            state = self.mirror_controller.status()
            canvas = state.get('canvas',{})
            camera = state.get('camera',{})
            demo = state['input']=='demo'
            return dict(title='Thermal mirror'+(' · DEMO' if demo else ''),
                description=str(canvas.get('phase','mirror'))+' · '+str(camera.get('message','Waiting for thermal camera')),
                time_text='5 s mirror → grayscale crossfade',progress=float(canvas.get('alpha',0.)),
                audio_dbfs=None,signal_text='Mirror game · no audio output',
                output_text=state.get('detector_message',''),busy=True,
                media_title='',decoder_status='Mirror',decoder_position_s=0.)
        status = self.session.status()
        program = self.program.status()
        item = self._active_item
        title = program.get('title') if self._program_active else None
        dbfs = self._audio_dbfs if time.monotonic()-self._audio_level_at<1. else None
        description = 'Ready · choose an experience'
        time_text = '00:00 / 00:00'
        progress = 0.
        signal = 'Decoded audio · idle'
        output = ('Last selected output: '+self._output_name if self._output_name!='Not selected' else
                  'Audio output selected when playback starts')
        if item:
            title = title or item['title']
            remaining = status.get('remaining_s',self._duration_s)
            elapsed = max(0.,self._duration_s-remaining)
            media_duration = item.get('duration_s')
            playback_length = self._duration_s
            if (self._active_settings.get('playback_mode')!='full' and
                    isinstance(media_duration, (int, float)) and math.isfinite(media_duration) and media_duration > 0):
                playback_length = min(playback_length, media_duration)
            description = f'{self._decoder_status} · {item["id"]} · {item["title"]}'
            if item['kind']=='still':
                signal = 'Silent image · no audio'
                output = 'No audio output · silent image'
                time_text = _clock_text(elapsed)+' / '+_clock_text(self._duration_s)
            else:
                output = 'Selected output: '+self._output_name
                time_text = _clock_text(self._position_s)+' / '+_clock_text(playback_length)
                signal = f'Decoded signal {dbfs:.1f} dBFS' if dbfs is not None else 'Waiting for decoded audio'
                if self._active_settings.get('muted'):
                    signal += ' · MUTED'
                else:
                    signal += f' · gain {self._active_settings.get("volume",20)}%'
            progress = (elapsed/max(1.,self._duration_s) if item['kind']=='still' else
                        self._position_s/max(1.,playback_length))
        elif self._program_active:
            remaining = max(0.,program.get('remaining_s',0.))
            next_media = program.get('next_media_id')
            description = 'Quiet observation'+(' · next '+str(next_media) if next_media else '')
            time_text = _clock_text(remaining)+' remaining'
            signal = 'Quiet · no audio output'
            output = 'No audio output · quiet observation'
            step_duration = (program.get('step') or {}).get('duration_s',remaining)
            progress = max(0.,1.-remaining/max(1.,step_duration))
        elif program.get('phase') in ('completed','cancelled'):
            description = 'Experience '+program['phase']+' · no media playing'
        if not self.is_busy and self._feedback.startswith(('Unable','Playback stopped:','Experience error:','Media session error:','Media stop warning:')):
            description = self._feedback
        return dict(title=title or 'Media experience', description=description, time_text=time_text,
                    progress=max(0.,min(1.,progress)), audio_dbfs=dbfs, signal_text=signal,
                    output_text=output, busy=self.is_busy,
                    media_title=item['title'] if item else '', decoder_status=self._decoder_status,
                    decoder_position_s=self._position_s)

    def _update_controls(self, *unused):
        if not hasattr(self,'_selection_controls'):
            return
        busy = self.is_busy
        mirror_active = bool(self.mirror_controller and self.mirror_controller.active)
        for control in (self.mirror_input,self.mirror_detector,self.mirror_start):
            control.setEnabled(not busy and not self._closed)
        self.mirror_effect.setEnabled(not self._closed and (not busy or mirror_active))
        self.mirror_trigger.setEnabled(mirror_active)
        self.display_button.setEnabled(not mirror_active and not self._closed)
        for control in self._selection_controls:
            control.setEnabled(not busy and not self._closed)
        for identifier, button in self.program_buttons.items():
            button.setEnabled(not busy and not self._closed)
        item = self._selected()
        allowed = bool(item and item.get('gate')!='review' and
                       (item.get('gate')!='social' or self.social.isChecked()))
        self.start_button.setEnabled(not self._closed and not busy and allowed)
        self.stop_button.setEnabled(busy)
        state = self._playback_display()
        self.state_label.setText(state['title'])
        self.playback_detail.setText(state['description']+' · '+state['time_text'])
        self.preview_caption.setText(state['description'])
        self.progress.setValue(round(1000*state['progress']))
        self.level_label.setText(state['signal_text'])
        self.output_label.setText(state['output_text'])
        dbfs = state['audio_dbfs']
        self.level.setValue(round(10*max(0., min(60.,60.+dbfs))) if dbfs is not None else 0)
        self.presentation.set_state(state)
        self._refresh_music_frame(state)
        program = self.program.status()
        if mirror_active:
            self.timeline.setText('Mirror game · '+('synthetic demo' if self.mirror_input.currentData()=='demo' else 'live thermal input'))
        elif self._program_active:
            index = program.get('step_index',0)+1
            count = program.get('step_count',program.get('count',0))
            self.timeline.setText(f'Program step {index}/{count} · '+str(program.get('phase','')).replace('_',' '))
        elif self._active_item is not None:
            self.timeline.setText('Individual media · operator start')
        elif program.get('phase') in ('completed','cancelled'):
            self.timeline.setText('Program '+program['phase'])
        else:
            self.timeline.setText('Choose a program or expand individual media')
        if self.session.logging_error:
            self._set_feedback('Observation log warning: '+self.session.logging_error)

    def open_animal_display(self):
        if self._closed:
            return
        if self.animal_display is None:
            self.animal_display = AnimalDisplay(self.window())
            self.animal_display.closed.connect(self._display_closed)
        self.animal_display.surface.set_image(self.preview.image)
        self.animal_display.show()
        self.animal_display.raise_()
        self.animal_display.activateWindow()

    def _display_closed(self):
        if not self._closed:
            self.stop('animal_display_closed')

    def show_animal_fullscreen(self):
        if not self._closed:
            self.presentation_requested.emit()

    def save_observation(self):
        try:
            context = self._context()
            record = self.session.status().get('active') or self.session.status().get('last') or {}
            if self._last_session_id and record.get('session_id') == self._last_session_id:
                context['media_id'] = record.get('media_id', context['media_id'])
                context['species'] = record.get('species', context['species'])
            self.session.record_observation(context)
            self._set_feedback('Observation saved locally. Record behavior rather than an inferred emotion.')
            self._refresh_history()
        except Exception as exc:
            self._set_feedback('Observation could not be saved: '+str(exc))

    def record_no_choice(self):
        if self.is_busy:
            return
        try:
            context = self._context()
            context['session_id'] = None
            context['outcome'] = 'no_choice'
            self.session.record_observation(context)
            self._last_session_id = None
            self.consent.setChecked(False)
            self._set_feedback('No choice recorded · the room remains quiet.')
            self._refresh_history()
        except Exception as exc:
            self._set_feedback('Observation could not be saved: '+str(exc))

    def _refresh_history(self):
        if not hasattr(self.session, 'recent_history'):
            return
        try:
            records = self.session.recent_history(limit=6)
            self._history_cache = records
            lines = []
            for record in records:
                context = record.get('context') or {}
                timestamp = record.get('recorded_unix_s', record.get('ended_unix_s', record.get('started_unix_s')))
                stamp = datetime.fromtimestamp(timestamp).strftime('%m-%d %H:%M:%S') if isinstance(timestamp, (float, int)) else ''
                media = record.get('media_id', context.get('media_id', ''))
                reason = record.get('reason', record.get('event', record.get('type', 'record')))
                lines.append(' · '.join(str(x) for x in (stamp, media, reason) if x))
            self.history.setText('Recent local records\n'+'\n'.join(lines) if lines else 'No sessions recorded yet.')
        except Exception as exc:
            self.history.setText('History unavailable: '+str(exc))

    def eventFilter(self, watched, event):
        if self._closed or not self.is_busy:
            return False
        if event.type() in (QEvent.Type.ShortcutOverride,QEvent.Type.KeyPress):
            if event.key() in (Qt.Key.Key_Escape,Qt.Key.Key_Space):
                owner = watched.window() if isinstance(watched,QWidget) else None
                if owner is self.window() or owner is self.animal_display or owner is self.presentation.window():
                    event.accept()
                    if event.type()==QEvent.Type.KeyPress:
                        self.stop('keyboard_stop')
                        if event.key()==Qt.Key.Key_Escape and self.presentation_active:
                            self.presentation.exit_requested.emit()
                    return True
        if event.type()==QEvent.Type.WindowStateChange and watched is self.window():
            if self.window().isMinimized():
                self.stop('operator_minimized')
        return False

    def hideEvent(self,event):
        if hasattr(self,'session') and self.is_busy and not self.presentation_active:
            self.stop('operator_panel_hidden')
        super().hideEvent(event)

    def close_player(self):
        if self._closed:
            return
        try:
            self.stop('application_closed')
        finally:
            self._closed = True
            self.timer.stop()
            self.music_timer.stop()
            self.presentation.hide_controls()
            QApplication.instance().removeEventFilter(self)
            try:
                if self.backend is not None:
                    self.backend.close()
            finally:
                if self.animal_display is not None:
                    self.animal_display.close()
                self._set_image()
