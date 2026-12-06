#!/usr/bin/env python3
"""Qt interactions with a fake decoder/clock. No speakers, CAN, ROS or network."""
import os
from pathlib import Path
import sys
import tempfile
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

from PySide6.QtCore import QObject, Qt, Signal
from PySide6.QtGui import QImage
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from welfare_media import WelfareSession, media_path
from welfare_media_ui import WelfarePanel


class FakeBackend(QObject):
    frame = Signal(QImage)
    ended = Signal()
    failed = Signal(str)
    position = Signal(int)
    duration = Signal(int)
    audio_level = Signal(float)
    status_changed = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.calls = []

    def play(self, path, **settings):
        self.calls.append(('play', str(path), settings))

    def stop(self):
        self.calls.append(('stop',))

    def close(self):
        self.calls.append(('close',))


class WelfareUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.now = 1000.
        self.session = WelfareSession(state_dir=Path(self.temp.name),
            clock=lambda:self.now, wall_clock=lambda:1700000000.+self.now)
        self.panel = WelfarePanel(session=self.session, backend_factory=FakeBackend)
        self.panel.resize(400, 1000)
        self.panel.show()
        self.app.processEvents()

    def tearDown(self):
        self.panel.close_player()
        self.panel.presentation.close()
        self.panel.close()
        self.panel.deleteLater()
        self.app.processEvents()
        self.temp.cleanup()

    def select(self, media):
        index = self.panel.track.findData(media)
        self.assertGreaterEqual(index, 0)
        self.panel.track.setCurrentIndex(index)

    def start(self, media='V06'):
        self.select(media)
        self.panel._tick()  # Deliver the injected clock's cooldown change.
        self.panel.start_button.click()
        self.assertTrue(self.panel.is_playing, self.panel.status())

    def test_idle_has_no_decoder_or_output_and_review_is_excluded(self):
        self.assertIsNone(self.panel.backend)
        self.assertTrue(self.panel.preview.image.isNull())
        self.assertTrue(self.panel.start_button.isEnabled())
        self.assertEqual(self.panel.track.findData('V02'), -1)
        self.assertEqual(self.panel.gain.currentData(), 20)
        self.assertEqual(self.panel.duration.currentData(), 'full')
        self.assertFalse(self.panel.consent.isChecked())
        self.panel.start_segment()
        self.assertTrue(self.panel.is_playing)
        self.assertFalse(self.session.active['choice_observed'])
        self.assertEqual(self.session.active['initiation'], 'operator')
        self.assertIsNone(self.panel.animal_display)  # No separate display gate.

    def test_video_shares_frame_then_eof_blanks_and_requires_manual_start(self):
        self.start()
        self.panel.open_animal_display()
        frame = QImage(50, 30, QImage.Format.Format_RGB32)
        frame.fill(Qt.GlobalColor.red)
        self.panel.backend.frame.emit(frame)
        self.assertEqual(self.panel.preview.image.size(), frame.size())
        self.assertEqual(self.panel.animal_display.surface.image.size(), frame.size())
        self.panel.backend.ended.emit()
        self.assertFalse(self.panel.is_playing)
        self.assertTrue(self.panel.preview.image.isNull())
        self.assertTrue(self.panel.animal_display.surface.image.isNull())
        self.assertEqual(self.session.last['reason'], 'file_ended')
        self.assertTrue(self.panel.start_button.isEnabled())
        self.assertFalse(self.panel.consent.isChecked())
        self.assertTrue(self.panel.start_button.isEnabled())
        self.assertFalse(self.panel.is_playing)

    def test_timeout_silences_before_log_write_and_returns_ready(self):
        self.panel.duration.setCurrentIndex(self.panel.duration.findData(60))
        self.start('A01')
        calls = self.panel.backend.calls
        original = self.session._persist

        def persist(record):
            if record['event']=='end':
                self.assertEqual(calls[-1][0], 'stop')
                self.assertTrue(self.panel.preview.image.isNull())
            return original(record)

        self.session._persist = persist
        self.now += 60
        self.panel._tick()
        self.assertEqual(self.session.last['reason'], 'time_limit')
        self.assertEqual(self.session.status()['phase'], 'idle')

    def test_social_video_and_mute_are_explicit(self):
        self.select('V01')
        self.panel.open_animal_display()
        self.panel.consent.setChecked(True)
        self.assertFalse(self.panel.start_button.isEnabled())
        self.panel.social.setChecked(True)
        self.panel.mute.setChecked(True)
        self.panel.gain.setCurrentIndex(0)
        self.panel.start_button.click()
        self.assertTrue(self.panel.is_playing)
        self.assertEqual(self.panel.backend.calls[-1][2], dict(volume=5, muted=True, video=True))
        self.panel.stop('manual')
        self.assertFalse(self.panel.social.isChecked())

    def test_all_stills_decode_and_silent_control_never_creates_backend(self):
        for identifier in ('S00', 'S01', 'S02'):
            self.assertFalse(QImage(str(media_path(identifier))).isNull())
        self.start('S01')
        self.assertFalse(self.panel.preview.image.isNull())
        self.assertIsNone(self.panel.backend)
        self.panel.stop()
        self.now += 60
        self.start('S00')
        self.assertTrue(self.panel.preview.image.isNull())
        self.assertIsNone(self.panel.backend)

    def test_keyboard_display_close_and_panel_hide_stop(self):
        self.start()
        self.panel.open_animal_display()
        QTest.keyClick(self.panel.animal_display, Qt.Key.Key_Space)
        self.assertFalse(self.panel.is_playing)
        self.now += 60
        self.start()
        QTest.keyClick(self.panel, Qt.Key.Key_Escape)
        self.assertFalse(self.panel.is_playing)
        self.now += 60
        self.start()
        self.panel.animal_display.close()
        self.assertFalse(self.panel.is_playing)
        self.now += 60
        self.start()
        self.panel.hide()
        self.assertFalse(self.panel.is_playing)

    def test_no_choice_is_not_linked_to_previous_playback(self):
        self.start()
        self.panel.stop()
        self.panel.record_no_choice()
        record = self.session.recent_history(1)[0]
        self.assertEqual(record['context']['outcome'], 'no_choice')
        self.assertIsNone(record['session_id'])
        self.assertFalse(self.panel.is_playing)

    def test_media_error_and_shutdown_do_not_continue_output(self):
        self.start()
        self.panel.backend.failed.emit('Decoder failed')
        self.assertEqual(self.session.last['reason'], 'playback_error')
        self.assertTrue(self.panel.preview.image.isNull())
        self.now += 60
        self.start()
        self.panel.close_player()
        self.assertFalse(self.panel.is_playing)
        self.assertFalse(self.panel.timer.isActive())
        self.assertIn(('close',), self.panel.backend.calls)

    def test_missing_decoder_reports_error_without_breaking_panel(self):
        def unavailable(parent):
            raise ImportError('QtMultimedia unavailable')
        self.panel.backend_factory=unavailable
        self.select('A01')
        self.panel.open_animal_display()
        self.panel.consent.setChecked(True)
        self.panel.start_segment()
        self.assertFalse(self.panel.is_playing)
        self.assertIsNone(self.panel.backend)
        self.assertIn('QtMultimedia unavailable', self.panel.status()['feedback'])
        self.assertTrue(self.panel.preview.image.isNull())

    def test_audio_status_is_decoder_evidence_and_progress(self):
        self.start('A01')
        self.panel.backend.status_changed.emit('Playing')
        self.panel.backend.duration.emit(120000)
        self.panel.backend.position.emit(15000)
        self.panel.backend.audio_level.emit(-24.)
        self.panel._tick()
        self.assertEqual(self.panel.status()['decoder_position_s'], 15.)
        self.assertIn('Playing',self.panel.playback_detail.text())
        self.assertIn('00:15',self.panel.presentation.time_label.text())
        self.assertIn('-24.0 dBFS',self.panel.level_label.text())
        self.assertEqual(self.panel.progress.value(),125)
        self.assertGreater(self.panel.level.value(),0)

    def test_program_auto_advances_immediately_and_cancel_discards_queue(self):
        self.panel.start_program('calm_listening')
        self.assertEqual(self.session.active['media_id'],'A01')
        self.assertFalse(self.session.active['choice_observed'])
        self.assertEqual(self.session.active['initiation'],'program')
        self.panel.backend.ended.emit()
        self.assertTrue(self.panel.is_playing)
        self.assertTrue(self.panel.stop_button.isEnabled())
        self.assertEqual(self.session.active['media_id'],'A02')
        self.panel.stop('manual')
        self.assertEqual(self.panel.program.status()['phase'],'cancelled')
        self.now+=500
        self.panel._tick()
        self.assertFalse(self.panel.is_busy)
        self.assertIsNone(self.session.active)
        self.assertEqual(sum(c[0]=='play' for c in self.panel.backend.calls),2)

    def test_music_defaults_to_shared_pet_player_and_dark_screen_is_explicit(self):
        self.start('A01')
        self.panel.open_animal_display()
        self.assertTrue(self.panel.status()['music_player_visible'])
        self.assertFalse(self.panel.preview.image.isNull())
        self.assertEqual(self.panel.preview.image, self.panel.presentation.surface.image)
        self.assertEqual(self.panel.preview.image, self.panel.animal_display.surface.image)
        self.assertEqual(self.session.active['context']['visual_mode'], 'pet_player')
        self.assertTrue(self.panel.music_timer.isActive())
        count = self.panel._music_art.render_count
        for _ in range(30):
            self.panel._update_controls()
        self.assertEqual(self.panel._music_art.render_count, count)
        self.panel.stop()
        self.assertFalse(self.panel.music_timer.isActive())
        self.panel.still.setCurrentIndex(self.panel.still.findData('S00'))
        self.panel.start_segment()
        self.assertTrue(self.panel.is_playing)
        self.assertFalse(self.panel.status()['music_player_visible'])
        self.assertTrue(self.panel.preview.image.isNull())

    def test_music_clean_view_restores_controls_and_video_has_no_overlay(self):
        self.start('A01')
        self.panel.presentation.resize(1280,720)
        self.panel.presentation.show()
        self.app.processEvents()
        self.assertFalse(self.panel.presentation.controls.isVisible())
        before = self.panel.presentation.surface.size()
        QTest.mouseClick(self.panel.presentation.surface, Qt.MouseButton.LeftButton)
        self.assertTrue(self.panel.presentation.controls.isVisible())
        self.app.processEvents()
        self.assertEqual(self.panel.presentation.surface.size(), before)
        self.assertTrue(self.panel.presentation.controls_timer.isActive())
        self.panel.presentation.controls_timer.timeout.emit()
        self.assertFalse(self.panel.presentation.controls.isVisible())
        self.panel.stop()
        self.start('V06')
        image = QImage(64, 48, QImage.Format.Format_RGB32)
        image.fill(Qt.GlobalColor.blue)
        self.panel.backend.frame.emit(image)
        self.assertFalse(self.panel.status()['music_player_visible'])
        self.assertEqual(self.panel.preview.image, image)
        self.assertEqual(self.panel.presentation.surface.image, image)
        self.assertFalse(self.panel.preview.cover)
        self.assertTrue(self.panel.presentation.surface.cover)
        rect = self.panel.presentation.surface.image_rect()
        self.assertGreaterEqual(rect.width(), self.panel.presentation.surface.width())
        self.assertGreaterEqual(rect.height(), self.panel.presentation.surface.height())
        self.assertAlmostEqual(rect.width()/rect.height(),64/48,places=2)

    def test_full_video_waits_for_decoder_eof_beyond_old_deadline(self):
        self.panel.species.setCurrentIndex(self.panel.species.findData('beagle'))
        self.start('V10')
        self.now += 2000
        self.panel._tick()
        self.panel.backend.duration.emit(689608)
        self.panel.backend.position.emit(689608)
        self.assertTrue(self.panel.is_playing)
        self.assertEqual(self.session.active['playback_mode'], 'full')
        self.panel.backend.ended.emit()
        self.assertFalse(self.panel.is_playing)
        self.assertEqual(self.session.last['reason'], 'file_ended')

    def test_contiguous_music_retains_canvas_epoch_and_timer(self):
        self.panel.start_program('calm_listening')
        epoch = self.panel._music_epoch
        original = self.panel._set_image
        clears = []
        def record(image=None):
            clears.append(image is None or image.isNull())
            original(image)
        self.panel._set_image = record
        self.panel.backend.ended.emit()
        self.assertEqual(self.session.active['media_id'],'A02')
        self.assertEqual(self.panel._music_epoch,epoch)
        self.assertTrue(self.panel.music_timer.isActive())
        self.assertTrue(clears)
        self.assertFalse(any(clears),'Track handoff must not flash an empty canvas')
        self.panel.stop()
        self.assertFalse(self.panel.music_timer.isActive())
        self.assertIsNone(self.panel._music_epoch)
        self.assertTrue(self.panel.preview.image.isNull())

    def test_error_on_immediate_next_segment_is_not_swallowed_by_stop_guard(self):
        self.panel.start_program('calm_listening')
        backend = self.panel.backend
        original = backend.play
        def fail_next(*args, **kwargs):
            original(*args, **kwargs)
            backend.failed.emit('next segment decoder error')
        backend.play = fail_next
        backend.ended.emit()
        self.assertFalse(self.panel.is_busy)
        self.assertIsNone(self.session.active)
        self.assertEqual(self.panel.program.status()['phase'], 'cancelled')
        self.assertTrue(self.panel.preview.image.isNull())
        self.assertIn('next segment decoder error', self.panel.status()['feedback'])

    def test_quiet_only_has_no_decoder_and_keyboard_cancels_it(self):
        self.panel.start_program('quiet_recovery')
        self.assertTrue(self.panel.is_busy)
        self.assertFalse(self.panel.is_playing)
        self.assertIsNone(self.panel.backend)
        self.assertIn('Quiet',self.panel.playback_detail.text())
        QTest.keyClick(self.panel,Qt.Key.Key_Space)
        self.assertFalse(self.panel.is_busy)
        self.now+=100
        self.panel._tick()
        self.assertEqual(self.panel.program.status()['phase'],'cancelled')

    def test_own_fullscreen_hide_does_not_cancel_but_ordinary_hide_does(self):
        self.panel.start_program('nature_exploration')
        self.panel.set_presentation_active(True)
        self.panel.hide()
        self.assertTrue(self.panel.is_playing)
        self.panel.show()
        self.panel.set_presentation_active(False)
        self.panel.hide()
        self.assertFalse(self.panel.is_busy)

    def test_natural_end_still_clears_session_when_decoder_stop_raises(self):
        self.panel.start_program('nature_exploration')
        def fail(): raise RuntimeError('injected stop failure')
        self.panel.backend.stop=fail
        self.panel.backend.ended.emit()
        self.assertIsNone(self.session.active)
        self.assertFalse(self.panel.is_busy)
        self.assertEqual(self.panel.program.status()['phase'],'cancelled')


if __name__ == '__main__':
    unittest.main()
