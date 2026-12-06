"""Offscreen mirror/player integration; no camera, audio output, ROS, or motion."""
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))

import numpy as np
from PySide6.QtCore import QObject, Signal
from PySide6.QtGui import QImage
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from welfare_media import WelfareSession
from welfare_media_ui import WelfarePanel
from welfare_mirror_controller import MirrorController
from welfare_mirror_source import ThermalMirrorSource


class RecordingBackend(QObject):
    frame = Signal(QImage)
    ended = Signal()
    failed = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.calls = []

    def play(self, path, **settings):
        self.calls.append(('play', str(path), settings))

    def stop(self):
        self.calls.append(('stop',))

    def close(self):
        self.calls.append(('close',))


class WelfareMirrorIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name)
        self.telemetry = self.path / 'telemetry'
        self.telemetry.mkdir()
        self.now = 1000.
        self.sequence = 0
        self.source = ThermalMirrorSource(
            self.telemetry, now_ns=lambda: int(self.now * 1e9), boot_id='integration-boot')
        self.session = WelfareSession(state_dir=self.path / 'session',
            clock=lambda: self.now, wall_clock=lambda: 1700000000. + self.now)
        def factory(canvas, parent, telemetry_dir=None):
            canvas._clock = lambda: self.now
            return MirrorController(canvas, parent, source=self.source,
                                    clock=lambda: self.now, worker_enabled=False)
        self.panel = WelfarePanel(session=self.session, backend_factory=RecordingBackend,
                                  telemetry_dir=self.telemetry, mirror_factory=factory)
        self.panel.resize(400, 1000)
        self.panel.show()
        self.app.processEvents()
        self.presentations = []
        self.panel.presentation_requested.connect(lambda: self.presentations.append(True))

    def tearDown(self):
        self.panel.close_player()
        self.panel.presentation.close()
        self.panel.close()
        self.panel.deleteLater()
        self.app.processEvents()
        self.temp.cleanup()

    def publish_frame(self, age_s=0.):
        self.sequence += 1
        raw = np.full((192, 256), 19000, dtype='<u2')
        raw[0, 0], raw[0, -1], raw[-1, 0], raw[-1, -1] = 18000, 20000, 18500, 19500
        stream = io.BytesIO()
        np.save(stream, raw, allow_pickle=False)
        payload = stream.getvalue()
        matrix_path = self.telemetry / 'thermal_temperature_0.npy'
        matrix_path.write_bytes(payload)
        record = {'schema_version': 1, 'kind': 'thermal', 'read_only': True,
            'online': True, 'boot_id': 'integration-boot', 'sequence': self.sequence,
            'monotonic_ns': int((self.now - age_s) * 1e9), 'source_mode': 'live',
            'temperature': {'available': True}, 'temperature_frame': {
                'path': str(matrix_path), 'shape': [192, 256], 'dtype': '<u2',
                'unit': 'kelvin_x64', 'sha256': hashlib.sha256(payload).hexdigest()}}
        temporary = self.telemetry / 'thermal.tmp'
        temporary.write_text(json.dumps(record), encoding='utf-8')
        temporary.replace(self.telemetry / 'thermal.json')

    def start(self, demo=False):
        self.panel.mirror_input.setCurrentIndex(self.panel.mirror_input.findData('demo' if demo else 'live'))
        self.panel.start_mirror()
        self.assertTrue(self.panel.is_busy, self.panel.status()['feedback'])
        self.assertIsNotNone(self.panel.mirror_controller)
        return self.panel.mirror_controller

    def advance(self, duration, step=.1):
        controller = self.panel.mirror_controller
        for _ in range(round(duration / step)):
            self.now += step
            controller._poll()

    def test_explicit_start_reuses_presentation_without_decoder_or_motion_paths(self):
        self.assertIsNone(self.panel.mirror_controller)
        self.assertIsNone(self.panel.backend)
        self.assertEqual(self.presentations, [])
        with (patch('socket.socket', side_effect=AssertionError('No network or CAN socket')),
              patch('subprocess.Popen', side_effect=AssertionError('No process for disabled detector'))):
            controller = self.start()
        self.assertEqual(self.presentations, [True])
        self.assertIsNone(self.panel.backend)
        self.assertIsNone(self.session.active)
        self.assertTrue(controller.timer.isActive())
        self.assertTrue(controller.canvas.timer.isActive())
        self.assertIsNone(controller.process)
        self.assertFalse(self.panel.start_button.isEnabled())
        self.assertFalse(self.panel.track.isEnabled())
        self.assertFalse(self.panel.mirror_start.isEnabled())
        self.assertTrue(all(not button.isEnabled() for button in self.panel.program_buttons.values()))
        self.panel.start_segment()
        self.assertIsNone(self.panel.backend)
        self.assertIs(self.panel.presentation.canvas_pages.currentWidget(), controller.canvas)

    def test_missing_camera_stays_glass_without_synthetic_frame_or_worker(self):
        controller = self.start()
        controller.worker_enabled = True
        self.advance(7.)
        state = controller.status()
        self.assertFalse(state['camera']['live'])
        self.assertEqual(state['camera']['reason'], 'metadata_missing')
        self.assertEqual(state['frame_count'], 0)
        self.assertEqual(state['canvas']['alpha'], 0.)
        self.assertTrue(controller.canvas.image.isNull())
        self.assertTrue(self.panel.preview.image.isNull())
        self.assertIsNone(controller.process)

    def test_demo_introduction_then_continuous_crossfade_and_manual_effect(self):
        controller = self.start(demo=True)
        self.assertEqual(controller.status()['canvas']['phase'], 'glass_intro')
        self.advance(4.9)
        self.assertEqual(controller.status()['canvas']['alpha'], 0.)
        self.advance(.2)
        self.assertEqual(controller.status()['canvas']['phase'], 'crossfade')
        self.advance(.6)
        self.assertGreater(controller.status()['canvas']['alpha'], .3)
        self.assertLess(controller.status()['canvas']['alpha'], .7)
        self.advance(1.)
        self.assertEqual(controller.status()['canvas']['phase'], 'live')
        self.assertEqual(controller.status()['canvas']['alpha'], 1.)
        self.assertEqual(controller.status()['input'], 'demo')
        self.assertIn('synthetic', controller.status()['camera']['message'])
        self.panel.trigger_mirror_effect()
        self.assertTrue(controller.status()['canvas']['manual_effect'])
        self.assertIsNone(self.panel.backend)

    def test_capture_age_and_duplicate_version_never_refresh_stale_frame(self):
        self.publish_frame(age_s=.2)
        controller = self.start()
        self.assertEqual(controller.status()['frame_count'], 1)
        self.assertAlmostEqual(controller.canvas.status()['frame_age_s'], .2, places=6)
        self.now += .3
        controller._poll()
        self.assertEqual(controller.status()['frame_count'], 1)
        self.assertAlmostEqual(controller.canvas.status()['frame_age_s'], .5, places=6)
        self.now += .11
        controller._poll()
        self.assertFalse(controller.status()['camera']['live'])
        self.assertFalse(controller.status()['canvas']['frame_fresh'])
        self.assertEqual(controller.status()['frame_count'], 1)
        self.assertTrue(self.panel.preview.image.isNull(), 'Offline operator preview must clear old pixels')

    def test_final_thermal_orientation_is_not_rotated_or_mirrored_twice(self):
        self.publish_frame()
        controller = self.start()
        image = controller.canvas.image
        self.assertEqual((image.width(), image.height()), (192, 256))
        self.assertEqual([image.pixelColor(x, y).red() for x, y in
                          ((0, 0), (191, 0), (0, 255), (191, 255))], [0, 63, 255, 191])

    def test_stop_clears_timers_and_restores_normal_media_with_fake_decoder(self):
        controller = self.start(demo=True)
        self.panel.stop('test_stop')
        self.assertFalse(self.panel.is_busy)
        self.assertFalse(controller.active)
        self.assertFalse(controller.timer.isActive())
        self.assertFalse(controller.canvas.timer.isActive())
        self.assertIsNone(controller.process)
        self.assertIsNone(controller._pending)
        self.assertTrue(controller.canvas.image.isNull())
        self.assertTrue(self.panel.preview.image.isNull())
        self.assertFalse(self.panel.music_timer.isActive())
        self.assertIs(self.panel.presentation.canvas_pages.currentWidget(), self.panel.presentation.surface)
        self.assertTrue(self.panel.mirror_start.isEnabled())
        self.panel.track.setCurrentIndex(self.panel.track.findData('V06'))
        self.panel.start_segment()
        self.assertTrue(self.panel.is_playing, self.panel.status())
        self.assertIsInstance(self.panel.backend, RecordingBackend)
        self.assertEqual(self.panel.backend.calls[-1][0], 'play')
        frame_count = controller.status()['frame_count']
        controller._poll()
        self.assertEqual(controller.status()['frame_count'], frame_count)
        self.panel.stop('test_stop')
        self.assertFalse(self.panel.is_playing)

    def test_fullscreen_transition_preserves_game_but_operator_hide_and_close_stop(self):
        controller = self.start(demo=True)
        self.panel.set_presentation_active(True)
        self.panel.hide()
        self.assertTrue(controller.active)
        self.panel.show()
        self.panel.set_presentation_active(False)
        self.panel.hide()
        self.assertFalse(controller.active)
        self.panel.show()
        controller = self.start(demo=True)
        self.panel.close_player()
        self.assertFalse(controller.active)
        self.assertFalse(controller.timer.isActive())
        self.assertFalse(controller.canvas.timer.isActive())

    def test_source_exception_invalidates_display_and_operator_preview(self):
        self.publish_frame()
        controller = self.start()
        with patch.object(self.source, 'read_frame', side_effect=OSError('fixture read failure')):
            controller._poll()
        self.assertEqual(controller.status()['camera']['reason'], 'read_error')
        self.assertFalse(controller.status()['canvas']['frame_fresh'])
        self.assertTrue(self.panel.preview.image.isNull(), 'Failed source must clear operator preview')

    def test_real_isolated_worker_responds_async_and_is_reaped_on_stop(self):
        interpreter = Path.home() / '.local/share/dengo/mirror-tools/bin/python'
        if not interpreter.is_file():
            self.skipTest('Optional isolated detector interpreter is not installed')
        controller = self.start(demo=True)
        controller.worker_enabled = True
        controller._detector_mode = 'warm_region'
        controller._poll()
        deadline = time.monotonic() + 5.
        while controller.status()['inference_ms'] is None and time.monotonic() < deadline:
            QTest.qWait(30)
            controller._poll()
        state = controller.status()
        self.assertIsNotNone(state['inference_ms'], state)
        self.assertTrue(state['detections'], state)
        self.assertIn('not identity or animal recognition', state['detector_message'])
        process_id = int(controller.process.processId())
        self.assertGreater(process_id, 0)
        self.assertIsNone(self.panel.backend)
        self.panel.stop('test_stop')
        self.assertIsNone(controller.process)
        self.assertFalse((Path('/proc') / str(process_id)).exists())


if __name__ == '__main__':
    unittest.main()
