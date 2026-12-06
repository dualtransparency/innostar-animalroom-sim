#!/usr/bin/env python3
"""Mirror lifecycle/clock checks and optional synthetic UI captures; no devices."""
import os
from pathlib import Path
import sys
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QRadialGradient
from PySide6.QtWidgets import QApplication
from welfare_mirror_ui import MirrorCanvas


def fixture_frame():
    """Explicit synthetic grayscale rendering fixture, never a live fallback."""
    frame = QImage(192, 256, QImage.Format.Format_RGB32)
    frame.fill(QColor('#1A1A1A'))
    painter = QPainter(frame)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    painter.setPen(Qt.PenStyle.NoPen)
    for x, y, w, h, value in ((42, 90, 108, 149, 151), (58, 38, 78, 92, 236),
                               (39, 35, 40, 80, 163), (119, 35, 34, 78, 175),
                               (56, 210, 35, 34, 203), (105, 210, 35, 34, 209)):
        box = QRectF(x, y, w, h)
        gradient = QRadialGradient(box.center(), max(w, h)*.65)
        gradient.setColorAt(0., QColor(value, value, value))
        gradient.setColorAt(.72, QColor(int(value*.72), int(value*.72), int(value*.72)))
        gradient.setColorAt(1., QColor(35, 35, 35))
        painter.setBrush(gradient)
        painter.drawEllipse(box)
    painter.setBrush(QColor('#747474'))
    painter.drawEllipse(QRectF(78, 70, 9, 7))
    painter.drawEllipse(QRectF(111, 70, 9, 7))
    painter.setBrush(QColor('#FFFFFF'))
    painter.drawEllipse(QRectF(86, 91, 28, 17))
    painter.end()
    return frame.convertToFormat(QImage.Format.Format_Grayscale8)


class MirrorCanvasTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.now = 100.
        self.canvas = MirrorCanvas(clock=lambda: self.now)
        self.canvas.resize(1280, 720)
        self.frame = fixture_frame()

    def tearDown(self):
        self.canvas.stop()
        self.canvas.close()
        self.canvas.deleteLater()
        self.app.processEvents()

    def feed_until(self, elapsed):
        while self.now < 100.+elapsed-1e-8:
            self.now = min(100.+elapsed, self.now+.1)
            self.canvas.set_frame(self.frame, frame_id=round(self.now, 5))
        return self.canvas.status()

    def test_idle_and_stop_own_no_running_timer_or_frame(self):
        self.assertFalse(self.canvas.timer.isActive())
        self.assertFalse(self.canvas.set_frame(self.frame, 'idle'))
        self.canvas.start()
        self.canvas.set_frame(self.frame, 'active')
        self.canvas.stop()
        self.assertFalse(self.canvas.timer.isActive())
        self.assertTrue(self.canvas.image.isNull())
        self.assertFalse(self.canvas.set_frame(self.frame, 'late'))
        self.assertEqual(self.canvas.status()['phase'], 'inactive')

    def test_intro_fade_and_live_use_continuous_clock_not_frame_count(self):
        self.canvas.start()
        self.assertEqual(self.feed_until(4.99)['phase'], 'glass_intro')
        self.assertEqual(self.canvas.status()['alpha'], 0.)
        self.feed_until(5.)
        self.assertEqual(self.canvas.status()['alpha'], 0.)
        self.assertAlmostEqual(self.feed_until(5.75)['alpha'], .5, delta=.001)
        self.assertEqual(self.feed_until(6.5)['phase'], 'live')
        self.assertEqual(self.canvas.status()['alpha'], 1.)

    def test_missing_camera_keeps_glass_and_never_claims_live(self):
        self.canvas.start()
        self.canvas.set_camera_state({'live': False, 'reason': 'offline', 'message': 'Camera disconnected'})
        self.now += 4.9
        self.assertEqual(self.canvas.status()['phase'], 'glass_intro')
        self.now += 5.
        state = self.canvas.status()
        self.assertEqual(state['phase'], 'camera_unavailable')
        self.assertEqual(state['alpha'], 0.)
        self.assertFalse(state['live'])
        self.assertEqual(state['camera_message'], 'Camera disconnected')

    def test_repeating_frame_id_does_not_renew_age_or_freeze_as_live(self):
        self.canvas.start()
        self.feed_until(6.5)
        frame_id = self.canvas.status()['frame_id']
        self.now += .7
        self.assertFalse(self.canvas.set_frame(self.frame, frame_id))
        state = self.canvas.status()
        self.assertFalse(state['live'])
        self.assertEqual(state['phase'], 'stale')
        self.assertAlmostEqual(state['frame_age_s'], .7)
        self.now += .7
        self.assertEqual(self.canvas.status()['alpha'], 0.)
        self.canvas.set_frame(self.frame, 'recovered')
        self.assertEqual(self.canvas.status()['phase'], 'crossfade')
        self.assertEqual(self.canvas.status()['alpha'], 0.)

    def test_source_failure_invalidates_immediately_and_fades_out(self):
        self.canvas.start()
        self.feed_until(6.5)
        self.canvas.set_camera_state({'live': False, 'reason': 'offline'})
        self.assertFalse(self.canvas.status()['live'])
        self.assertEqual(self.canvas.status()['alpha'], 1.)
        self.now += .65
        self.assertAlmostEqual(self.canvas.status()['alpha'], 0.)

    def test_grayscale_contract_preserves_orientation_and_centers_portrait_crop(self):
        frame = QImage(2, 1, QImage.Format.Format_RGB32)
        frame.setPixelColor(0, 0, QColor('#FF0000'))
        frame.setPixelColor(1, 0, QColor('#FFFFFF'))
        self.canvas.start()
        self.canvas.set_frame(frame, 'asymmetric')
        self.assertEqual(self.canvas.image.format(), QImage.Format.Format_Grayscale8)
        self.assertLess(self.canvas.image.pixelColor(0, 0).red(),
                        self.canvas.image.pixelColor(1, 0).red())
        self.canvas.set_frame(self.frame, 'portrait')
        _, inner, _, _ = self.canvas.mirror_geometry()
        target = self.canvas.image_rect()
        self.assertAlmostEqual(target.width()/target.height(), 192/256)
        self.assertTrue(target.adjusted(-.001, -.001, .001, .001).contains(inner))
        self.assertAlmostEqual(target.center().x(), inner.center().x())
        self.assertAlmostEqual(target.center().y(), inner.center().y())
        self.assertAlmostEqual(target.width(), inner.width())
        self.assertGreater(target.height(), inner.height())
        # The mirror exposes the middle 192 rows of the portrait source; it
        # does not squeeze a 192x256 frame into a circle or move its center.
        scale = target.width()/self.frame.width()
        self.assertAlmostEqual((inner.top()-target.top())/scale, 32.)

    def test_circle_is_centered_and_corners_are_outside_mirror(self):
        self.canvas.start()
        for width, height in ((1280, 720), (720, 1280), (900, 900)):
            self.canvas.resize(width, height)
            outer, inner, _, _ = self.canvas.mirror_geometry()
            self.assertAlmostEqual(outer.width(), outer.height())
            self.assertAlmostEqual(inner.width(), inner.height())
            self.assertAlmostEqual(outer.center().x(), width/2.)
            self.assertAlmostEqual(outer.center().y(), height/2.)
            picture = self.canvas.grab().toImage()
            self.assertEqual(picture.pixelColor(4, 4), QColor('#000000'))
            # A square/rounded rectangle would fill this corner; a circle
            # leaves it outside the glass, even though it is in its bounds.
            corner = inner.topLeft()+QPointF(8., 8.)
            self.assertEqual(picture.pixelColor(int(corner.x()), int(corner.y())),
                             QColor('#000000'))
            center = inner.center()
            self.assertNotEqual(picture.pixelColor(int(center.x()), int(center.y())),
                                QColor('#000000'))

    def test_detection_updates_are_independent_smooth_and_expire(self):
        self.canvas.start(effect='outline')
        self.feed_until(6.5)
        self.canvas.set_detections([{'bbox': [.2, .2, .3, .3]}])
        self.now += .1
        self.canvas.set_frame(self.frame, 'next')
        self.assertEqual(self.canvas.status()['detections'], 1)
        self.canvas.set_detections([{'bbox': [.4, .3, .3, .3]}])
        self.assertAlmostEqual(self.canvas._boxes[0].x(), .2)
        self.now += .1
        self.canvas.status()
        self.assertGreater(self.canvas._boxes[0].x(), .2)
        self.assertLess(self.canvas._boxes[0].x(), .4)
        self.feed_until(7.5)
        self.assertEqual(self.canvas.status()['detections'], 0)

    def test_thermal_color_is_localized_and_detection_has_no_rectangular_border(self):
        self.frame = QImage(192, 256, QImage.Format.Format_Grayscale8)
        self.frame.fill(QColor('#808080'))
        self.canvas.start(effect='thermal')
        self.feed_until(6.5)
        self.canvas.set_detections([{'bbox': [.3, .35, .4, .3]}])
        self.feed_until(6.9)
        colored = self.canvas.grab().toImage()
        target = self.canvas.image_rect()
        self.canvas.set_effect('plain')
        plain = self.canvas.grab().toImage()

        def channels_at(picture, x, y):
            pixel = picture.pixelColor(round(target.left()+x*target.width()),
                                       round(target.top()+y*target.height()))
            return pixel.red(), pixel.green(), pixel.blue()

        center = channels_at(colored, .5, .5)
        self.assertGreater(max(center)-min(center), 15,
                           'The detected center should carry thermal color')
        # Warm color is a localized lens with soft corners, not a rectangular
        # detection overlay. These points are well inside the mirror circle.
        for x, y in ((.15, .5), (.3, .35), (.7, .65)):
            actual, baseline = channels_at(colored, x, y), channels_at(plain, x, y)
            self.assertLessEqual(max(abs(a-b) for a, b in zip(actual, baseline)), 3)

    def test_manual_outline_changes_glass_without_detection_or_camera(self):
        self.canvas.start()
        before = self.canvas.grab().toImage()
        self.assertTrue(self.canvas.trigger_effect('outline', full_frame=True))
        after = self.canvas.grab().toImage()
        self.assertNotEqual(before, after)
        self.assertTrue(self.canvas.status()['manual_effect'])
        self.assertFalse(self.canvas.status()['live'])
        self.now += 3.
        self.assertFalse(self.canvas.status()['manual_effect'])


def save_visual_diagnostics(directory):
    """Save every presentation/effect with a synthetic fixture; no devices."""
    import json
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    app = QApplication.instance() or QApplication([])
    now = [100.]
    canvas = MirrorCanvas(clock=lambda: now[0])
    canvas.resize(1280, 720)
    canvas.show()
    canvas.start()
    frame = fixture_frame()
    reports = []
    stages = [('synthetic_intro_glass', 4.5, 'plain'),
              ('synthetic_halfway_fade', 5.75, 'plain'),
              ('synthetic_live_grayscale', 6.5, 'plain'),
              ('synthetic_halo', 7.5, 'halo'),
              ('synthetic_trail', 8.5, 'trail'),
              ('synthetic_thermal', 9.5, 'thermal'),
              ('synthetic_food', 10.5, 'food')]
    for name, target, effect in stages:
        canvas.set_effect(effect)
        while now[0] < 100.+target-1e-8:
            now[0] = min(100.+target, now[0]+.05)
            canvas.set_frame(frame, frame_id=round(now[0], 6))
            if effect != 'plain':
                import math
                offset = .04*math.sin((now[0]-100.)*4.) if effect == 'trail' else 0.
                canvas.set_detections([{'bbox': [.23+offset, .18, .56, .43]}])
        app.processEvents()
        path = directory/f'{name}.png'
        assert canvas.grab().save(str(path)), path
        reports.append({'file': path.name, 'fixture': 'synthetic; not camera evidence', **canvas.status()})
    (directory/'synthetic_mirror_status.json').write_text(json.dumps(reports, indent=2)+'\n')
    canvas.stop()
    canvas.close()
    return reports


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--screenshots':
        for result in save_visual_diagnostics(sys.argv[2]):
            print(result['file'], result['phase'], result['alpha'])
    else:
        unittest.main()
