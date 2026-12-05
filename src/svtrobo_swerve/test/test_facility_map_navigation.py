"""Map interaction checks. Qt only: no robot/model, CAN or motion services."""
import os
from pathlib import Path
import sys
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))

from PySide6.QtCore import QPoint, QPointF, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from animalroom_panel import FacilityMap


class FacilityMapNavigationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.map = FacilityMap()
        self.map.resize(480, 280)
        self.map.set_scene({'bounds': [-10., -10., 20., 20.]})
        self.map.show()
        self.app.processEvents()

    def tearDown(self):
        self.map.close()

    def draw(self):
        self.app.processEvents()
        self.map.grab()

    def test_initial_pose_gets_local_view_without_following_each_tick(self):
        self.map.set_pose([2., 3., 0.])
        self.assertEqual(self.map._view_bounds, (0., 1., 4., 5.))
        self.draw()
        builds = self.map._static_build_count
        self.map.set_pose([2.2, 3.1, .3])
        self.draw()
        self.assertEqual(self.map._static_build_count, builds)
        self.assertEqual(self.map._view_bounds, (0., 1., 4., 5.))
        self.map.fit_view()
        self.map.set_pose([2.4, 3.2, .4])
        self.assertIsNone(self.map._view_bounds)

    def test_initial_spawn_frames_room_without_inventing_robot_feedback(self):
        self.map.set_scene({'bounds': [-10., -10., 20., 20.],
                            'robot_spawn': [2., 3., 0.],
                            'rooms': [{'bounds': [0., 0., 4., 5.]}]})
        self.assertEqual(self.map._view_bounds, (-.5, -.5, 4.5, 5.5))
        self.assertIsNone(self.map._pose)

    def test_wheel_keeps_route_point_under_pointer_after_pan(self):
        self.map.set_route([[0., 0.], [3., 1.]])
        QTest.mousePress(self.map, Qt.MouseButton.LeftButton, pos=QPoint(150, 100))
        QTest.mouseMove(self.map, QPoint(180, 120))
        QTest.mouseRelease(self.map, Qt.MouseButton.LeftButton, pos=QPoint(180, 120))
        self.draw()
        before = self.map._xy(1.5, .5)
        event = QWheelEvent(before, QPointF(self.map.mapToGlobal(before.toPoint())),
                            QPoint(), QPoint(0, 120), Qt.MouseButton.NoButton,
                            Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)
        self.app.sendEvent(self.map, event)
        self.draw()
        after = self.map._xy(1.5, .5)
        self.assertGreater(self.map._zoom, 1.)
        self.assertAlmostEqual(before.x(), after.x(), places=6)
        self.assertAlmostEqual(before.y(), after.y(), places=6)
        self.assertEqual(self.map._route, [(0., 0.), (3., 1.)])

    def test_all_drag_buttons_pan_without_changing_route_coordinates(self):
        route = [(0., 0.), (2., 1.)]
        self.map.set_route(route)
        for button in (Qt.MouseButton.LeftButton, Qt.MouseButton.MiddleButton, Qt.MouseButton.RightButton):
            with self.subTest(button=button):
                self.map.fit_route()
                QTest.mousePress(self.map, button, pos=QPoint(160, 100))
                QTest.mouseMove(self.map, QPoint(200, 125))
                QTest.mouseRelease(self.map, button, pos=QPoint(200, 125))
                self.assertEqual(self.map._pan, [40., 25.])
                self.assertEqual(self.map._route, route)
                self.assertIsNone(self.map._last)

    def test_route_updates_preserve_manual_view_until_explicit_fit(self):
        self.map.set_route([[0., 0.], [2., 1.]])
        self.map.zoom_by(2., QPointF(120, 100))
        view = (self.map._view_bounds, self.map._zoom, tuple(self.map._pan))
        self.map.set_pose([1., 0., 0.])
        self.map.set_route([[1., 0.], [6., 4.]])
        self.assertEqual((self.map._view_bounds, self.map._zoom, tuple(self.map._pan)), view)
        self.map.fit_route()
        self.draw()
        for point in self.map._route:
            self.assertTrue(self.map.rect().contains(self.map._xy(*point).toPoint()))
        self.assertEqual(self.map._zoom, 1.)
        self.assertEqual(self.map._pan, [0., 0.])
        self.map.set_route([[0., 0.], [10., 4.]])
        self.assertEqual(self.map._view_bounds, (-2., -2., 12., 6.))


if __name__ == '__main__':
    unittest.main()
