"""Exercise the real nested view classes without a robot model or motion client.

The dashboard's widgets are defined inside run_dashboard. Compile only those
class definitions from its AST, so this check cannot construct a renderer,
read telemetry or create a physical client. Images are synthetic color bars.
"""
import ast
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
try:
    from PySide6.QtCore import Qt, QPointF, QRectF, Signal
    from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPolygonF
    from PySide6.QtWidgets import QApplication, QLabel, QSizePolicy, QWidget
    from twin_dashboard import (finite, grid_indices, grid_step, pixel_to_world,
                                plot_transform, world_to_pixel)
except ImportError:
    QApplication = None


@unittest.skipIf(QApplication is None, 'Use .venv-whole-robot for Qt checks')
class DashboardViewWidgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        source = ROOT / 'scripts/twin_dashboard.py'
        tree = ast.parse(source.read_text())
        dashboard = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                         and node.name == 'run_dashboard')
        classes = [node for node in dashboard.body if isinstance(node, ast.ClassDef)
                   and node.name in ('Viewport', 'TrailCanvas')]
        namespace = dict(globals())
        exec(compile(ast.Module(body=classes, type_ignores=[]), str(source), 'exec'), namespace)
        cls.Viewport, cls.TrailCanvas = namespace['Viewport'], namespace['TrailCanvas']

    def show(self, widget):
        self.addCleanup(widget.close)
        widget.show()
        self.app.processEvents()

    def test_viewport_fills_area_with_aspect_correct_center_crop(self):
        widget = self.Viewport(SimpleNamespace(distance=2., azimuth=135., elevation=-12., lookat=[0., 0., 0.]))
        image = QImage(400, 200, QImage.Format.Format_RGB888)
        image.fill(QColor('#0000FF'))
        painter = QPainter(image)
        painter.fillRect(0, 0, 100, 200, QColor('#FF0000'))
        painter.fillRect(300, 0, 100, 200, QColor('#00FF00'))
        painter.fillRect(0, 0, 400, 40, QColor('#00FFFF'))
        painter.fillRect(0, 160, 400, 40, QColor('#FFFF00'))
        painter.end()
        widget.resize(320, 320)
        widget.show_image(image)
        self.show(widget)
        square = widget.grab().toImage()
        self.assertEqual(square.pixelColor(10, 160), QColor('#0000FF'))
        self.assertEqual(square.pixelColor(310, 160), QColor('#0000FF'))
        self.assertEqual(square.pixelColor(160, 10), QColor('#00FFFF'))
        self.assertEqual(square.pixelColor(160, 310), QColor('#FFFF00'))
        widget.resize(640, 160)
        self.app.processEvents()
        wide = widget.grab().toImage()
        self.assertEqual(wide.pixelColor(10, 80), QColor('#FF0000'))
        self.assertEqual(wide.pixelColor(630, 80), QColor('#00FF00'))
        self.assertEqual(wide.pixelColor(320, 10), QColor('#0000FF'))
        self.assertEqual(wide.pixelColor(320, 150), QColor('#0000FF'))
        widget.clear()
        self.app.processEvents()
        self.assertIsNone(widget.image)

    def test_map_zoom_is_pointer_anchored_and_manual_view_survives_data_updates(self):
        widget = self.TrailCanvas()
        widget.resize(640, 300)
        widget.live = dict(segments=[dict(points=[dict(x_m=0., y_m=0.), dict(x_m=4., y_m=4.)])])
        widget.sim = [(2., 1.), (3., 4.)]
        widget.goals = [(2., 2.)]
        self.show(widget)
        anchor = QPointF(490., 90.)
        before = pixel_to_world(anchor.x(), anchor.y(), widget.transform, widget.width(), widget.height())
        widget.zoom_by(1.7, anchor)
        self.app.processEvents()
        after = pixel_to_world(anchor.x(), anchor.y(), widget.transform, widget.width(), widget.height())
        self.assertAlmostEqual(before[0], after[0])
        self.assertAlmostEqual(before[1], after[1])
        center, scale = widget.center_override, widget.transform[2]
        widget.pan_last = QPointF(100., 100.)
        widget.mouseMoveEvent(SimpleNamespace(position=lambda: QPointF(125., 80.)))
        self.app.processEvents()
        self.assertAlmostEqual(widget.center_override[0], center[0]-25./scale)
        self.assertAlmostEqual(widget.center_override[1], center[1]-20./scale)
        frozen = widget.transform
        widget.live['segments'][0]['points'].append(dict(x_m=1000., y_m=1000.))
        widget.update()
        self.app.processEvents()
        self.assertEqual(widget.transform, frozen)
        self.assertEqual(widget.goals, [(2., 2.)])
        widget.fit()
        self.app.processEvents()
        self.assertIsNone(widget.center_override)
        self.assertNotEqual(widget.transform, frozen)

    def test_route_focus_ignores_distant_history_and_robot_follows_preview(self):
        widget = self.TrailCanvas()
        widget.resize(640, 300)
        widget.live = dict(segments=[dict(points=[dict(x_m=-1000., y_m=-1000.)])],
                           current=dict(x_m=-1000., y_m=-1000.))
        widget.sim = [(2., 1.), (3., 4.)]
        widget.current_sim = dict(x_m=2., y_m=1.)
        self.show(widget)
        all_scale = widget.transform[2]
        widget.fit_route()
        self.app.processEvents()
        self.assertGreater(widget.transform[2], all_scale * 10.)
        self.assertEqual(widget.center_override, (2.5, 2.5))
        for x, y in widget.sim:
            p = widget.xy(x, y)
            self.assertGreater(p.x(), 0.)
            self.assertLess(p.x(), widget.width())
            self.assertGreater(p.y(), 0.)
            self.assertLess(p.y(), widget.height())
        widget.focus_current()
        self.app.processEvents()
        self.assertEqual(widget.center_override, (2., 1.))
        widget.goals = [(10., 11.), (10., 12.)]
        widget.route_origin = (10., 10.)
        widget.fit_route()
        self.app.processEvents()
        self.assertEqual(widget.center_override, (10., 11.))


if __name__ == '__main__':
    unittest.main()
