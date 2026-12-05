"""Offline presentation checks: source isolation, view controls, readable popups."""
import os
from pathlib import Path
import sys
import unittest

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
try:
    from PySide6.QtGui import QColor, QImage, QPalette
    from PySide6.QtWidgets import QApplication, QComboBox, QWidget
    from dengo_theme import install_combo_palette
    from twin_display_mode import RobotDisplay
except ImportError:
    QApplication = None


@unittest.skipIf(QApplication is None, 'Use .venv-whole-robot for Qt checks')
class PresentationSourceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def make_widget(self):
        widget = RobotDisplay()
        self.addCleanup(widget.close)
        return widget

    @staticmethod
    def image():
        image = QImage(48, 32, QImage.Format.Format_RGB888)
        image.fill(0xAA5522)
        return image

    def test_simulation_and_measured_data_remain_separate(self):
        widget = self.make_widget()
        events = []
        widget.stop_requested.connect(lambda: events.append('stop'))
        image = self.image()
        measured = dict(camera=dict(valid=True, eyes=dict(left=True), fps=15.),
                        thermal=dict(valid=True, image_valid=True, available=True,
                                     min_c=20., max_c=35., center_c=23.),
                        robot=dict(feedback_count=14, enabled_count=0))
        widget.set_data(measured, dict(left=image, thermal=image))
        widget.set_robot_image(image)
        self.assertIn('35.0', widget.thermal_metrics.text())
        frame = dict(base_pose=dict(xyz=[2., 3., 0.], quaternion_wxyz=[1., 0., 0., 0.]))
        status = dict(state='running', stage='observe', progress=.4, target_id='cage-1', elapsed_s=8.)
        captures = dict(rgb=dict(image=image, captured_sim_s=7., target_id='cage-1'))
        scene = dict(bounds_xy_m=[0, 0, 20, 10], walls=[], rooms=[])
        widget.set_facility_state(status, frame, scenario='mice', scene=scene,
                                  route=[[1., 2.], [2., 3.]], travelled_m=1.2, images=captures)
        self.assertEqual(widget.presentation_source, 'simulation')
        self.assertIsNone(widget.robot_image.image)
        self.assertIsNone(widget.thermal_image.image)
        self.assertNotIn('35.0', widget.thermal_metrics.text())
        self.assertEqual(widget.imu.data, {})
        self.assertEqual(widget.chassis_plot.chassis, {})
        self.assertEqual(widget.path_value.text(), '1.20')
        self.assertEqual(widget.speed_value.text(), '—')
        self.assertIn('SIMULATION', widget.footer_source.text())
        self.assertEqual(widget.rgb_status.text(), 'Sim capture')
        self.assertIn('7.0 s', widget.rgb_note.text())
        self.assertIn('No synthetic temperature', widget.thermal_note.text())
        self.assertIsNone(widget.depth_image.image)
        self.assertTrue(widget.stop_button.isEnabled())
        self.assertEqual(events, [])
        widget.set_facility_image(image)
        self.assertIs(widget.robot_image.image, image)
        widget.refresh_vision()  # An unrelated vision refresh must not reintroduce measurements.
        self.assertEqual(widget.rgb_status.text(), 'Sim capture')
        self.assertIsNone(widget.thermal_image.image)
        widget.stop_button.click()
        self.assertEqual(events, ['stop'])
        widget.set_facility_state(dict(status, state='completed'), frame, scene=scene)
        self.assertFalse(widget.stop_button.isEnabled())
        self.assertIsNone(widget.camera_images['left'].image)
        widget.set_data(measured, dict(left=image, thermal=image))
        self.assertEqual(widget.presentation_source, 'measured')
        self.assertIs(widget.map_stack.currentWidget(), widget.trail)
        self.assertIsNone(widget.robot_image.image)
        self.assertEqual(widget.stop_button.text(), 'Stop task')
        self.assertEqual(widget.rgb_status.text(), '15.0 fps')
        self.assertIn('35.0', widget.thermal_metrics.text())
        self.assertIn('LIVE OBSERVATION', widget.footer_source.text())
        self.assertEqual(events, ['stop'])
        widget.set_facility_image(image)  # First render can precede a status tick.
        self.assertEqual(widget.presentation_source, 'simulation')
        self.assertIsNone(widget.thermal_image.image)
        self.assertNotIn('35.0', widget.thermal_metrics.text())
        self.assertIs(widget.robot_image.image, image)
        widget.set_facility_state(status, frame, scene=scene)
        self.assertIs(widget.robot_image.image, image)

    def test_facility_status_refresh_keeps_map_zoom_and_route(self):
        widget = self.make_widget()
        scene = dict(bounds_xy_m=[0, 0, 20, 10], walls=[], rooms=[])
        frame = dict(base_pose=dict(xyz=[2., 3., 0.], quaternion_wxyz=[1., 0., 0., 0.]))
        route = [[1., 2.], [2., 3.]]
        for state in ('running', 'paused'):
            widget.set_facility_state(dict(state=state), frame, scene=scene, route=route)
            if state == 'running':
                widget._map_action('zoom_by', 1.25)
                saved_zoom = widget.facility_map._zoom
            else:
                self.assertEqual(widget.facility_map._zoom, saved_zoom)
        self.assertEqual(widget.facility_map._route, [(1., 2.), (2., 3.)])
        self.assertTrue(widget.robot_image.cover)
        self.assertEqual(widget.robot_image.background, '#080A0D')
        self.assertEqual(widget.masthead_title.text(), 'Innostar Animal Care')

    def test_combo_popup_created_later_overrides_inherited_black_text(self):
        helper = install_combo_palette(self.app)
        self.assertIs(helper, install_combo_palette(self.app))
        parent = QWidget()
        self.addCleanup(parent.close)
        original_palette = QPalette(parent.palette())
        parent.setStyleSheet('QComboBox QAbstractItemView {background:#000; color:#000;}')
        combo = QComboBox(parent)
        combo.addItems(['Mouse facility', 'Macaque facility'])
        parent.show()
        combo.showPopup()
        self.app.processEvents()
        view = combo.view()
        self.assertTrue(view.property('dengoReadablePopup'))
        self.assertIn('color:#F5F2E9', view.styleSheet())
        for group in (QPalette.ColorGroup.Active, QPalette.ColorGroup.Inactive):
            self.assertEqual(view.palette().color(group, QPalette.ColorRole.Text), QColor('#F5F2E9'))
            self.assertEqual(view.palette().color(group, QPalette.ColorRole.Base), QColor('#171A20'))
        self.assertNotEqual(view.palette().color(QPalette.ColorGroup.Disabled, QPalette.ColorRole.Text),
                            view.palette().color(QPalette.ColorGroup.Disabled, QPalette.ColorRole.Base))
        self.assertEqual(parent.palette(), original_palette)
        combo.hidePopup()

    def test_actual_facility_popup_paints_light_text_without_overlapping_rows(self):
        from animalroom_panel import FacilityPanel
        from twin_dashboard import STYLE
        original_style = self.app.styleSheet()
        self.addCleanup(lambda: self.app.setStyleSheet(original_style))
        self.app.setStyleSheet(STYLE)
        install_combo_palette(self.app)
        panel = FacilityPanel()
        self.addCleanup(panel.close)
        panel.resize(420, 700)
        panel.show()
        panel.scene_combo.showPopup()
        self.app.processEvents()
        view = panel.scene_combo.view()
        self.assertNotEqual(view.itemDelegate().metaObject().className(), 'QComboMenuDelegate')
        model = panel.scene_combo.model()
        rows = [view.visualRect(model.index(i, 0)) for i in range(model.rowCount())]
        for first, second in zip(rows, rows[1:]):
            self.assertLess(first.bottom(), second.top())
        rendered = view.viewport().grab().toImage()
        text_area = rows[1].intersected(rendered.rect())
        light_pixels = sum(1 for y in range(text_area.top(), text_area.bottom()+1)
                           for x in range(text_area.left(), text_area.right()+1)
                           if (rendered.pixelColor(x, y).red() > 200
                               and rendered.pixelColor(x, y).green() > 190
                               and rendered.pixelColor(x, y).blue() > 180))
        self.assertGreater(light_pixels, 10, 'The real popup delegate rendered dark text on a dark background')
        panel.scene_combo.hidePopup()


if __name__ == '__main__':
    unittest.main()
