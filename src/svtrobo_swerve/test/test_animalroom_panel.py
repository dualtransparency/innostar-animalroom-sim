"""Operator-state regression checks; no model, device or motion service used."""
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))

from PySide6.QtCore import Qt
from PySide6.QtTest import QSignalSpy, QTest
from PySide6.QtWidgets import QApplication

from animalroom_panel import FacilityPanel, FacilityMap


SCENE = {
    'bounds': [-2., -2., 8., 8.],
    'rooms': [{'id': '1308', 'bounds': [0., 0., 3., 4.]},
              {'id': '1309', 'bounds': [4., 0., 7., 4.]}],
    'inspection_targets': [
        {'id': 'OBS-1308-L-D-1', 'room_id': '1308', 'compartment_id': '1308-L-D-1', 'position': [1., 1., .6]},
        {'id': 'OBS-1308-L-U-1', 'room_id': '1308', 'compartment_id': '1308-L-U-1', 'position': [1., 1., 1.62]},
        {'id': 'OBS-1309-R-U-1', 'room_id': '1309', 'compartment_id': '1309-R-U-1', 'position': [5., 1., 1.62]},
    ],
    'boxes': [{'center': [2., 3., 1.], 'size': [.2, 2., 2.], 'collision': True}],
}


class FacilityPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.panel = FacilityPanel()
        self.panel.resize(420, 600)
        self.panel.show()
        self.app.processEvents()

    def tearDown(self):
        self.panel.close()
        self.panel.deleteLater()
        self.app.processEvents()

    def test_setting_scene_and_state_emits_no_request(self):
        spies = [QSignalSpy(signal) for signal in
                 (self.panel.scene_requested, self.panel.selection_changed,
                  self.panel.plan_requested, self.panel.run_requested)]
        self.panel.set_scene('dog', SCENE)
        self.panel.set_plan({'title': 'Observe 1308', 'path_length_m': 2.5, 'duration_s': 20.})
        self.panel.set_status({'state': 'running', 'stage': 'navigate', 'elapsed_s': 2., 'duration_s': 20.})
        self.panel.set_status({'state': 'completed', 'result_path': '/tmp/simulated/result.json'})
        self.assertTrue(all(spy.count() == 0 for spy in spies))
        self.assertEqual(self.panel.selected_target_id(), 'OBS-1308-L-U-1')
        self.assertEqual(self.panel.progress.value(), 1000)
        self.assertIn('result.json', self.panel.result_label.text())

    def test_target_change_revokes_old_plan_and_filters_room(self):
        self.panel.set_scene('dog', SCENE)
        self.panel.set_plan({'title': 'Observe 1308'})
        spy = QSignalSpy(self.panel.selection_changed)
        self.panel.room_combo.setCurrentIndex(1)
        self.assertEqual(self.panel.target_combo.count(), 1)
        self.assertEqual(self.panel.selected_target_id(), 'OBS-1309-R-U-1')
        self.assertFalse(self.panel.run_button.isEnabled())
        self.assertFalse(self.panel.preview_button.isEnabled())
        self.assertEqual(spy.count(), 1)
        self.assertEqual(spy.at(0)[0], 'OBS-1309-R-U-1')

    def test_user_controls_emit_only_corresponding_intention(self):
        self.panel.set_scene('dog', SCENE)
        plan = QSignalSpy(self.panel.plan_requested)
        run = QSignalSpy(self.panel.run_requested)
        pause = QSignalSpy(self.panel.pause_requested)
        stop = QSignalSpy(self.panel.stop_requested)
        QTest.mouseClick(self.panel.plan_button, Qt.MouseButton.LeftButton)
        self.assertEqual(plan.count(), 1)
        self.assertEqual(run.count(), 0)
        self.panel.set_plan({'title': 'Cage inspection'})
        QTest.mouseClick(self.panel.run_button, Qt.MouseButton.LeftButton)
        self.assertEqual(run.count(), 1)
        self.panel.set_status({'state': 'running', 'stage': 'observe'})
        self.assertFalse(self.panel.scene_combo.isEnabled())
        self.assertFalse(self.panel.plan_button.isEnabled())
        QTest.mouseClick(self.panel.pause_button, Qt.MouseButton.LeftButton)
        self.assertEqual(pause.count(), 1)
        self.panel.set_status({'state': 'paused'})
        self.assertEqual(self.panel.pause_button.text(), 'Resume')
        self.assertTrue(self.panel.stop_button.isEnabled())
        QTest.mouseClick(self.panel.stop_button, Qt.MouseButton.LeftButton)
        self.assertEqual(stop.count(), 1)

    def test_load_error_restores_scene_choice_without_request(self):
        self.panel.set_scene('dog', SCENE)
        self.panel.scene_combo.setCurrentIndex(self.panel.scene_combo.findData('monkey'))
        spy = QSignalSpy(self.panel.scene_requested)
        self.panel.set_loading(True, 'Loading…')
        self.assertFalse(self.panel.scene_combo.isEnabled())
        self.panel.set_error('Scene could not load')
        self.assertTrue(self.panel.scene_combo.isEnabled())
        self.assertEqual(self.panel.scene_combo.currentData(), 'dog')
        self.assertFalse(self.panel.run_button.isEnabled())
        self.assertEqual(spy.count(), 0)

    def test_studio_hides_mission_actions_and_narrow_layout_fits(self):
        self.assertTrue(self.panel.details.isHidden())
        self.panel.set_scene('dog', SCENE)
        self.panel.resize(360, 600)
        self.app.processEvents()
        self.assertLessEqual(self.panel.minimumSizeHint().width(), 360)
        for button in (self.panel.plan_button, self.panel.run_button,
                       self.panel.preview_button, self.panel.pause_button,
                       self.panel.stop_button, self.panel.reset_button):
            self.assertGreaterEqual(button.height(), 44)
            self.assertGreater(button.width(), 40)
        for caption, combo in zip(self.panel.selector_labels,
                                  (self.panel.room_combo, self.panel.target_combo)):
            self.assertGreaterEqual(caption.width(), 44)
            self.assertLess(caption.geometry().right(), combo.geometry().left(),
                            'Combo must not obscure the room/cage label')
        self.panel.set_scene('studio')
        self.assertTrue(self.panel.details.isHidden())
        self.assertFalse(self.panel.run_button.isEnabled())

    def test_floorplan_preserves_map_coordinates(self):
        widget = FacilityMap()
        widget.resize(640, 260)
        widget.set_scene(SCENE)
        route = [[0., 0.], [1., 0.], [1., 1.]]
        widget.set_route(route)
        widget.set_pose([1., 1., .4])
        widget.set_target([1., 1.])
        widget.show()
        self.app.processEvents()
        image = widget.grab()
        self.assertFalse(image.isNull())
        widget._zoom = 2.
        widget._pan[:] = [20., 10.]
        widget.fit_view()
        self.assertEqual(widget._route, [(0., 0.), (1., 0.), (1., 1.)])
        self.assertEqual(widget._pose, (1., 1., .4))
        self.assertEqual(widget._pan, [0., 0.])
        widget.close()

    def test_map_focus_and_zoom_never_reanchor_route(self):
        widget = FacilityMap()
        widget.resize(640, 130)
        widget.set_scene(SCENE)
        route = [[0., 0.], [1., 0.], [1., 1.]]
        widget.set_route(route)
        self.assertEqual(widget._view_bounds, (-2., -2., 3., 3.))
        widget.set_target([2., 2.])
        widget.fit_route()
        self.assertEqual(widget._view_bounds, (-2., -2., 4., 4.))
        widget.set_pose([1., 1., .4])
        widget.focus_current()
        self.assertEqual(widget._view_bounds, (-.5, -.5, 3.5, 4.5))
        widget.zoom_by(2.)
        self.assertEqual(widget._zoom, 2.)
        bounds = widget._view_bounds
        widget.set_pose([1.1, 1.2, .5])
        self.assertEqual(widget._view_bounds, bounds, 'Live updates must not reset the chosen view')
        self.assertEqual(widget._zoom, 2.)
        self.assertEqual(widget._route, [(0., 0.), (1., 0.), (1., 1.)])
        widget.set_pose([-1., -1., 0.])
        widget.focus_current()
        self.assertEqual(widget._view_bounds, (-3., -3., 1., 1.))
        widget.fit_view()
        self.assertIsNone(widget._view_bounds)
        self.assertEqual(widget._route, [(0., 0.), (1., 0.), (1., 1.)])
        with self.assertRaises(ValueError):
            widget.zoom_by(float('nan'))
        widget.close()

    def test_queue_is_ordered_upper_only_and_revokes_old_plan(self):
        self.panel.set_scene('dog', SCENE)
        self.panel.set_plan({'title': 'Old single-target plan'})
        changed = QSignalSpy(self.panel.selection_changed)
        self.panel.add_room_button.click()
        self.assertEqual(self.panel.queued_target_ids(), ['OBS-1308-L-U-1'])
        self.assertFalse(self.panel.run_button.isEnabled())
        self.assertEqual(changed.count(), 1)
        self.panel.add_cage_button.click()  # No duplicate or redundant invalidation.
        self.assertEqual(changed.count(), 1)
        self.panel.room_combo.setCurrentIndex(1)
        self.panel.add_cage_button.click()
        self.assertEqual(self.panel.queued_target_ids(), ['OBS-1308-L-U-1', 'OBS-1309-R-U-1'])
        emitted = QSignalSpy(self.panel.plan_patrol_requested)
        self.panel.plan_patrol_button.click()
        self.assertEqual(emitted.count(), 1)
        self.assertEqual(emitted.at(0)[0], self.panel.queued_target_ids())
        independent = self.panel.queued_target_ids()
        independent.clear()
        self.assertEqual(len(self.panel.queued_target_ids()), 2)
        self.panel.queue_list.setCurrentRow(0)
        self.panel.remove_cage_button.click()
        self.assertEqual(self.panel.queued_target_ids(), ['OBS-1309-R-U-1'])
        self.panel.clear_queue_button.click()
        self.assertEqual(self.panel.queued_target_ids(), [])
        self.assertFalse(self.panel.plan_patrol_button.isEnabled())

    def test_queue_restore_is_silent_and_running_queue_cannot_edit(self):
        self.panel.set_scene('dog', SCENE)
        changed = QSignalSpy(self.panel.selection_changed)
        self.panel.set_queue(['OBS-1308-L-U-1', 'OBS-1308-L-U-1'])
        self.assertEqual(self.panel.queued_target_ids(), ['OBS-1308-L-U-1'])
        self.assertEqual(changed.count(), 0)
        with self.assertRaises(ValueError):
            self.panel.set_queue(['OBS-1308-L-D-1'])
        self.panel.set_status({'state': 'running', 'current_target_id': 'OBS-1308-L-U-1'})
        for button in (self.panel.add_cage_button, self.panel.add_room_button,
                       self.panel.remove_cage_button, self.panel.clear_queue_button,
                       self.panel.plan_patrol_button, self.panel.load_mission_button,
                       self.panel.restore_mission_button):
            self.assertFalse(button.isEnabled())
        self.assertTrue(self.panel.skip_button.isEnabled())
        self.assertTrue(self.panel.obstacle_button.isEnabled())
        self.assertIn('→', self.panel.queue_list.item(0).text())
        self.panel.set_status({'state': 'completed', 'completed_target_ids': ['OBS-1308-L-U-1']})
        self.assertIn('✓', self.panel.queue_list.item(0).text())
        self.assertFalse(self.panel.skip_button.isEnabled())

    def test_mission_and_obstacle_actions_only_emit_intents(self):
        self.panel.set_scene('dog', SCENE)
        self.panel.set_queue(['OBS-1308-L-U-1'])
        controls = ((self.panel.save_mission_button, self.panel.save_mission_requested),
                    (self.panel.load_mission_button, self.panel.load_mission_requested),
                    (self.panel.restore_mission_button, self.panel.restore_mission_requested),
                    (self.panel.clear_obstacles_button, self.panel.clear_obstacles_requested))
        for button, signal in controls:
            spy = QSignalSpy(signal)
            button.click()
            self.assertEqual(spy.count(), 1)
        obstacle = QSignalSpy(self.panel.obstacle_requested)
        self.panel.obstacle_button.click()
        self.assertEqual(obstacle.at(0)[0], {'kind': 'ahead'})
        self.panel.set_status({'state': 'paused'})
        skip = QSignalSpy(self.panel.skip_requested)
        self.panel.skip_button.click()
        self.assertEqual(skip.count(), 1)

    def test_blocked_patrol_can_resume_skip_or_stop_without_editing(self):
        self.panel.set_scene('dog', SCENE)
        self.panel.set_queue(['OBS-1308-L-U-1'])
        self.panel.set_status({'state': 'blocked', 'total_targets': 3,
                               'completed_count': 1, 'skipped_count': 1,
                               'blocked_reason': 'No collision-free connection'})
        for button in (self.panel.pause_button, self.panel.skip_button,
                       self.panel.stop_button, self.panel.clear_obstacles_button):
            self.assertTrue(button.isEnabled())
        for widget in (self.panel.scene_combo, self.panel.room_combo, self.panel.add_cage_button,
                       self.panel.remove_cage_button, self.panel.plan_patrol_button):
            self.assertFalse(widget.isEnabled())
        self.assertEqual(self.panel.pause_button.text(), 'Resume')
        self.assertIn('1/3 cages complete', self.panel.status_label.text())
        self.assertIn('No collision-free connection', self.panel.status_label.text())

    def test_obstacle_and_progress_overlay_preserves_coordinates(self):
        widget = FacilityMap()
        widget.set_scene(SCENE)
        widget.set_route([[0., 0.], [1., 1.]])
        bounds = widget._view_bounds
        obstacles = [{'x': .5, 'y': .5, 'radius_m': .2},
                     {'x': 0., 'y': 0., 'radius_m': -1.}]
        widget.set_obstacles(obstacles)
        widget.set_progress({'completed_target_ids': ['OBS-1308-L-U-1']})
        self.assertEqual(widget._obstacles, [obstacles[0]])
        obstacles[0]['x'] = 100.
        self.assertEqual(widget._obstacles[0]['x'], .5)
        self.assertEqual(widget._route, [(0., 0.), (1., 1.)])
        self.assertEqual(widget._view_bounds, bounds)
        widget.resize(420, 180)
        widget.show()
        self.app.processEvents()
        self.assertFalse(widget.grab().isNull())
        widget.set_obstacles([])
        self.assertFalse(widget._obstacles)
        widget.close()

    def test_map_static_cache_survives_robot_updates_but_invalidates_view(self):
        widget = FacilityMap()
        widget.resize(420, 180)
        widget.set_scene(SCENE)
        widget.set_pose([0., 0., 0.])
        widget.show()
        self.app.processEvents()
        widget.grab()
        built = widget._static_build_count
        self.assertGreater(built, 0)
        for i in range(5):
            widget.set_pose([i*.1, 0., 0.])
            widget.grab()
        self.assertEqual(widget._static_build_count, built)
        widget.set_obstacles([{'x': 1., 'y': 2., 'radius_m': .2}])
        widget.grab()
        self.assertEqual(widget._static_build_count, built)
        for change in (lambda: widget.zoom_by(1.5), lambda: widget.resize(460, 180),
                       lambda: widget.set_scene(SCENE)):
            change()
            widget.grab()
            self.assertGreater(widget._static_build_count, built)
            built = widget._static_build_count
        widget.close()

    def test_unchanged_map_inputs_and_queue_status_do_not_rebuild(self):
        widget = FacilityMap()
        widget.set_scene(SCENE)
        widget.set_pose([1., 1., 0.])
        widget.set_target([2., 2.])
        widget.set_obstacles([{'x': 1., 'y': 2., 'radius_m': .2}])
        widget.set_progress({'current_target_id': 'OBS-1308-L-U-1'})
        with patch.object(widget, 'update') as repaint:
            widget.set_pose([1., 1., 0.])
            widget.set_target([2., 2.])
            widget.set_obstacles([{'x': 1., 'y': 2., 'radius_m': .2}])
            widget.set_progress({'current_target_id': 'OBS-1308-L-U-1', 'elapsed_s': 50.})
            self.assertEqual(repaint.call_count, 0)
            widget.set_pose(None)
            self.assertEqual(repaint.call_count, 1)
        self.panel.set_scene('dog', SCENE)
        self.panel.set_queue(['OBS-1308-L-U-1'])
        with patch.object(self.panel, '_refresh_queue', wraps=self.panel._refresh_queue) as rebuild:
            for elapsed in range(20):
                self.panel.set_status({'state': 'running', 'current_target_id': 'OBS-1308-L-U-1',
                                       'elapsed_s': elapsed})
            self.assertEqual(rebuild.call_count, 1)
            self.panel.set_status({'state': 'completed', 'completed_target_ids': ['OBS-1308-L-U-1']})
            self.assertEqual(rebuild.call_count, 2)
        widget.close()


if __name__ == '__main__':
    unittest.main()
