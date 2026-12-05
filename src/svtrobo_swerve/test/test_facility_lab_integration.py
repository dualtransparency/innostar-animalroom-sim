"""Laboratory wiring with inert Qt/pose fixtures; no MuJoCo model or hardware."""
import copy
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from PySide6.QtWidgets import QApplication, QLabel
from PySide6.QtTest import QSignalSpy
from animalroom_panel import FacilityPanel
from animalroom_workspace import FacilityWorkspace
from facility_execution import load_profile, make_lab_plan
from facility_execution_preview import LabExecutionRun
from facility_lab_scene import build_lab_assets, lab_resources


class LabIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def fixture(self):
        plan = make_lab_plan(load_profile('lab'), [1., 2., .4])
        _, scene = build_lab_assets(plan['profile'], plan['start_pose_xyyaw'])
        frame = LabExecutionRun(plan).frame()
        w = FacilityWorkspace.__new__(FacilityWorkspace)
        w.busy, w.scenario, w.plan, w.run = False, 'lab', None, None
        w.window = NS(trial_status={}, plan_title=QLabel(), notice=QLabel())
        w.panel = FacilityPanel(); w.panel.set_scene('lab', scene)
        self.addCleanup(w.panel.deleteLater)
        w.pose = NS(scene=scene, frame=lambda:copy.deepcopy(frame))
        w.execution_frame = copy.deepcopy(frame)
        w.map = NS(set_route=Mock(), set_target=Mock())
        w.validation_label = QLabel()
        w._update_actions = Mock()
        w.stop = Mock()
        w._set_obstacles = Mock()
        w._apply_sim_frame = Mock()
        w.reset_camera = Mock()
        w._error = Mock()
        w._job = lambda fn, callback: callback(fn())
        return w, plan

    def test_lab_scene_and_semantic_loader_share_assets_without_animals(self):
        import animalroom_scene
        import animalroom_mission
        with tempfile.TemporaryDirectory() as folder:
            resources = lab_resources(load_profile('lab'), [1., 2., .4], cache_dir=folder)
            with patch('facility_lab_scene.lab_resources', return_value=resources):
                self.assertIsNone(animalroom_scene.scenario_resources('lab')['animal_motion'])
                scene, digest = animalroom_mission._load_scene('lab')
                self.assertEqual(scene['robot_spawn'], [1., 2., .4])
                self.assertEqual(scene['doors'], [])
                self.assertEqual(scene['config']['profile']['width_m'], 3.)
                self.assertEqual(len(digest), 64)

    def test_lab_panel_is_intention_only_and_preserves_mission_files(self):
        w, plan = self.fixture()
        spies = [QSignalSpy(s) for s in (w.panel.run_requested, w.panel.plan_requested,
                                        w.panel.scene_requested)]
        w.panel.set_scene('lab', w.pose.scene)
        self.assertTrue(all(s.count() == 0 for s in spies))
        self.assertEqual(w.panel.plan_button.text(), 'Build lab workflow')
        self.assertTrue(w.panel.plan_button.isEnabled())
        self.assertTrue(w.panel.target_combo.isHidden())
        self.assertEqual(w.panel.queue_header.text(), 'Mission files')
        self.assertFalse(w.panel.load_mission_button.isHidden())
        self.assertTrue(w.panel.restore_mission_button.isHidden())

    def test_adoption_same_scene_never_autoruns(self):
        w, plan = self.fixture()
        w._start_run = Mock()
        self.assertTrue(w.adopt_lab_plan(plan))
        self.assertEqual(w.plan['plan_hash'], plan['plan_hash'])
        self.assertIsNone(w.run)
        self.assertIn('Laboratory', w.panel.plan_summary.text())
        w._start_run.assert_not_called()

    def test_adoption_changed_template_requests_matching_async_scene(self):
        w, plan = self.fixture()
        changed = make_lab_plan(load_profile('lab', {'length_m': 7.}), [3., 2., .2])
        w.select_scene = Mock(return_value=True)
        self.assertTrue(w.adopt_lab_plan(changed))
        w.select_scene.assert_called_once_with('lab', pending_plan=changed)
        self.assertIsNone(w.plan)
        self.assertIsNone(w.run)

    def test_busy_physical_status_blocks_plan_replacement(self):
        w, plan = self.fixture()
        w.window.trial_status = {'can_stop': True}
        w.select_scene = Mock()
        self.assertFalse(w.adopt_lab_plan(plan))
        self.assertIsNone(w.plan)
        w.select_scene.assert_not_called()

    def test_preview_dispatches_lab_task_timeline_and_changes_only_fake_pose(self):
        w, plan = self.fixture()
        w._planned(plan)
        w._start_run(True)
        self.assertIsInstance(w.run, LabExecutionRun)
        self.assertTrue(w.previewing)
        self.assertEqual(w.run.task['profile_id'], 'lab')
        self.assertFalse(w.run.status()['physical_execution_available'])
        w._apply_sim_frame.assert_called_once()
        w.run.advance(1.)
        self.assertGreater(w.run.elapsed_s, 0.)

    def test_saved_lab_load_adopts_template_without_cage_queue_or_autorun(self):
        w, plan = self.fixture()
        w._planned(plan)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'mission.json'
            w.save_mission(path)
            self.assertEqual(json.loads(path.read_text())['kind'], 'dengo_lab_mission')
            w.scenario = 'dog'
            w.adopt_lab_plan = Mock()
            w.panel.set_queue = Mock(side_effect=AssertionError('Lab plan is not an upper-cage queue'))
            w.load_mission(path)
            w.adopt_lab_plan.assert_called_once_with(plan)
            self.assertIsNone(w.run)


if __name__ == '__main__':
    unittest.main()
