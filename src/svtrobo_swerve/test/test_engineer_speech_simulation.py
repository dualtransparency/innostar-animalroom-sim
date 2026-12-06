"""Simulation speech transition checks with no GUI, audio or robot clients."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))

from animalroom_workspace import FacilityWorkspace
from engineer_speech_events import announcement


class SimulationSpeechTests(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.workspace = SimpleNamespace(
            run=object(), execution=SimpleNamespace(physical_display=False),
            _voice_run_state=None, _voice=lambda key: self.events.append(key))

    def observe(self, state):
        FacilityWorkspace._observe_sim_voice(self.workspace, {'state':state})

    def test_initial_snapshot_is_not_replayed(self):
        self.observe('running')
        self.observe('running')
        self.assertEqual(self.events, [])

    def test_initial_running_transition_uses_start(self):
        self.workspace._voice_run_state = 'idle'
        self.observe('running')
        self.observe('running')
        self.assertEqual(self.events, ['sim_started'])

    def test_pause_resume_is_not_a_second_start(self):
        self.workspace._voice_run_state = 'running'
        self.observe('paused')
        self.observe('paused')
        self.observe('running')
        self.observe('running')
        self.assertEqual(self.events, ['sim_paused','sim_resumed'])

    def test_blocked_resume_uses_resume(self):
        self.workspace._voice_run_state = 'blocked'
        self.observe('running')
        self.assertEqual(self.events, ['sim_resumed'])

    def test_completion_is_only_announced_once(self):
        self.workspace._voice_run_state = 'running'
        self.observe('completed')
        self.observe('completed')
        self.assertEqual(self.events, ['sim_completed'])

    def test_physical_display_cannot_emit_simulated_success(self):
        self.workspace._voice_run_state = 'running'
        self.workspace.execution.physical_display = True
        self.observe('completed')
        self.assertEqual(self.events, [])
        self.assertIsNone(self.workspace._voice_run_state)

    def test_resume_text_is_natural_while_context_stays_explicit(self):
        event = announcement('sim_resumed',context='simulation',now=10.)
        self.assertIsNotNone(event)
        self.assertEqual(event.text, '继续执行。')
        self.assertEqual(event.context,'simulation')
        self.assertNotIn('仿真',event.text)
        self.assertNotIn('真机',event.text)


if __name__ == '__main__':
    unittest.main()
