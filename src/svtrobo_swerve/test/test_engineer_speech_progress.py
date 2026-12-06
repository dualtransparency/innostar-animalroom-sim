"""Progress speech facts from simulated frames; no Qt/audio/control imports."""
from pathlib import Path
import math
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from engineer_speech_progress import ProgressNarrator


class Run:
    run_id = 'sim-progress-fixture'
    def __init__(self):
        self.xy = [0., 0.]
        self.plan = {'distance_m': 99999.}
    def frame(self):
        return {'base_pose': {'xyz': [*self.xy, 0.]}}


class ProgressTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.run = Run()
        self.observer = ProgressNarrator(clock=lambda: self.now)
        self.status = dict(source='simulation', hardware_execution_eligible=False,
                           elapsed_s=0., progress=0., state='running', stage='navigate')
    def observe(self, **updates):
        self.status.update(updates)
        return self.observer.observe_simulation(self.run, self.status)
    def advance(self, seconds=1., dx=.1, dy=0., **updates):
        self.now += seconds
        self.run.xy[0] += dx
        self.run.xy[1] += dy
        self.status['elapsed_s'] += seconds
        return self.observe(**updates)
    def walk(self, seconds):
        result = []
        for _ in range(seconds):
            result.extend(self.advance())
        return result
    def test_uses_observed_distance_not_plan_or_progress(self):
        self.observe()
        events = self.walk(20)
        self.assertEqual([e['key'] for e in events], ['journey_progress'])
        self.assertAlmostEqual(events[0]['details']['distance_m'], 2.)
        self.assertTrue(events[0]['details']['distance_complete'])
        self.assertEqual(events[0]['context'], 'simulation')
    def test_distance_sums_turns_not_start_end_displacement(self):
        self.observe()
        self.advance(dx=.3)
        self.advance(dx=0., dy=.4)
        self.advance(dx=-.3)
        self.assertAlmostEqual(self.observer.snapshot()['distance_m'], 1.)
    def test_stationary_does_not_generate_periodic_speech(self):
        self.observe()
        result = []
        for _ in range(100):
            result.extend(self.advance(dx=0.))
        self.assertEqual(result, [])
    def test_comments_and_progress_are_spaced_and_low_frequency(self):
        self.observe()
        events = self.walk(90)
        times = [e['details']['updated_monotonic_s'] for e in events]
        self.assertTrue(all(b-a >= 10. for a, b in zip(times, times[1:])))
        comments = [e for e in events if e['key'] == 'walking_comment']
        self.assertEqual([e['details']['variant'] for e in comments], ['continuing', 'monitoring'])
        self.assertEqual(comments[0]['details']['updated_monotonic_s'], 135.)
        self.assertLessEqual(len(events), 6)
    def test_pause_does_not_add_distance_or_emit(self):
        self.observe()
        self.walk(3)
        self.observe(state='paused')
        self.now += 30.
        self.assertEqual(self.observe(), [])
        self.assertTrue(self.observer.snapshot()['distance_complete'])
        self.assertAlmostEqual(self.observer.snapshot()['distance_m'], .3)
        self.observe(state='running')
        self.advance()
        self.assertAlmostEqual(self.observer.snapshot()['distance_m'], .4)
    def test_paused_pose_change_invalidates_total(self):
        self.observe()
        self.observe(state='paused')
        self.advance(dx=.1)
        self.assertFalse(self.observer.snapshot()['distance_complete'])
        self.assertEqual(self.observer.snapshot()['distance_m'], 0.)
    def test_resume_can_advance_before_next_observer_tick(self):
        self.observe()
        self.observe(state='paused')
        self.advance(state='running')
        self.assertTrue(self.observer.snapshot()['distance_complete'])
        self.assertAlmostEqual(self.observer.snapshot()['distance_m'], .1)
    def test_gap_prevents_total_and_does_not_bridge_distance(self):
        self.observe()
        self.advance(seconds=4., dx=.8)
        self.assertFalse(self.observer.snapshot()['distance_complete'])
        self.assertEqual(self.observer.snapshot()['distance_m'], 0.)
        events = self.walk(25)
        self.assertFalse(any(e['key'] == 'journey_progress' for e in events))
        self.assertEqual(self.observe(state='completed'), [])
    def test_teleport_and_zero_time_change_invalidate_total(self):
        for seconds, dx in ((1., 10.), (0., .1)):
            with self.subTest(seconds=seconds):
                self.setUp()
                self.observe()
                self.advance(seconds=seconds, dx=dx)
                self.assertFalse(self.observer.snapshot()['distance_complete'])
                self.assertEqual(self.observer.snapshot()['distance_m'], 0.)
    def test_backwards_time_invalidates_total(self):
        self.observe()
        self.advance()
        self.observe(elapsed_s=.1)
        self.assertFalse(self.observer.snapshot()['distance_complete'])
        self.setUp()
        self.observe()
        self.now -= 1.
        self.observe()
        self.assertFalse(self.observer.snapshot()['distance_complete'])
    def test_midrun_attachment_is_partial_and_historic_complete_silent(self):
        self.assertEqual(self.observe(elapsed_s=50., progress=.5), [])
        self.assertFalse(self.observer.snapshot()['distance_complete'])
        self.assertEqual(self.observe(state='completed'), [])
        self.setUp()
        self.assertEqual(self.observe(state='completed', elapsed_s=100.), [])
        self.assertEqual(self.observe(), [])
    def test_new_run_resets_total_and_summary_once(self):
        self.observe()
        self.walk(5)
        summary = self.observe(state='completed')
        self.assertEqual(summary[0]['key'], 'journey_summary')
        self.assertAlmostEqual(summary[0]['details']['distance_m'], .5)
        self.assertEqual(self.observe(), [])
        self.run.run_id = 'sim-new'
        self.assertEqual(self.observe(state='running', elapsed_s=0.), [])
        self.assertEqual(self.observer.snapshot()['distance_m'], 0.)
        self.assertTrue(self.observer.snapshot()['distance_complete'])
    def test_invalid_pose_and_missing_elapsed_cannot_make_total(self):
        self.observe()
        self.run.xy = [math.nan, 0.]
        self.observe()
        self.assertFalse(self.observer.snapshot()['distance_complete'])
        self.setUp()
        self.observe(elapsed_s=None)
        self.assertFalse(self.observer.snapshot()['distance_complete'])
    def test_wrong_source_and_hardware_eligible_are_rejected(self):
        for fields in ({'source': 'measured'}, {'hardware_execution_eligible': True}):
            self.setUp()
            self.observe()
            self.assertEqual(self.observe(**fields), [])
            self.assertFalse(self.observer.snapshot()['available'])
    def test_snapshot_expires_and_is_copied(self):
        self.observe()
        first = self.observer.snapshot()
        self.assertTrue(first['available'])
        first['distance_complete'] = False
        self.assertTrue(self.observer.snapshot()['distance_complete'])
        self.now += 3.1
        self.assertFalse(self.observer.snapshot()['available'])
    def test_invalid_progress_is_not_clamped_into_authoritative_value(self):
        self.observe(progress=1.5)
        self.assertIsNone(self.observer.snapshot()['progress'])
        self.observe(progress=True)
        self.assertIsNone(self.observer.snapshot()['progress'])
    def test_non_navigation_states_never_generate_comments(self):
        self.observe(stage='observe')
        events = self.walk(90)
        self.assertEqual(events, [])
    def test_patrol_or_lab_uses_parent_frame_and_elapsed(self):
        child = self.run
        for kind in ('patrol', 'lab'):
            with self.subTest(kind=kind):
                parent = SimpleNamespace(run_id=kind+'-parent', frame=child.frame,
                                         current_run=child, _engine=child)
                self.observer.observe_simulation(parent, self.status)
                child.xy[0] += .2
                self.now += 1.
                self.status['elapsed_s'] = 1.
                self.observer.observe_simulation(parent, self.status)
                self.assertAlmostEqual(self.observer.snapshot()['distance_m'], .2)
                self.status['elapsed_s'] = 0.


if __name__ == '__main__':
    unittest.main()
