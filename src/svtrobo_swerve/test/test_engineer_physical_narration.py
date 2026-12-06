"""Pure snapshot narration checks: no Qt, audio, device, or control clients."""
import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from engineer_physical_narration import PhysicalNarrator


class Clock:
    def __init__(self): self.now = 100.
    def __call__(self): return self.now


class PhysicalNarratorTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.narrator = PhysicalNarrator(clock=self.clock, boot_id='boot')
        self.state = dict(boot_id='boot', session_id='session', request_id='trip',
            monotonic_s=100., phase='preparing', stage='request_accepted',
            stop_confirmed=False, result={})
        self.current = dict(identity=dict(boot_id='boot', session_id='odom', calibration_id='cal'),
            frame='odom', child_frame='base_link', path_m=8., x_m=0., y_m=0.,
            sample_time_s=100., source_stamp_ns=100e9, vx_m_s=0., vy_m_s=0.,
            gap_count=0, coverage_complete=True)
        self.odom = dict(valid=True, source='wheel_odometry', path_m=8., gap_count=0,
            current=self.current)

    def observe(self, dt=0., dx=0., **state):
        self.clock.now += dt
        self.state.update(state)
        self.state['monotonic_s'] = self.clock()
        self.current['sample_time_s'] = self.clock()
        self.current['source_stamp_ns'] = self.clock()*1e9
        self.current['path_m'] += abs(dx)
        self.current['x_m'] += dx
        self.current['vx_m_s'] = dx/dt if dt else 0.
        self.odom['path_m'] = self.current['path_m']
        return self.narrator.observe(dict(connected=True, state=copy.deepcopy(self.state)),
                                     copy.deepcopy(self.odom))

    def walk(self, seconds=21):
        self.observe()
        events = []
        for _ in range(seconds*2):
            events += self.observe(.5, .05, phase='running', stage='executing_segment')
        return events

    def test_progress_uses_session_delta_not_plan_or_initial_path(self):
        events = self.walk()
        self.assertEqual([event['key'] for event in events], ['journey_progress'])
        event = events[0]
        self.assertEqual(event['run_id'], 'boot:session:trip')
        self.assertEqual(event['context'], 'physical')
        self.assertAlmostEqual(event['details']['distance_m'], 2.)
        self.assertTrue(event['details']['distance_complete'])

    def test_attach_mid_running_never_claims_whole_trip(self):
        self.state.update(phase='running', stage='executing_segment')
        self.assertEqual(self.walk(22), [])
        self.assertIsNone(self.narrator.snapshot()['distance_m'])

    def test_summary_once_only_after_completed_and_confirmed_stop(self):
        self.walk(2)
        self.assertEqual(self.observe(.1, phase='finished', stage='terminal',
            result={'completed': True}, stop_confirmed=False), [])
        events = self.observe(.1, stop_confirmed=True)
        self.assertEqual([e['key'] for e in events], ['journey_summary'])
        self.assertAlmostEqual(events[0]['details']['distance_m'], .2)
        self.assertEqual(self.observe(.1), [])

    def test_attach_finished_does_not_announce_history(self):
        self.assertEqual(self.observe(phase='finished', stage='terminal',
            result={'completed': True}, stop_confirmed=True), [])

    def test_aborted_or_uncompleted_never_summary(self):
        self.walk(2)
        self.assertEqual(self.observe(.1, phase='aborted', stop_confirmed=True), [])
        self.assertEqual(self.observe(.1, phase='finished', result={'completed': False}), [])

    def test_source_reset_invalidates_until_next_preparing_request(self):
        self.walk(2)
        self.current['identity']['session_id'] = 'new-odometer'
        self.observe(.1)
        self.assertFalse(self.narrator.snapshot()['distance_complete'])
        self.observe(.1, phase='preparing', stage='request_accepted', request_id='new-trip')
        self.assertTrue(self.narrator.snapshot()['distance_complete'])

    def test_coverage_gap_invalidates_without_bridging(self):
        self.walk(2)
        self.current['gap_count'] = 1
        self.current['coverage_complete'] = False
        self.observe(.1)
        self.assertIsNone(self.narrator.snapshot()['distance_m'])

    def test_prior_historical_gap_does_not_disqualify_new_local_trip(self):
        self.current.update(gap_count=4, coverage_complete=False)
        self.walk(2)
        self.assertAlmostEqual(self.narrator.snapshot()['distance_m'], .2)

    def test_observation_time_gap_invalidates(self):
        self.walk(2)
        self.observe(2., .1)
        self.assertFalse(self.narrator.snapshot()['distance_complete'])

    def test_duplicate_samples_do_not_add_distance(self):
        self.observe()
        for _ in range(5): self.observe()
        self.assertEqual(self.narrator.snapshot()['distance_m'], 0.)

    def test_implausible_path_jump_invalidates(self):
        self.walk(2)
        self.current['path_m'] += 3.
        self.observe(.1)
        self.assertIsNone(self.narrator.snapshot()['distance_m'])

    def test_path_reversal_invalidates(self):
        self.walk(2)
        self.current['path_m'] -= 1.
        self.observe(.1)
        self.assertFalse(self.narrator.snapshot()['distance_complete'])

    def test_localization_jump_invalidates_without_source_reset(self):
        self.walk(2)
        self.current['x_m'] += 10.
        self.observe(.1)
        self.assertFalse(self.narrator.snapshot()['distance_complete'])

    def test_pause_recovery_stage_suppresses_routine_progress(self):
        self.walk(19)
        for _ in range(6):
            self.assertEqual(self.observe(.5, .05, stage='local_recovery_moving'), [])
        self.assertEqual(len(self.observe(.5, .05, stage='executing_segment')), 1)

    def test_standstill_does_not_say_walking_progress(self):
        self.walk(19)
        for _ in range(8): self.assertEqual(self.observe(.5), [])

    def test_snapshot_freshness_expires_without_new_read(self):
        self.walk(2)
        self.clock.now += .6
        snapshot = self.narrator.snapshot()
        self.assertFalse(snapshot['available'])
        self.assertEqual(snapshot['state'], 'unknown')
        self.assertIsNone(snapshot['distance_m'])

    def test_stale_raw_odometry_breaks_trip(self):
        self.walk(2)
        self.current['sample_time_s'] -= 1.
        self.narrator.observe(dict(connected=True, state=self.state), self.odom)
        self.assertIsNone(self.narrator.snapshot()['distance_m'])

    def test_stale_control_breaks_trip(self):
        self.walk(2)
        self.state['monotonic_s'] -= 1.
        self.narrator.observe(dict(connected=True, state=self.state), self.odom)
        self.assertFalse(self.narrator.snapshot()['available'])
        self.observe(.1)
        self.assertFalse(self.narrator.snapshot()['distance_complete'])

    def test_wrong_current_boot_is_unavailable(self):
        self.state['boot_id'] = 'old-boot'
        self.observe()
        self.assertFalse(self.narrator.snapshot()['available'])

    def test_old_odom_boot_cannot_supply_distance(self):
        self.current['identity']['boot_id'] = 'old-boot'
        self.observe()
        self.assertFalse(self.narrator.snapshot()['distance_complete'])

    def test_clock_reversal_invalidates(self):
        self.walk(2)
        self.observe(-.1)
        self.assertFalse(self.narrator.snapshot()['available'])

    def test_fresh_state_can_report_no_odometry_distance(self):
        self.odom['valid'] = False
        self.observe()
        snap = self.narrator.snapshot()
        self.assertTrue(snap['available'])
        self.assertFalse(snap['distance_complete'])
        self.assertEqual(snap['state'], 'preparing')

    def test_latched_fault_overrides_running_label_but_preserves_measured_distance(self):
        self.walk(2)
        self.assertEqual(self.observe(.1, fault_latched=True), [])
        snap = self.narrator.snapshot()
        self.assertEqual(snap['state'], 'failed')
        self.assertEqual(snap['stage'], '')
        self.assertIsNone(snap['progress'])
        self.assertAlmostEqual(snap['distance_m'], .2)
        self.assertEqual(self.observe(.1, phase='finished', stop_confirmed=True,
            result={'completed': True}), [])

    def test_repeated_stale_terminal_record_cannot_announce_completion(self):
        self.walk(2)
        self.state.update(phase='finished', stage='terminal', stop_confirmed=True,
                          result={'completed': True})
        self.clock.now += 1.
        for _ in range(3):
            self.assertEqual(self.narrator.observe(dict(connected=True, state=self.state), self.odom), [])
        self.assertFalse(self.narrator.snapshot()['available'])

    def test_chat_first_after_35_seconds_with_spacing_from_progress(self):
        self.observe()
        heard = []
        for _ in range(180):
            for event in self.observe(.5, .05, phase='running', stage='executing_segment'):
                heard.append((self.clock(), event))
        comments = [(stamp, event) for stamp, event in heard if event['key'] == 'walking_comment']
        self.assertEqual(comments[0][0], 135.)
        self.assertGreaterEqual(comments[1][0]-comments[0][0], 45.)
        self.assertEqual([event['details']['variant'] for _, event in comments], ['continuing', 'monitoring'])
        for stamp, _ in comments:
            progress_times = [t for t, e in heard if e['key'] == 'journey_progress']
            self.assertGreaterEqual(min(abs(stamp-t) for t in progress_times), 10.)

    def test_chat_can_use_fresh_running_status_without_whole_trip_distance(self):
        self.state.update(phase='running', stage='executing_segment')
        events = self.walk(36)
        self.assertEqual([e['key'] for e in events], ['walking_comment'])
        self.assertFalse(events[0]['details']['distance_complete'])

    def test_pause_and_recovery_suppress_chat(self):
        self.state.update(phase='running', stage='local_recovery_moving')
        self.observe()
        for _ in range(80):
            self.assertEqual(self.observe(.5, .05), [])
        for _ in range(20):
            self.assertEqual(self.observe(.5, .05, phase='paused', stage='obstacle_paused'), [])

    def test_new_request_restarts_chat_delay(self):
        self.state.update(phase='running', stage='executing_segment')
        self.walk(34)
        self.assertEqual(self.observe(.5, .05, request_id='new-trip'), [])
        for _ in range(20): self.assertEqual(self.observe(.5, .05), [])


if __name__ == '__main__':
    unittest.main()
