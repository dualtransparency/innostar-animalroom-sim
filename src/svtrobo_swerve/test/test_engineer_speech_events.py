"""Deterministic speech policy checks; no Qt, audio, robot, or network I/O."""
import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))

from engineer_speech_events import (
    AnnouncementQueue, PHRASES, SpeechTransitions, announcement,
)


class Clock:
    def __init__(self):
        self.now = 100.

    def __call__(self):
        return self.now

    def advance(self, seconds=.1):
        self.now += seconds


def keys(events):
    return [event.key for event in events]


class SpeechTransitionsTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.policy = SpeechTransitions(clock=self.clock, boot_id='this-boot')
        self.state = dict(schema_version=1, kind='gui_motion_plan_v1',
                          boot_id='this-boot', session_id='backend-a', request_id=None,
                          monotonic_s=self.clock(), phase='aborted', stage='idle',
                          stop_confirmed=True, result=None, fault_latched=False)

    def observe(self, *, connected=True, stamp=None, **changes):
        self.clock.advance()
        self.state.update(changes)
        self.state['monotonic_s'] = self.clock() if stamp is None else stamp
        return self.policy.observe_motion(dict(connected=connected, input_connected=connected,
                                              state=copy.deepcopy(self.state)))

    def start(self):
        self.assertEqual(self.observe(), [])
        self.assertEqual(self.observe(request_id='request-a', phase='preparing',
                                      stage='request_accepted', stop_confirmed=False), [])
        events = self.observe(phase='running', stage='executing_segment')
        self.assertEqual(keys(events), ['execution_started'])
        return events

    def test_first_snapshot_only_establishes_baseline_even_if_historical_terminal(self):
        events = self.observe(request_id='yesterday', phase='finished', stage='terminal',
                              result={'completed': True}, stop_confirmed=True)
        self.assertEqual(events, [])
        self.assertEqual(self.observe(), [])

    def test_idle_prepared_status_is_not_a_new_aborted_execution(self):
        self.assertEqual(self.observe(), [])
        self.assertEqual(self.observe(stage='ready'), [])
        self.assertEqual(self.observe(stage='idle'), [])

    def test_submitted_request_is_distinct_from_confirmed_execution(self):
        self.assertEqual(self.observe(), [])
        self.assertEqual(self.observe(request_id='request-a', phase='preparing',
                                      stage='request_accepted', stop_confirmed=False), [])
        request = announcement('execution_requested', context='physical', now=self.clock())
        self.assertIn('等待确认', request.text)
        events = self.observe(phase='running', stage='executing_segment')
        self.assertEqual(keys(events), ['execution_started'])
        self.assertNotEqual(request.text, events[0].text)
        self.assertEqual(self.observe(), [])

    def test_obstacle_and_detour_transitions_coalesce_repeated_stages(self):
        self.start()
        self.assertEqual(keys(self.observe(stage='obstacle_paused')), ['obstacle_paused'])
        self.assertEqual(self.observe(stage='obstacle_held'), [])
        self.assertEqual(keys(self.observe(stage='local_recovery_planning')), ['avoidance_planning'])
        self.assertEqual(keys(self.observe(stage='local_recovery_moving')), ['obstacle_avoiding'])
        self.assertEqual(self.observe(), [])
        self.assertEqual(keys(self.observe(stage='local_recovery_rejoining')), ['obstacle_rejoining'])
        self.assertEqual(keys(self.observe(stage='executing_segment')), ['obstacle_resuming'])
        self.assertEqual(self.observe(), [])

    def test_missing_range_is_not_reported_as_detected_obstacle(self):
        self.start()
        events = self.observe(stage='range_wait')
        self.assertEqual(keys(events), ['range_wait'])
        self.assertIn('反馈暂缺', events[0].text)
        self.assertNotIn('检测到障碍', events[0].text)

    def test_upper_limb_degradation_does_not_claim_entire_robot_fault(self):
        self.start()
        events = self.observe(stage='base_only_continuing')
        self.assertEqual(keys(events), ['upper_skipped'])
        self.assertIn('底盘继续', events[0].text)

    def test_complete_requires_success_and_actual_stop_proof(self):
        self.start()
        events = self.observe(phase='finished', stage='terminal', stop_confirmed=False,
                              result={'completed': True})
        self.assertEqual(keys(events), ['stop_unconfirmed'])
        events = self.observe(stop_confirmed=True, result={'completed': False})
        self.assertNotIn('execution_finished', keys(events))
        # A separate legitimate run demonstrates the successful terminal case.
        self.observe(request_id='request-b', phase='preparing', stage='request_accepted',
                     stop_confirmed=False, result=None)
        self.observe(phase='running', stage='executing_segment')
        events = self.observe(phase='finished', stage='terminal', stop_confirmed=True,
                              result={'completed': True})
        self.assertEqual(keys(events), ['execution_finished'])
        self.assertEqual(self.observe(), [])

    def test_other_request_terminal_cannot_complete_observed_execution(self):
        self.start()
        events = self.observe(request_id='unseen-request', phase='finished', stage='terminal',
                              stop_confirmed=True, result={'completed': True})
        self.assertNotIn('execution_finished', keys(events))
        self.assertNotIn('execution_aborted', keys(events))
        self.assertNotIn('stop_confirmed', keys(events))

    def test_aborted_without_stop_proof_never_says_stopped(self):
        self.start()
        events = self.observe(phase='aborted', stage='terminal', stop_confirmed=False,
                              result={'completed': False})
        self.assertEqual(keys(events), ['stop_unconfirmed'])
        events = self.observe(stop_confirmed=True)
        self.assertEqual(keys(events), ['execution_aborted'])

    def test_stop_stage_waits_for_stop_confirmation(self):
        self.start()
        self.assertEqual(keys(self.observe(stage='stopping')), ['stopping'])
        self.assertEqual(self.observe(stage='verifying_stopped'), [])
        events = self.observe(phase='aborted', stage='terminal', stop_confirmed=True)
        self.assertEqual(keys(events), ['execution_aborted'])

    def test_connection_loss_announces_once_and_recovery_allows_future_loss(self):
        self.start()
        self.assertEqual(keys(self.observe(connected=False)), ['feedback_lost'])
        self.assertEqual(self.observe(connected=False), [])
        self.assertEqual(self.observe(), [])
        self.assertEqual(keys(self.observe(connected=False)), ['feedback_lost'])

    def test_old_future_nonfinite_and_wrong_boot_feedback_cannot_complete(self):
        for change in ({'stamp': 90.}, {'stamp': 200.}, {'stamp': float('nan')},
                       {'stamp': True}, {'boot_id': 'old-boot'}):
            with self.subTest(change=change):
                self.setUp()
                self.start()
                events = self.observe(phase='finished', stage='terminal', stop_confirmed=True,
                                      result={'completed': True}, **change)
                self.assertEqual(keys(events), ['feedback_lost'])

    def test_session_change_establishes_new_baseline_without_old_terminal(self):
        self.start()
        self.assertEqual(self.observe(session_id='backend-b', phase='finished', stage='terminal',
                                      stop_confirmed=True, result={'completed': True}), [])
        self.assertEqual(self.observe(), [])

    def test_accepted_preparing_request_is_monitored_for_feedback_loss(self):
        self.observe()
        self.observe(request_id='request-a', phase='preparing', stage='request_accepted',
                     stop_confirmed=False)
        self.assertEqual(keys(self.observe(connected=False)), ['feedback_lost'])

    def test_idle_disconnection_and_old_history_are_silent(self):
        self.observe()
        self.assertEqual(self.observe(connected=False), [])
        history = dict(session_id='backend-a', request_id='old', phase='finished',
                       stop_confirmed=True, result={'completed': True})
        self.assertEqual(self.observe(last_execution=history), [])

    def test_facility_running_uses_submission_language_not_physical_confirmation(self):
        self.assertEqual(self.policy.observe_facility(dict(run_id='task-a', state='ready',
                                                          stop_confirmed=True)), [])
        events = self.policy.observe_facility(dict(run_id='task-a', state='running',
                                                   stop_confirmed=False))
        self.assertEqual(keys(events), ['facility_submitted'])
        self.assertIn('已提交', events[0].text)
        self.assertEqual(self.policy.observe_facility(dict(run_id='task-a', state='running',
                                                          stop_confirmed=False)), [])

    def test_facility_pause_recovery_terminal_proof_and_new_run_baseline(self):
        observe = self.policy.observe_facility
        observe(dict(run_id='task-a', state='ready', stop_confirmed=True))
        observe(dict(run_id='task-a', state='running', stop_confirmed=False))
        self.assertEqual(keys(observe(dict(run_id='task-a', state='paused_obstacle'))), ['obstacle_paused'])
        self.assertEqual(keys(observe(dict(run_id='task-a', state='recovering_obstacle'))), ['obstacle_avoiding'])
        self.assertEqual(keys(observe(dict(run_id='task-a', state='running'))), ['facility_resuming'])
        self.assertEqual(keys(observe(dict(run_id='task-a', state='completed', stop_confirmed=False))), ['stop_unconfirmed'])
        self.assertEqual(keys(observe(dict(run_id='task-a', state='completed', stop_confirmed=True))), ['facility_completed'])
        self.assertEqual(observe(dict(run_id='old-task-b', state='completed', stop_confirmed=True)), [])


class AnnouncementQueueTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.queue = AnnouncementQueue(clock=self.clock, limit=5)

    def event(self, key, run='run-a', context='physical'):
        return announcement(key, context=context, run_id=run, now=self.clock())

    def test_unknown_event_is_not_freeform_speech(self):
        self.assertIsNone(self.event('anything an external page says'))
        self.assertFalse(self.queue.offer(None))

    def test_spoken_mode_is_omitted_while_simulation_identity_is_preserved(self):
        for key in PHRASES:
            with self.subTest(key=key):
                details = ({'source':'simulation','visible':True,'evidence':'simulation_geometry'}
                           if key == 'sim_animal_visible' else None)
                if key in ('journey_progress','journey_summary','walking_comment','robot_status'):
                    details=dict(source='simulation',state='running',stage='navigate',
                                 available=True,distance_m=2.,distance_complete=True,variant='continuing')
                event = announcement(key, context='simulation', run_id='run-a',
                                     now=self.clock(), details=details)
                self.assertNotIn('仿真',event.text)
                self.assertNotIn('真机', event.text)
                self.assertEqual(event.context,'simulation')
                self.assertEqual(event.run_id,'run-a')
                self.assertNotIn('已确认停止',event.text)

    def test_name_introduces_task_without_repeating_for_every_activity(self):
        self.assertIn('Dengo',self.event('sim_started',context='simulation').text)
        for key in ('sim_walking','sim_paused','sim_resumed','sim_completed','sim_observing'):
            self.assertNotIn('Dengo',self.event(key,context='simulation').text)

    def test_mode_neutral_wording_preserves_simulation_only_event_guard(self):
        for key in PHRASES:
            if key.startswith('sim_'):
                self.assertIsNone(self.event(key,context='physical'))
        simulated=self.event('execution_finished',context='simulation')
        physical=self.event('execution_finished',context='physical')
        self.assertNotIn('已确认停止',simulated.text)
        self.assertIn('已确认停止',physical.text)
        self.assertNotEqual(simulated.context,physical.context)

    def test_lab_labels_do_not_claim_animals_doors_or_successful_capture(self):
        details={'source':'simulation','scenario':'lab'}
        for key in ('sim_walking','sim_gesture','sim_lab_observing','sim_observation_finished',
                    'sim_door_checkpoint','sim_capture'):
            event=announcement(key,context='simulation',details=details)
            self.assertIsNotNone(event)
            for claim in ('动物','笼','门已打开','已采集','等待确认'):
                self.assertNotIn(claim,event.text)
        self.assertIn('检查点',announcement('sim_walking',context='simulation',details=details).text)

    def test_activity_does_not_replace_queued_simulation_state(self):
        self.queue.offer(self.event('sim_started', context='simulation'))
        self.queue.offer(self.event('sim_door_open', context='simulation'))
        self.assertEqual([self.queue.take().key,self.queue.take().key],
                         ['sim_started','sim_door_open'])

    def test_milestones_coexist_with_each_other_and_current_activity(self):
        for key in ('sim_walking','sim_room_arrived','sim_cage_arrived'):
            self.assertTrue(self.queue.offer(self.event(key,context='simulation')))
        self.assertEqual({e.key for e in self.queue.items},
                         {'sim_walking','sim_room_arrived','sim_cage_arrived'})

    def test_new_activity_replaces_only_previous_waiting_activity(self):
        for key in ('sim_started','sim_walking','sim_room_arrived','sim_gesture'):
            self.queue.offer(self.event(key,context='simulation'))
        self.assertEqual({e.key for e in self.queue.items},
                         {'sim_started','sim_room_arrived','sim_gesture'})

    def test_different_door_ids_are_not_deduplicated_as_same_message(self):
        first = announcement('sim_door_open',context='simulation',run_id='run-a',now=self.clock(),
                             details={'source':'simulation','door_id':'D-1306'})
        second = announcement('sim_door_open',context='simulation',run_id='run-a',now=self.clock(),
                              details={'source':'simulation','door_id':'D-1307'})
        self.assertTrue(self.queue.offer(first))
        self.assertEqual(self.queue.take(),first)
        self.assertTrue(self.queue.offer(second))
        self.assertEqual(self.queue.take(),second)
        self.assertNotEqual(first.text,second.text)
        self.assertFalse(self.queue.offer(second))

    def test_pause_and_terminal_clear_stale_activity_and_milestones(self):
        for terminal in ('sim_paused','sim_completed','sim_cancelled'):
            with self.subTest(terminal=terminal):
                self.queue=AnnouncementQueue(clock=self.clock)
                for key in ('sim_walking','sim_cage_arrived',terminal):
                    self.queue.offer(self.event(key,context='simulation'))
                self.assertEqual([e.key for e in self.queue.items],[terminal])

    def test_dynamic_templates_only_speak_structured_simulation_slots(self):
        details={'source':'simulation','room_id':'1307','door_id':'D-1307',
                 'compartment_id':'1307-L-U-1','scenario':'dog',
                 'text':'DO_NOT_SPEAK','reason':'arbitrary raw traceback',
                 'secret':'sk-never-speak-this'}
        room=announcement('sim_room_arrived',context='simulation',details=details)
        cage=announcement('sim_cage_arrived',context='simulation',details=details)
        observing=announcement('sim_observing',context='simulation',details=details)
        self.assertIn('一三零七',room.text)
        self.assertIn('左侧上层一号笼',cage.text)
        self.assertIn('比格犬',observing.text)
        for event in (room,cage,observing):
            self.assertNotIn('DO_NOT_SPEAK',event.text)
            self.assertNotIn('traceback',event.text)
            self.assertNotIn('sk-',event.text)
        bad={**details,'room_id':'1307; DO_NOT_SPEAK','door_id':'D-1307\nDO_NOT_SPEAK',
             'compartment_id':'1307-L-U-1 DO_NOT_SPEAK','scenario':'DO_NOT_SPEAK'}
        for key in ('sim_room_arrived','sim_door_open','sim_cage_arrived','sim_observing'):
            event=announcement(key,context='simulation',details=bad)
            self.assertNotIn('DO_NOT_SPEAK',event.text)
        self.assertIsNone(announcement('sim_door_open',context='physical',details=details))

    def test_animal_visible_requires_current_simulation_geometry_proof(self):
        valid={'source':'simulation','visible':True,'evidence':'simulation_geometry',
               'scenario':'dog','animal_label':'beagle'}
        event=announcement('sim_animal_visible',context='simulation',details=valid)
        self.assertIn('视野中发现比格犬',event.text)
        for invalid in (None,{}, {'candidate_visible':True},
                        {**valid,'visible':False},{**valid,'source':'camera'},
                        {**valid,'evidence':'planned_candidate_view'},
                        {**valid,'visible':'true'}):
            with self.subTest(details=invalid):
                self.assertIsNone(announcement('sim_animal_visible',context='simulation',details=invalid))
        generic=announcement('sim_animal_visible',context='simulation',
                             details={**valid,'animal_label':'DO_NOT_SPEAK'})
        self.assertEqual(generic.text,'视野中发现动物。')

    def test_latest_transition_replaces_queued_start_and_pause(self):
        self.queue.offer(self.event('execution_started'))
        self.queue.offer(self.event('obstacle_paused'))
        self.queue.offer(self.event('obstacle_resuming'))
        self.assertEqual(self.queue.take().key, 'obstacle_resuming')
        self.assertIsNone(self.queue.take())

    def test_terminal_drops_outdated_same_task_messages(self):
        self.queue.offer(self.event('execution_started'))
        self.queue.offer(self.event('execution_finished'))
        self.assertEqual(self.queue.take().key, 'execution_finished')
        self.assertIsNone(self.queue.take())

    def test_measured_acknowledgement_retires_unbound_ui_request(self):
        self.queue.offer(self.event('execution_requested', run=''))
        self.queue.offer(self.event('execution_started', run='boot:session:request'))
        self.assertEqual(self.queue.take().key, 'execution_started')
        self.assertIsNone(self.queue.take())

    def test_expired_events_are_never_played_or_accepted(self):
        expired = self.event('planning_started')
        self.queue.offer(expired)
        self.clock.advance(6.)
        self.assertIsNone(self.queue.take())
        self.assertFalse(self.queue.offer(expired))

    def test_dedup_uses_key_context_run_and_bounded_cooldown(self):
        self.assertTrue(self.queue.offer(self.event('planning_ready')))
        self.assertFalse(self.queue.offer(self.event('planning_ready')))
        self.assertTrue(self.queue.offer(self.event('planning_ready', run='run-b')))
        self.clock.advance(8.)
        self.assertTrue(self.queue.offer(self.event('planning_ready')))

    def test_test_button_has_shorter_dedup_window(self):
        self.assertTrue(self.queue.offer(self.event('test')))
        self.clock.advance(1.)
        self.assertFalse(self.queue.offer(self.event('test')))
        self.clock.advance(1.1)
        self.assertTrue(self.queue.offer(self.event('test')))

    def test_high_priority_warning_supersedes_unrelated_low_priority_queue(self):
        self.queue.offer(self.event('planning_ready', run='a'))
        self.queue.offer(self.event('obstacle_paused', run='b'))
        self.queue.offer(self.event('stop_unconfirmed', run='c'))
        self.assertEqual([event.key for event in self.queue.items], ['stop_unconfirmed'])

    def test_low_priority_sentence_cannot_erase_pending_stop_uncertainty(self):
        self.queue.offer(self.event('stop_unconfirmed'))
        self.queue.offer(self.event('planning_ready'))
        self.assertEqual(self.queue.take().key, 'stop_unconfirmed')

    def test_confirmed_stop_replaces_same_run_warning_but_not_another_run(self):
        self.queue.offer(self.event('stop_unconfirmed', run='a'))
        self.queue.offer(self.event('stop_confirmed', run='b'))
        self.assertEqual(self.queue.take().key, 'stop_unconfirmed')
        self.queue.clear()
        self.clock.advance(8.)
        self.queue.offer(self.event('stop_unconfirmed', run='a'))
        self.queue.offer(self.event('stop_confirmed', run='a'))
        self.assertEqual(self.queue.take().key, 'stop_confirmed')
        self.assertIsNone(self.queue.take())

    def test_expired_critical_warning_does_not_survive_fresh_message(self):
        self.queue.offer(self.event('stop_unconfirmed'))
        self.clock.advance(9.)
        self.queue.offer(self.event('planning_ready'))
        self.assertEqual(self.queue.take().key, 'planning_ready')

    def test_simulation_transition_cannot_replace_physical_task_sentence(self):
        self.queue.offer(self.event('execution_started'))
        self.queue.offer(self.event('sim_started', context='simulation'))
        self.assertEqual(self.queue.take().key, 'execution_started')
        self.assertEqual(self.queue.take().key, 'sim_started')

    def test_queue_and_seen_history_remain_bounded(self):
        for index in range(300):
            self.queue.offer(self.event('planning_ready', run=str(index)))
        self.assertLessEqual(len(self.queue.items), 5)
        self.assertLessEqual(len(self.queue.seen), 256)
        self.queue.clear()
        self.assertIsNone(self.queue.take())


if __name__ == '__main__':
    unittest.main()
