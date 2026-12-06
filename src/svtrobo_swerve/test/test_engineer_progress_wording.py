"""Truthful, bounded progress wording and queue arbitration; no device I/O."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from engineer_speech_events import announcement, AnnouncementQueue


class ProgressWordingTests(unittest.TestCase):
    def event(self,key='journey_progress',context='simulation',**changes):
        details=dict(source=context,state='running',stage='navigate',available=True,
                     distance_m=2.34,distance_complete=True,progress=.42)
        details.update(changes)
        return announcement(key,context=context,run_id='test',now=100.,details=details)

    def test_distance_is_rounded_and_source_is_preserved_without_mode_prefix(self):
        event=self.event()
        self.assertIn('累计行走约2.3米',event.text)
        self.assertNotIn('仿真',event.text)
        self.assertEqual(event.context,'simulation')
        physical=self.event(context='physical').text
        self.assertIn('里程计估计',physical)
        self.assertNotIn('百分之',physical)

    def test_bad_or_partial_distance_is_never_a_total(self):
        for value in (None,True,float('nan'),float('inf'),-1,100001,'2.3'):
            self.assertIsNone(self.event(distance_m=value))
        self.assertIsNone(self.event(distance_complete=False))
        self.assertIsNone(self.event(source='physical'))
        self.assertIsNone(self.event(context='system'))

    def test_status_is_specific_and_never_claims_system_health(self):
        text=self.event('robot_status').text
        self.assertIn('正在行走',text)
        self.assertNotIn('正常',text)
        self.assertIn('累计里程暂不可用',self.event('robot_status',distance_complete=False).text)
        self.assertNotIn('2.3',self.event('robot_status',available=False).text)

    def test_chat_requires_known_moving_phase_and_enum(self):
        self.assertIsNotNone(self.event('walking_comment',variant='continuing'))
        self.assertIsNone(self.event('walking_comment',variant='arbitrary secret'))
        self.assertIsNone(self.event('walking_comment',variant='continuing',state='paused'))
        self.assertIsNone(self.event('walking_comment',variant='continuing',stage='observe'))
        self.assertIsNotNone(self.event('walking_comment',context='physical',
                                       stage='executing_segment',variant='continuing'))
        self.assertIsNone(self.event('walking_comment',context='physical',
                                    stage='local_recovery_moving',variant='continuing'))

    def test_progress_and_status_are_short_subjectless_updates(self):
        for key in ('journey_progress','journey_summary','robot_status','walking_comment'):
            text=self.event(key,variant='continuing').text
            self.assertNotIn('Dengo',text)
            self.assertNotIn('仿真',text)
            self.assertNotIn('真机',text)

    def test_external_text_never_enters_tts(self):
        text=self.event('robot_status',text='DO_NOT_SPEAK',reason='DO_NOT_SPEAK').text
        self.assertNotIn('DO_NOT_SPEAK',text)

    def test_stage_change_discards_queued_walking_comment(self):
        queue=AnnouncementQueue(clock=lambda:100.)
        queue.offer(self.event('walking_comment',variant='continuing'))
        queue.offer(announcement('sim_door_open',context='simulation',run_id='test',now=100.))
        self.assertEqual([e.key for e in queue.items],['sim_door_open'])

    def test_completion_retains_new_summary_but_drops_old_progress(self):
        queue=AnnouncementQueue(clock=lambda:100.)
        queue.offer(self.event())
        queue.offer(announcement('sim_completed',context='simulation',run_id='test',now=100.))
        queue.offer(self.event('journey_summary'))
        self.assertEqual([e.key for e in queue.items],['sim_completed','journey_summary'])

    def test_pause_preempts_status_and_distance(self):
        queue=AnnouncementQueue(clock=lambda:100.)
        queue.offer(self.event())
        queue.offer(announcement('sim_paused',context='simulation',run_id='test',now=100.))
        self.assertEqual([e.key for e in queue.items],['sim_paused'])


if __name__=='__main__':
    unittest.main()
