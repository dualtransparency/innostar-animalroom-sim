"""Welfare program fake-clock tests: no Qt, audio, robot, network or sensors."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
from welfare_media import WelfareSession, load_catalog
from welfare_program import (WelfareProgram, WelfareTriggerSuggestions,
                              load_programs, resolve_program)


class ProgramTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)/'project'
        (self.root/'simulation/config').mkdir(parents=True)
        for filename in ('welfare_media.json', 'welfare_programs.json'):
            shutil.copy(ROOT/'simulation/config'/filename, self.root/'simulation/config'/filename)
        for item in load_catalog(self.root)['items']:
            file = self.root/'assets/welfare'/item['path']
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_bytes(b'test-only media')
        self.now = 1000.
        self.session = WelfareSession(self.root, Path(self.temp.name)/'state',
            clock=lambda:self.now, wall_clock=lambda:1700000000.+self.now)
        self.runner = WelfareProgram(self.session)

    def play_next(self):
        action = self.runner.tick()
        self.assertEqual(action['action'], 'play')
        step = dict(action['step'])
        step.pop('kind')
        active = self.session.start(species=self.runner.program['species_id'],
            initiation=action['initiation'], social_enabled=action['social_enabled'],
            context=action['context'], **step)
        self.runner.media_started(active['session_id'])
        return action, active

    def finish_media(self, reason='file_ended'):
        self.session.stop(reason)
        self.runner.media_ended(reason)

    def test_all_species_variants_validate_and_have_finite_timelines(self):
        programs = load_programs(self.root)['programs']
        expected = {'calm_listening', 'nature_exploration', 'visual_curiosity',
                    'familiar_environment', 'quiet_recovery', 'social_observation',
                    'image_sound_comparison'}
        self.assertTrue(expected.issubset({program['id'] for program in programs}))
        for program in programs:
            for species in program['species']:
                resolved = resolve_program(program['id'], species, self.root)
                self.assertGreater(resolved['nominal_duration_s'], 0)
                self.assertLessEqual(len(resolved['steps']), 8)
        with self.assertRaises(ValueError):
            resolve_program('social_observation', 'beagle', self.root)

    def test_media_programs_are_contiguous_and_nature_defaults_are_audible(self):
        for program in load_programs(self.root)['programs']:
            for species in program['species']:
                steps = resolve_program(program['id'], species, self.root)['steps']
                if program['id'] == 'quiet_recovery':
                    self.assertEqual(steps, [{'kind':'quiet', 'duration_s':90}])
                else:
                    self.assertTrue(all(step['kind']=='media' for step in steps))
        for identifier in ('nature_exploration', 'visual_curiosity'):
            program = resolve_program(identifier, 'beagle', self.root)
            self.assertTrue(all(step['muted'] is False for step in program['steps']))
        comparison = resolve_program('image_sound_comparison', 'beagle', self.root)
        self.assertTrue(comparison['steps'][1]['muted'])
        self.assertFalse(comparison['steps'][2]['muted'])
        self.assertEqual(resolve_program('visual_curiosity', 'beagle', self.root)['title'],
                         'Slow nature exploration')
        familiar = resolve_program('familiar_environment', 'beagle', self.root)
        self.assertEqual([step['media_id'] for step in familiar['steps']], ['A06'])

    def test_operator_start_does_not_invent_animal_choice(self):
        with self.assertRaises(ValueError):
            self.runner.start('calm_listening', 'beagle')
        self.runner.start('calm_listening', 'beagle', operator_requested=True)
        action, active = self.play_next()
        self.assertFalse(active['consent'])
        self.assertFalse(active['choice_observed'])
        self.assertEqual(active['initiation'], 'program')
        self.assertTrue(active['context']['operator_requested'])
        self.assertEqual(active['context']['program_id'], 'calm_listening')
        self.assertIsNone(self.runner.tick())  # Never emit duplicate play.
        self.assertTrue(self.runner.running)

    def test_two_segment_program_advances_immediately_once_and_terminates(self):
        self.runner.start('calm_listening', 'beagle', operator_requested=True)
        self.assertEqual(self.runner.status()['nominal_duration_s'], 656)
        first, _ = self.play_next()
        self.assertEqual(first['step']['media_id'], 'A06')
        self.now += 12
        self.finish_media()
        # No time advance: the next file begins on the next orchestration tick.
        second, _ = self.play_next()
        self.assertEqual(second['step']['media_id'], 'A07')
        self.assertEqual(self.session.status()['quiet_remaining_s'], 0)
        self.assertIsNone(self.runner.tick())
        self.now += 30
        self.finish_media('file_ended')
        self.assertEqual(self.runner.status()['total_remaining_s'], 0)
        self.assertEqual(self.runner.tick()['action'], 'completed')
        self.assertFalse(self.runner.running)
        self.assertIsNone(self.runner.tick())
        # An explicit new run is immediately eligible after completion.
        self.runner.start('calm_listening', 'beagle', operator_requested=True)
        self.assertEqual(self.runner.tick()['action'], 'play')

    def test_cancel_and_decode_failure_never_resume_or_force_wait(self):
        for reason in ('manual', 'keyboard_stop', 'playback_error', 'panel_closed'):
            self.runner = WelfareProgram(self.session)
            self.runner.start('nature_exploration', 'beagle', operator_requested=True)
            self.play_next()
            self.finish_media(reason)
            self.assertEqual(self.runner.phase, 'cancelled')
            self.assertEqual(self.session.status()['quiet_remaining_s'], 0)
            self.assertIsNone(self.runner.tick())
        self.runner.start('quiet_recovery', 'beagle', operator_requested=True)
        self.assertEqual(self.runner.tick()['action'], 'quiet')
        self.runner.cancel('operator_stop')
        self.now += 600
        self.assertIsNone(self.runner.tick())

    def test_complete_dog_program_waits_for_eof_and_exceeds_old_total_limit(self):
        state = self.runner.start('beagle_relaxation', 'beagle', operator_requested=True)
        self.assertAlmostEqual(state['nominal_duration_s'], 1713.566)
        command, active = self.play_next()
        self.assertEqual(command['step']['playback_mode'], 'full')
        self.assertEqual(active['media_id'], 'V10')
        self.now += 2000  # loading/stalls cannot skip either complete video
        self.assertIsNone(self.session.tick())
        self.assertIsNone(self.runner.tick())
        self.assertEqual(self.runner.status()['step_index'], 0)
        self.finish_media('file_ended')
        command, active = self.play_next()
        self.assertEqual(active['media_id'], 'V11')
        self.assertAlmostEqual(active['duration_s'], 1023.957)
        self.finish_media('playback_error')
        self.assertEqual(self.runner.phase, 'cancelled')
        self.assertIsNone(self.runner.tick())

    def test_stale_time_limit_cannot_advance_a_full_file_program(self):
        self.runner.start('calm_listening', 'beagle', operator_requested=True)
        self.play_next()
        self.finish_media('time_limit')
        self.assertEqual(self.runner.status()['phase'], 'cancelled')
        self.assertEqual(self.runner.status()['reason'], 'unexpected_time_limit')
        self.assertIsNone(self.runner.tick())

    def test_new_run_has_no_start_wait_and_quiet_is_only_an_explicit_choice(self):
        self.session.start('A06', 'beagle', initiation='operator')
        self.session.stop('manual')
        state = self.runner.start('calm_listening', 'beagle', operator_requested=True)
        self.assertEqual(state['phase'], 'ready')
        self.assertEqual(state['total_remaining_s'], 656)
        self.assertEqual(self.runner.tick()['action'], 'play')
        self.runner.cancel()
        state = self.runner.start('quiet_recovery', 'beagle', operator_requested=True)
        self.assertEqual(state['phase'], 'ready')
        command = self.runner.tick()
        self.assertEqual(command, {'action':'quiet', 'duration_s':90, 'program_run_id':self.runner.run_id})
        self.assertIsNone(self.session.active)
        self.now += 90
        self.assertEqual(self.runner.tick()['action'], 'completed')

    def test_social_opt_in_and_initial_validation_are_atomic(self):
        with self.assertRaises(ValueError):
            self.runner.start('social_observation', 'rhesus', operator_requested=True)
        self.assertFalse(self.runner.running)
        self.runner.start('social_observation', 'rhesus', operator_requested=True, social_enabled=True)
        _, active = self.play_next()
        self.assertEqual(active['media_id'], 'V01')
        self.assertTrue(active['social_enabled'])

    def test_bad_preset_or_missing_later_media_is_rejected_before_start(self):
        data = load_programs(self.root)
        target = data['programs'][0]['variants']['beagle']
        target[1]['media_id'] = 'V02'
        path = self.root/'simulation/config/welfare_programs.json'
        path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            self.runner.start('calm_listening', 'beagle', operator_requested=True)
        self.assertFalse(self.runner.running)
        self.assertIsNone(self.session.active)
        target[1]['media_id'] = 'A07'
        target[1]['duration_s'] = 0
        path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            resolve_program('calm_listening', 'beagle', self.root)

    def test_restart_never_restores_program_or_quiet_wait(self):
        self.runner.start('calm_listening', 'beagle', operator_requested=True)
        self.play_next()
        fresh_session = WelfareSession(self.root, self.session.state_dir,
            clock=lambda:self.now, wall_clock=lambda:1700000000.+self.now)
        fresh_runner = WelfareProgram(fresh_session)
        self.assertFalse(fresh_runner.running)
        self.assertIsNone(fresh_runner.tick())
        self.assertEqual(fresh_session.status()['quiet_remaining_s'], 0)

    def test_trigger_proposals_never_autoplay_and_handle_duplicate_stale_uncertain(self):
        suggestions = WelfareTriggerSuggestions(lambda:self.now, root=self.root)
        event = dict(event_id='arrival-1', source='navigation_arrival', species='beagle',
                     observed_context='curious', observed_monotonic_s=self.now, confidence=.95)
        result = suggestions.suggest(event)
        self.assertEqual(result['program_id'], 'visual_curiosity')
        self.assertTrue(result['requires_operator_action'])
        self.assertFalse(result['auto_play'])
        self.assertFalse(result['motion_requested'])
        self.assertEqual(suggestions.suggest(event)['status'], 'duplicate')
        result = suggestions.suggest(dict(event,event_id='alert-1',observed_context='distress'))
        self.assertEqual(result['program_id'], 'quiet_recovery')
        self.assertTrue(result['caregiver_review'])
        result = suggestions.suggest(dict(event,event_id='uncertain-1',confidence=.4))
        self.assertEqual(result['program_id'], 'quiet_recovery')
        result = suggestions.suggest(dict(event,event_id='stale-1',observed_monotonic_s=self.now-60))
        self.assertEqual(result['status'], 'stale')
        self.assertIsNone(self.session.active)
        with self.assertRaises(ValueError):
            suggestions.suggest(dict(event,event_id='bad',confidence=float('nan')))


if __name__ == '__main__':
    unittest.main()
