"""Welfare session policy: no audio devices, Qt, network, ROS or robot imports."""
import hashlib
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
from welfare_media import (WelfareSession, load_catalog, media_path, install_media,
                           ORIGINAL_MEDIA_IDS)


class WelfarePolicyTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / 'project'
        (self.root / 'simulation/config').mkdir(parents=True)
        shutil.copy(ROOT / 'simulation/config/welfare_media.json', self.root / 'simulation/config/welfare_media.json')
        for item in load_catalog(self.root)['items']:
            path = self.root / 'assets/welfare' / item['path']
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'fake-media-for-policy-only')
        self.now = 1000.
        self.wall = 1700000000.
        self.state_dir = Path(self.temp.name) / 'state'
        self.session = self.new_session()

    def new_session(self):
        return WelfareSession(self.root, self.state_dir, clock=lambda: self.now, wall_clock=lambda: self.wall)

    def advance(self, seconds):
        self.now += seconds
        self.wall += seconds

    def test_catalog_matches_scheme_and_preserves_attributions(self):
        catalog = self.session.catalog
        originals = [x for x in catalog['items'] if x['id'] in ORIGINAL_MEDIA_IDS]
        self.assertEqual({x['id'] for x in originals}, ORIGINAL_MEDIA_IDS)
        self.assertEqual(len(originals), 21)
        self.assertEqual(sum(x['kind'] == 'audio' for x in originals), 10)
        self.assertEqual(sum(x['kind'] == 'video' for x in originals), 8)
        self.assertNotIn('V05', self.session.items)
        self.assertNotIn('V02', [x['id'] for x in self.session.available('rhesus')])
        self.assertIn('V02', [x['id'] for x in self.session.available('rhesus', include_review=True)])
        self.assertIn('CC BY-SA', self.session.items['V01']['attribution']['license'])

    def test_new_choice_required_and_species_review_social_gates_enforced(self):
        for identifier, species, kwargs in [
                ('A01', 'beagle', {'consent': True}),
                ('A01', 'rhesus', {}),
                ('V02', 'rhesus', {'consent': True, 'social_enabled': True}),
                ('V01', 'rhesus', {'consent': True}),
                ('V03', 'cynomolgus', {'consent': True})]:
            with self.subTest(identifier=identifier, species=species, kwargs=kwargs):
                with self.assertRaises(ValueError):
                    self.session.start(identifier, species, **kwargs)
                self.assertIsNone(self.session.active)
        record = self.session.start('V03', 'cynomolgus', consent=True, social_enabled=True)
        self.assertTrue(record['social_enabled'])

    def test_explicit_timed_playback_and_next_start_is_immediate(self):
        self.session.start('A01', 'rhesus', consent=True, playback_mode='timed', duration_s=60)
        self.advance(59.9)
        self.assertIsNone(self.session.tick())
        self.advance(.1)
        end = self.session.tick()
        self.assertEqual(end['reason'], 'time_limit')
        self.assertEqual(end['elapsed_s'], 60)
        self.assertEqual(self.session.status()['phase'], 'idle')
        self.assertEqual(self.session.status()['quiet_remaining_s'], 0)
        self.session.start('S00', 'rhesus', initiation='operator')
        self.session.stop('manual')
        with self.assertRaises(ValueError):
            self.session.start('A01', 'rhesus')
        self.assertEqual(self.session.start('A01', 'rhesus', consent=True)['still_id'], 'S00')

    def test_full_file_waits_for_decoder_end_despite_loading_or_elapsed_time(self):
        active = self.session.start('V11', 'beagle', initiation='operator')
        self.assertEqual(active['playback_mode'], 'full')
        self.assertAlmostEqual(active['duration_s'], 1023.957)
        # A slow decoder/startup does not use up any part of a complete file.
        self.advance(2000)
        self.assertIsNone(self.session.tick())
        self.assertFalse(self.session.status()['time_limit_reached'])
        self.assertAlmostEqual(self.session.status()['remaining_s'], 1023.957)
        self.session.update_playback(80., duration_s=1024.)
        self.assertAlmostEqual(self.session.status()['remaining_s'], 944.)
        # Final position can arrive before the actual EOF event.
        self.session.update_playback(1024.)
        self.assertEqual(self.session.status()['remaining_s'], 0.)
        self.assertIsNone(self.session.tick())
        self.assertIsNotNone(self.session.active)
        end = self.session.stop('file_ended')
        self.assertEqual(end['reason'], 'file_ended')
        self.assertEqual(end['decoder_position_s'], 1024.)
        self.assertIsNone(self.session.tick())

    def test_full_duration_requires_finite_metadata_and_timed_has_no_minute_cap(self):
        for bad in (None, 0, -1, True, float('nan'), float('inf')):
            with self.subTest(duration=bad):
                self.session.items['V11']['duration_s']=bad
                with self.assertRaises(ValueError):
                    self.session.start('V11', 'beagle', initiation='operator', playback_mode='full')
                self.assertIsNone(self.session.active)
        active = self.session.start('A06', 'beagle', initiation='operator', duration_s=120)
        self.assertEqual(active['playback_mode'], 'timed')
        self.advance(61)
        self.assertIsNone(self.session.tick())
        self.advance(59)
        self.assertTrue(self.session.status()['time_limit_reached'])
        self.assertEqual(self.session.tick()['reason'], 'time_limit')

    def test_manual_initiation_is_not_recorded_as_animal_choice(self):
        record = self.session.start('A01', 'rhesus', initiation='operator')
        self.assertEqual(record['initiation'], 'operator')
        self.assertFalse(record['consent'])
        self.assertFalse(record['choice_observed'])
        self.session.stop('manual')
        self.advance(60)
        with self.assertRaises(ValueError):
            self.session.start('A01', 'rhesus', initiation='perception')
        observed = self.session.start('A01', 'rhesus', consent=True)
        self.assertTrue(observed['choice_observed'])
        self.assertEqual(observed['initiation'], 'observed_choice')

    def test_settings_validation_is_atomic(self):
        for kwargs in ({'volume': 80}, {'volume': True}, {'playback_mode':'loop'},
                       {'duration_s': float('nan')}, {'duration_s': 0},
                       {'still_id': 'V01'}, {'muted': 'false'}, {'context': {'bad': float('nan')}}):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    self.session.start('A01', 'rhesus', consent=True, **kwargs)
                self.assertIsNone(self.session.active)

    def test_no_automatic_continuation_and_multiple_start_is_rejected(self):
        first = self.session.start('V06', 'beagle', consent=True, muted=True, volume=5)
        self.assertTrue(first['muted'])
        with self.assertRaises(ValueError):
            self.session.start('V07', 'beagle', consent=True)
        self.assertEqual(self.session.active['session_id'], first['session_id'])
        self.advance(25)
        self.session.stop('ended')
        self.advance(100)
        self.assertIsNone(self.session.tick())
        self.assertIsNone(self.session.active)

    def test_missing_or_escaping_media_does_not_start(self):
        media_path('A01', self.root).unlink()
        with self.assertRaises(FileNotFoundError):
            self.session.start('A01', 'rhesus', consent=True)
        with self.assertRaises(ValueError):
            media_path({'path': '../../outside', 'id': 'bad'}, self.root)
        outside = Path(self.temp.name) / 'outside.mp3'
        outside.write_bytes(b'outside')
        path = self.root / 'assets/welfare/media/A01_stream.mp3'
        path.symlink_to(outside)
        with self.assertRaises(ValueError):
            self.session.start('A01', 'rhesus', consent=True)
        self.assertIsNone(self.session.active)

    def test_restart_ignores_legacy_wait_and_does_not_resume_media(self):
        self.session.start('A01', 'rhesus', consent=True)
        restarted = self.new_session()
        self.assertIsNone(restarted.active)
        self.assertEqual(restarted.status()['phase'], 'idle')
        self.session.stop('manual')
        (self.state_dir/'session_state.json').write_text(json.dumps({
            'playing':True, 'quiet_until_unix_s':self.wall+3600}))
        restarted = self.new_session()
        self.assertEqual(restarted.status()['quiet_remaining_s'], 0)
        self.assertIsNone(restarted.active)
        self.assertEqual(restarted.start('A01', 'rhesus', initiation='operator')['media_id'], 'A01')

    def test_stop_works_when_history_storage_fails(self):
        self.session.start('A01', 'rhesus', consent=True)
        self.session.state_dir = Path(self.temp.name) / 'not_a_directory'
        self.session.state_dir.write_text('occupied')
        record = self.session.stop('withdrawal')
        self.assertEqual(record['reason'], 'withdrawal')
        self.assertIsNone(self.session.active)
        self.assertTrue(self.session.logging_error)

    def test_malformed_persisted_state_is_reported_without_crashing(self):
        self.state_dir.mkdir()
        for data in ('[]', 'null', '{'):
            with self.subTest(data=data):
                (self.state_dir / 'session_state.json').write_text(data)
                restarted = self.new_session()
                self.assertIsNone(restarted.active)
                self.assertEqual(restarted.status()['phase'], 'idle')
                self.assertEqual(restarted.status()['quiet_remaining_s'], 0)
                self.assertTrue(restarted.logging_error)

    def test_obsolete_quiet_fields_never_gate_playback_even_if_invalid(self):
        self.state_dir.mkdir()
        for old_value in ('bad', float('nan'), True, self.wall+100000):
            with self.subTest(old_value=old_value):
                (self.state_dir/'session_state.json').write_text(json.dumps({
                    'playing':True, 'quiet_until_unix_s':old_value}))
                restarted = self.new_session()
                self.assertEqual(restarted.status()['phase'], 'idle')
                self.assertEqual(restarted.status()['quiet_remaining_s'], 0)
                restarted.start('A01', 'rhesus', initiation='operator')
                restarted.stop('manual')

    def test_observations_and_no_choice_are_recorded_without_playback(self):
        self.session.record_observation({'animal_id': 'B-2', 'outcome': 'no_choice'})
        self.assertIsNone(self.session.active)
        session = self.session.start('S00', 'beagle', consent=True)
        self.assertTrue(session['muted'])
        self.session.stop('manual')
        self.session.record_observation({'session_id': session['session_id'], 'after': 'returned to sniffing'})
        records = self.session.recent_history(3)
        self.assertEqual([x['event'] for x in records], ['observation', 'end', 'start'])
        self.assertEqual(records[0]['session_id'], session['session_id'])

    def test_explicit_unlinked_no_choice_does_not_inherit_previous_session(self):
        previous = self.session.start('S00', 'beagle', consent=True)
        self.session.stop('ended')
        record = self.session.record_observation({'outcome': 'no_choice', 'session_id': None})
        self.assertIsNone(record['session_id'])
        self.assertEqual(self.session.last['session_id'], previous['session_id'])
        self.assertIsNone(self.session.recent_history(1)[0]['session_id'])

    def test_installer_refuses_changed_archive_without_writes(self):
        archive = Path(self.temp.name) / 'bad.zip'
        with ZipFile(archive, 'w') as output:
            output.writestr('media/A01_stream.mp3', b'unexpected')
            output.writestr('../../escape', b'unsafe')
        existing = media_path('A01', self.root).read_bytes()
        with self.assertRaises(ValueError):
            install_media(archive, self.root)
        self.assertEqual(media_path('A01', self.root).read_bytes(), existing)
        self.assertFalse((Path(self.temp.name) / 'escape').exists())

    def _small_source_archive(self, *, explicit_sources=False):
        """Valid small test archive: preserve all original identifiers/checks."""
        catalog = load_catalog(self.root)
        for item in catalog['items']:
            path = self.root/'assets/welfare'/item['path']
            data = path.read_bytes()
            item['size_bytes'] = len(data)
            item['sha256'] = hashlib.sha256(data).hexdigest()
            if explicit_sources and item['id'] in ORIGINAL_MEDIA_IDS:
                item['source_archive'] = catalog['source_archive']
        archive = Path(self.temp.name)/'renamed-original.zip'
        with ZipFile(archive, 'w') as output:
            for item in catalog['items']:
                if item.get('source_archive', catalog['source_archive']) == catalog['source_archive']:
                    output.writestr(item['path'], (self.root/'assets/welfare'/item['path']).read_bytes())
        return catalog, archive

    def test_original_archive_restore_preserves_external_media_and_skips_missing_download(self):
        catalog, archive = self._small_source_archive(explicit_sources=True)
        external = dict(catalog['items'][0], id='LOCAL_TEST_VIDEO', kind='video',
                        path='media/local-test.mp4', source_archive=None)
        catalog['items'].append(external)
        path = self.root/'assets/welfare'/external['path']
        path.write_bytes(b'local-download-must-not-change')
        config = self.root/'simulation/config/welfare_media.json'
        config.write_text(json.dumps(catalog))
        restored = install_media(archive, self.root)
        self.assertEqual(len(restored), len(ORIGINAL_MEDIA_IDS))
        self.assertEqual(path.read_bytes(), b'local-download-must-not-change')
        path.unlink()
        self.assertEqual(len(install_media(archive, self.root)), len(ORIGINAL_MEDIA_IDS))
        self.assertFalse(path.exists())  # Original ZIP cannot restore a download.

    def test_invalid_or_reassigned_original_sources_are_rejected_before_writes(self):
        catalog, archive = self._small_source_archive()
        config = self.root/'simulation/config/welfare_media.json'
        first = catalog['items'][0]
        first_file = self.root/'assets/welfare'/first['path']
        before = first_file.read_bytes()
        for invalid in (None, '', False, 1, [], {}, '../other.zip', 'folder/other.zip',
                        'https://example.com/media.zip', ' other.zip', 'other.tar', 'other.zip'):
            with self.subTest(source=invalid):
                first['source_archive'] = invalid
                config.write_text(json.dumps(catalog))
                with self.assertRaises(ValueError):
                    install_media(archive, self.root)
                self.assertEqual(first_file.read_bytes(), before)

    def test_invalid_source_field_on_new_media_does_not_silently_skip_it(self):
        catalog, archive = self._small_source_archive()
        external = dict(catalog['items'][0], id='LOCAL_TEST_VIDEO', path='media/local-test.mp4')
        catalog['items'].append(external)
        config = self.root/'simulation/config/welfare_media.json'
        for invalid in ('', False, 0, [], {}, '../other.zip'):
            with self.subTest(source=invalid):
                external['source_archive'] = invalid
                config.write_text(json.dumps(catalog))
                with self.assertRaises(ValueError):
                    install_media(archive, self.root)

    def test_new_media_without_source_still_requires_default_archive_membership(self):
        catalog, archive = self._small_source_archive()
        catalog['items'].append(dict(catalog['items'][0], id='LOCAL_TEST_VIDEO',
                                     path='media/local-test.mp4'))
        (self.root/'simulation/config/welfare_media.json').write_text(json.dumps(catalog))
        with self.assertRaisesRegex(ValueError, 'Missing or duplicated archive entry'):
            install_media(archive, self.root)

    def test_external_entry_does_not_weaken_original_hash_or_prewrite_validation(self):
        catalog, archive = self._small_source_archive()
        first = catalog['items'][0]
        missing_target = self.root/'assets/welfare'/first['path']
        missing_target.unlink()
        original_last = next(x for x in reversed(catalog['items']) if x['id'] in ORIGINAL_MEDIA_IDS)
        original_last['sha256'] = '0'*64
        catalog['items'].append(dict(first, id='LOCAL_TEST_VIDEO',
                                     path='media/local-test.mp4', source_archive=None))
        (self.root/'simulation/config/welfare_media.json').write_text(json.dumps(catalog))
        with self.assertRaisesRegex(ValueError, 'Media checksum mismatch'):
            install_media(archive, self.root)
        self.assertFalse(missing_target.exists(), 'Validation failure must not partially extract earlier files')


if __name__ == '__main__':
    unittest.main()
