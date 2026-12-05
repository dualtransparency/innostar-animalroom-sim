"""Private, bounded, process-persistent planner memory. No robot interfaces."""
from concurrent.futures import ThreadPoolExecutor
import copy
from pathlib import Path
import sqlite3
import stat
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from facility_agent_memory import AgentMemory, MAX_EPISODES


class AgentMemoryTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.path = Path(self.folder.name) / 'private' / 'memory.sqlite3'
        self.memory = AgentMemory(self.path)

    def tearDown(self):
        self.memory.close()
        self.folder.cleanup()

    def remember(self, fingerprint='context', scenario='dog', scene='scene', intent='Inspect kennel', **result):
        return self.memory.remember(scenario, scene, intent, fingerprint,
                                    dict(status='planned', source='cloud', **result))

    def test_private_storage_and_round_trip_preserves_plan_and_planner_source(self):
        plan = {'route': [[i*.01, i*.02, 0] for i in range(5000)], 'targets': ['kennel_1']}
        task = self.remember(plan=plan)
        self.assertEqual(stat.S_IMODE(self.path.parent.stat().st_mode), 0o700)
        self.assertEqual(stat.S_IMODE(self.path.stat().st_mode), 0o600)
        result = self.memory.cached('context')
        self.assertEqual(result['plan'], plan)
        self.assertEqual(result['source'], 'cloud')
        self.assertEqual(result['provenance'], 'simulation')
        self.assertFalse(result['physical_execution_performed'])
        self.assertFalse(result['hardware_execution_eligible'])
        self.assertEqual(self.memory.recall()[0]['state'], 'planned')
        self.assertEqual(self.memory.recall()[0]['task_id'], task)
        self.assertNotIn('plan', self.memory.recall()[0])

    def test_redaction_does_not_mutate_input_or_persist_secrets_images_paths(self):
        original = dict(status='planned', source='local', api_key='forbidden-secret',
                        authorization='Bearer hidden-key', image_url='data:image/png;base64,AAAA',
                        messages=[{'content': 'unbounded prompt'}],
                        plan={'path': [[0, 0], [1, 0]], 'file_path': '/tmp/secret/map.xml',
                              'hardware_execution_allowed': True},
                        reason='Read /home/owner/private.txt with sk-or-v1-' + 'x'*50)
        unchanged = copy.deepcopy(original)
        self.memory.remember('dog', 's', 'Use Bearer abcd /tmp/a.txt', 'context', original)
        self.assertEqual(original, unchanged)
        data = self.path.read_bytes()
        for forbidden in (b'forbidden-secret', b'hidden-key', b'data:image', b'private.txt', b'unbounded prompt', b'sk-or-v1-'):
            self.assertNotIn(forbidden, data)
        result = self.memory.cached('context')
        self.assertEqual(result['plan']['path'], [[0, 0], [1, 0]])
        self.assertFalse(result['plan']['hardware_execution_allowed'])

    def test_exact_cache_expiry_outcomes_and_nonplans(self):
        with patch('facility_agent_memory.time.time', return_value=1000):
            task = self.remember()
        with patch('facility_agent_memory.time.time', return_value=1119):
            self.assertIsNotNone(self.memory.cached('context'))
            self.assertIsNone(self.memory.cached('different'))
        with patch('facility_agent_memory.time.time', return_value=1121):
            self.assertIsNone(self.memory.cached('context'))
        with patch('facility_agent_memory.time.time', return_value=999):
            self.assertIsNone(self.memory.cached('context'))
        self.assertTrue(self.memory.record_outcome(task, 'simulation_completed', 'Reached in simulation'))
        self.assertIsNone(self.memory.cached('context', max_age_s=1e12))
        self.assertFalse(self.memory.record_outcome('missing', 'failed'))
        with self.assertRaises(ValueError):
            self.memory.record_outcome(task, 'physical_success')
        for state in ('needs_input', 'unresolved', 'error'):
            self.memory.remember('dog', 's', 'help', state, {'status': state})
            self.assertIsNone(self.memory.cached(state))

    def test_latest_failure_invalidates_older_same_context_plan(self):
        self.remember()
        self.memory.remember('dog', 'scene', 'Inspect kennel', 'context', {'status': 'error'})
        self.assertIsNone(self.memory.cached('context'))

    def test_recall_uses_production_decision_targets_and_legacy_top_level(self):
        self.remember('production', decision={'target_ids': ['OBS-1308-L-U-1']})
        self.remember('legacy', target_ids=['OBS-1308-R-U-1'])
        episodes = {row['fingerprint']: row for row in self.memory.recall()}
        self.assertEqual(episodes['production']['target_ids'], ['OBS-1308-L-U-1'])
        self.assertEqual(episodes['legacy']['target_ids'], ['OBS-1308-R-U-1'])

    def test_recall_filters_plain_query_and_bounds(self):
        self.remember('a', scenario='dog', scene='one', intent='Inspect LEFT kennel', summary='selected left')
        self.remember('b', scenario='monkey', scene='two', intent='Inspect right cage')
        self.assertEqual(len(self.memory.recall(scenario='dog', scene_hash='one', query='left')), 1)
        self.assertEqual(self.memory.recall(query="' OR 1=1 --"), [])
        self.assertEqual(self.memory.recall(query='%'), [])
        self.assertEqual(self.memory.recall(scenario='dog', scene_hash='two'), [])
        self.assertEqual(self.memory.recall(limit=0), [])
        with self.assertRaises(ValueError):
            self.memory.recall(limit='4')

    def test_retention_is_bounded(self):
        with patch('facility_agent_memory.MAX_EPISODES', 5):
            first = self.remember('old')
            for index in range(8):
                self.remember(str(index))
        episodes = self.memory.recall(limit=100)
        self.assertEqual(len(episodes), 5)
        self.assertNotIn(first, [row['task_id'] for row in episodes])
        self.assertEqual(MAX_EPISODES, 1000)

    def test_escalation_dedup_budget_expiry_and_restart(self):
        with patch('facility_agent_memory.time.time', return_value=1000):
            self.assertEqual(self.memory.claim_escalation('same', max_per_hour=2), (True, 'allowed'))
            with AgentMemory(self.path) as second:
                self.assertEqual(second.claim_escalation('same', max_per_hour=2), (False, 'cooldown'))
                self.assertEqual(second.claim_escalation('other', max_per_hour=2), (True, 'allowed'))
                self.assertEqual(second.claim_escalation('third', max_per_hour=2), (False, 'hourly_budget'))
        with patch('facility_agent_memory.time.time', return_value=4601):
            self.assertEqual(self.memory.claim_escalation('same', max_per_hour=2), (True, 'allowed'))

    def test_simultaneous_workers_share_atomic_hourly_budget(self):
        workers = [AgentMemory(self.path) for _ in range(8)]
        try:
            with ThreadPoolExecutor(max_workers=8) as executor:
                results = list(executor.map(lambda pair: pair[1].claim_escalation(str(pair[0]), max_per_hour=3),
                                            enumerate(workers)))
            self.assertEqual(sum(allowed for allowed, _ in results), 3)
            self.assertEqual(sum(reason == 'hourly_budget' for _, reason in results), 5)
        finally:
            for worker in workers:
                worker.close()

    def test_locked_db_declines_without_unbounded_retry(self):
        other = sqlite3.connect(self.path)
        try:
            other.execute('BEGIN IMMEDIATE')
            self.assertEqual(self.memory.claim_escalation('locked'), (False, 'memory_busy'))
        finally:
            other.rollback()
            other.close()

    def test_invalid_or_oversized_data_is_not_persisted(self):
        for result in ({'value': float('nan')}, {'raw': b'bytes'}, {'list': [0]*10001},
                       {'many': ['x '*8000 for _ in range(140)]}):
            with self.assertRaises(ValueError):
                self.memory.remember('dog', 's', 'task', 'bad', result)
        self.assertEqual(self.memory.recall(), [])
        for args in ({'cooldown_s': float('nan')}, {'max_per_hour': 0}, {'cooldown_s': 3601}):
            with self.assertRaises(ValueError):
                self.memory.claim_escalation('bad', **args)
        for fingerprint in ('', 'x'*257, '/tmp/sensitive/path'):
            with self.assertRaises(ValueError):
                self.memory.cached(fingerprint)

    def test_symlink_database_is_rejected(self):
        linked = self.path.parent / 'link.sqlite3'
        linked.symlink_to(self.path)
        with self.assertRaises(OSError):
            AgentMemory(linked)


if __name__ == '__main__':
    unittest.main()
