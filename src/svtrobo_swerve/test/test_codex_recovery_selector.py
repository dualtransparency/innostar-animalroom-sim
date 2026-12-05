"""Offline selector contract: fake subprocess, no login, network or hardware."""
import copy
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import codex_recovery_selector as selector


def request():
    return dict(incident_id='offline-incident-1', snapshot_hash='a'*64,
        captured_monotonic_s=100., expires_monotonic_s=109., candidates=[
            dict(id='retreat_15cm', executable=True, reason='rear measured clear',
                 evidence=dict(rear_m=1.2, source_age_s=.02, attempts=0)),
            dict(id='left_20cm', executable=False, reason='left blocked', evidence=dict(left_m=.15))])


class Clock:
    value = 100.1
    def __call__(self):return self.value


def event_rows(answer):
    return [dict(type='thread.started', thread_id='fake'), dict(type='turn.started'),
        dict(type='item.completed', item=dict(type='agent_message', text=answer)),
        dict(type='turn.completed', usage=dict(input_tokens=10, output_tokens=10))]


class FakeProcess:
    def __init__(self, command, **kwargs):
        self.command, self.kwargs = command, kwargs
        self.pid, self.returncode = 1234567, 0
        self.calls = []
    def communicate(self, input=None, timeout=None):
        self.calls.append((input, timeout))
        answer = json.dumps(dict(candidate_id='retreat_15cm', reason='后方测距有效，先退离当前障碍。'))
        self.proposal = answer
        self.rows = event_rows(answer)
        self.finish()
        return None, None
    def finish(self):
        out = self.kwargs['stdout'];out.seek(0);out.truncate()
        out.write(('\n'.join(json.dumps(e) for e in self.rows)+'\n').encode());out.flush()
        (Path(self.kwargs['cwd'])/'proposal.json').write_text(self.proposal)


class SelectorTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.socket_guard = patch.object(socket, 'socket', side_effect=AssertionError('No hardware/network'))
        self.socket_guard.start();self.addCleanup(self.socket_guard.stop)

    def run_request(self, source=None, factory=FakeProcess, **kwargs):
        return selector.request_selection(source or request(), executable='/fake/codex',
            clock=self.clock, popen_factory=factory, **kwargs)

    def test_success_uses_exact_model_isolation_filtered_environment_and_bound_metadata(self):
        instances = []
        def factory(*args, **kwargs):
            value = FakeProcess(*args, **kwargs);instances.append(value);return value
        source = request();source['candidates'][0]['private_source'] = 'not-sent'
        with patch.dict(os.environ, OPENAI_API_KEY='not-sent', ROS_DOMAIN_ID='0', CODEX_HOME='/not-sent'):
            decision, metadata = self.run_request(source, factory)
        self.assertEqual(set(decision), {'candidate_id', 'reason'})
        self.assertEqual(decision['candidate_id'], 'retreat_15cm');self.assertTrue(metadata['accepted'])
        self.assertEqual(metadata['snapshot_hash'], source['snapshot_hash'])
        self.assertEqual(metadata['incident_id'], source['incident_id'])
        proc = instances[0];command = proc.command
        self.assertEqual(command[command.index('--model')+1], 'gpt-6-astra')
        self.assertEqual(command[command.index('--sandbox')+1], 'read-only')
        for flag in ('--ignore-user-config', '--ignore-rules', '--no-daemon', '--ephemeral', '--json'):
            self.assertIn(flag, command)
        for feature in selector.isolated.DISABLED_FEATURES:self.assertIn('features.'+feature+'=false', command)
        self.assertIn('mcp_servers={}', command);self.assertIn('web_search="disabled"', command)
        self.assertFalse(proc.kwargs['shell']);self.assertTrue(proc.kwargs['start_new_session'])
        self.assertNotEqual(Path(proc.kwargs['cwd']), ROOT)
        for key in ('OPENAI_API_KEY', 'CODEX_HOME', 'ROS_DOMAIN_ID'):self.assertNotIn(key, proc.kwargs['env'])
        self.assertNotIn('private_source', proc.calls[0][0].decode())
        self.assertNotIn('not-sent', proc.calls[0][0].decode())
        self.assertEqual(proc.calls[0][1], 8.)

    def test_schema_enumerates_only_executable_candidates_and_hold(self):
        self.assertEqual(selector.decision_schema(request())['properties']['candidate_id']['enum'],
                         ['hold', 'retreat_15cm'])

    def test_model_can_choose_hold_and_is_never_given_execution_authority(self):
        class Hold(FakeProcess):
            def communicate(self, input=None, timeout=None):
                super().communicate(input, timeout)
                self.proposal = json.dumps(dict(candidate_id='hold', reason='缺少可靠净空证据。'))
                self.rows = event_rows(self.proposal);self.finish()
        decision, metadata = self.run_request(factory=Hold)
        self.assertEqual(decision['candidate_id'], 'hold');self.assertTrue(metadata['accepted'])
        self.assertFalse(metadata['hardware_execution_available'])

    def test_invalid_input_is_rejected_before_spawning(self):
        for mutation in ('expired', 'future', 'stale', 'long_lifetime', 'wrong_hash', 'wrong_incident',
                         'duplicate', 'reserved', 'nonbool', 'too_many', 'nonfinite', 'deep', 'too_big'):
            with self.subTest(mutation=mutation):
                source = request()
                if mutation == 'expired':source['expires_monotonic_s'] = 100.
                elif mutation == 'future':source['captured_monotonic_s'] = 101.
                elif mutation == 'stale':source['captured_monotonic_s'] = 99.
                elif mutation == 'long_lifetime':source['expires_monotonic_s'] = 111.
                elif mutation == 'wrong_hash':source['snapshot_hash'] = 'other'
                elif mutation == 'wrong_incident':source['incident_id'] = '../fake'
                elif mutation == 'duplicate':source['candidates'].append(copy.deepcopy(source['candidates'][0]))
                elif mutation == 'reserved':source['candidates'][0]['id'] = 'hold'
                elif mutation == 'nonbool':source['candidates'][0]['executable'] = 1
                elif mutation == 'too_many':source['candidates'] *= 8
                elif mutation == 'nonfinite':source['candidates'][0]['evidence']['rear_m'] = float('nan')
                elif mutation == 'deep':source['candidates'][0]['evidence'] = {'a':[[[[[[1]]]]]]}
                else:source['candidates'][0]['evidence']['x'] = 'a'*513
                with self.assertRaises(selector.SelectionRejected):
                    self.run_request(source, lambda *_a, **_k: self.fail('must not spawn'))

    def test_no_executable_candidates_does_not_invoke_model(self):
        source = request();source['candidates'][0]['executable'] = False
        decision, metadata = self.run_request(source, lambda *_a, **_k: self.fail('must not spawn'))
        self.assertEqual(decision['candidate_id'], 'hold');self.assertFalse(metadata['accepted'])

    def test_strict_response_rejects_forgery_ineligible_extra_fields_and_duplicate_keys(self):
        values = [dict(candidate_id='left_20cm', reason='x'), dict(candidate_id='invented', reason='x'),
                  dict(candidate_id='retreat_15cm', reason='x', command='move'),
                  dict(candidate_id='retreat_15cm', reason=''), dict(candidate_id='retreat_15cm', reason='x'*321),
                  '{"candidate_id":"hold","candidate_id":"retreat_15cm","reason":"x"}',
                  '{"candidate_id":"hold","reason":NaN}', 'not json']
        for value in values:
            with self.subTest(value=str(value)[:70]):
                class Bad(FakeProcess):
                    def communicate(self, input=None, timeout=None):
                        super().communicate(input, timeout)
                        self.proposal = value if isinstance(value, str) else json.dumps(value)
                        self.rows = event_rows(self.proposal);self.finish()
                decision, metadata = self.run_request(factory=Bad)
                self.assertEqual(decision['candidate_id'], 'hold');self.assertFalse(metadata['accepted'])

    def test_structured_file_must_match_completed_model_message(self):
        class Forged(FakeProcess):
            def communicate(self, input=None, timeout=None):
                super().communicate(input, timeout)
                self.proposal = json.dumps(dict(candidate_id='hold', reason='different'))
                self.finish()
        decision, metadata = self.run_request(factory=Forged)
        self.assertEqual(decision['candidate_id'], 'hold')
        self.assertIn('differs', metadata['rejection_reason'])

    def test_tool_events_errors_and_replayed_or_misordered_turns_are_rejected(self):
        for kind in ('command_execution', 'mcp_tool_call', 'web_search', 'file_change', 'function_call',
                     'unknown', 'error', 'duplicate_turn', 'after_turn'):
            with self.subTest(kind=kind):
                class Bad(FakeProcess):
                    def communicate(self, input=None, timeout=None):
                        super().communicate(input, timeout)
                        if kind == 'duplicate_turn':self.rows.append(dict(type='turn.completed'))
                        elif kind == 'after_turn':self.rows.append(dict(type='item.completed', item=dict(type='reasoning')))
                        else:self.rows.insert(2, dict(type='item.completed', item=dict(type=kind, text='private-device-data')))
                        self.finish()
                with tempfile.TemporaryDirectory() as folder:
                    decision, metadata = self.run_request(factory=Bad, audit_dir=folder)
                    self.assertEqual(decision['candidate_id'], 'hold');self.assertFalse(metadata['accepted'])
                    self.assertNotIn('private-device-data', (Path(folder)/'selection.json').read_text())

    def test_known_disabled_startup_notice_remains_accepted(self):
        class Notice(FakeProcess):
            def communicate(self, input=None, timeout=None):
                super().communicate(input, timeout)
                self.rows.insert(1, dict(type='item.completed', item=dict(type='error',
                    message=selector.isolated.CODE_MODE_DISABLED_STARTUP_MESSAGE)))
                self.finish()
        _, metadata = self.run_request(factory=Notice)
        self.assertTrue(metadata['accepted'])

    def test_snapshot_incident_or_candidates_changed_during_call_returns_hold(self):
        for mutation in ('snapshot', 'incident', 'candidates'):
            with self.subTest(mutation=mutation):
                source = request();current = dict(incident_id=source['incident_id'], snapshot_hash=source['snapshot_hash'])
                class Changed(FakeProcess):
                    def communicate(self, input=None, timeout=None):
                        super().communicate(input, timeout)
                        if mutation == 'snapshot':current['snapshot_hash'] = 'b'*64
                        elif mutation == 'incident':current['incident_id'] = 'new'
                        else:source['candidates'][0]['executable'] = False
                decision, metadata = self.run_request(source, Changed, current_context=lambda: current)
                self.assertEqual(decision['candidate_id'], 'hold');self.assertFalse(metadata['accepted'])

    def test_stale_identity_is_rejected_before_call(self):
        with self.assertRaisesRegex(selector.SelectionRejected, 'changed'):
            self.run_request(current_context=lambda: dict(incident_id='other', snapshot_hash='a'*64))

    def test_late_reply_expiration_and_clock_regression_cannot_resume(self):
        for end in (99., 109., 108.2):
            with self.subTest(end=end):
                self.clock.value = 100.1
                clock = self.clock
                class Late(FakeProcess):
                    def communicate(self, input=None, timeout=None):
                        super().communicate(input, timeout);clock.value = end
                decision, metadata = self.run_request(factory=Late)
                self.assertEqual(decision['candidate_id'], 'hold');self.assertFalse(metadata['accepted'])

    def test_timeout_kills_process_group_and_returns_hold(self):
        class Timeout(FakeProcess):
            def communicate(self, input=None, timeout=None):
                if input is not None:raise subprocess.TimeoutExpired(self.command, timeout)
                self.returncode = -15;return None, None
        with patch.object(os, 'killpg') as kill:
            decision, metadata = self.run_request(factory=Timeout)
        kill.assert_called_once_with(1234567, signal.SIGTERM)
        self.assertEqual(decision['candidate_id'], 'hold');self.assertEqual(metadata['outcome'], 'timeout')

    def test_failed_exit_and_oversized_output_are_rejected_and_secrets_redacted(self):
        for failure in ('exit', 'output'):
            class Bad(FakeProcess):
                def communicate(self, input=None, timeout=None):
                    super().communicate(input, timeout)
                    if failure == 'exit':
                        self.returncode = 1
                        self.kwargs['stderr'].write(b'Bearer private-token sk-proj-abcdefghij')
                        self.kwargs['stderr'].flush()
                    else:self.kwargs['stdout'].write(b'x'*(selector.MAX_STREAM_BYTES+1))
            decision, metadata = self.run_request(factory=Bad)
            self.assertEqual(decision['candidate_id'], 'hold');self.assertFalse(metadata['accepted'])
            self.assertNotIn('private-token', json.dumps(metadata));self.assertNotIn('sk-proj-abcdefghij', json.dumps(metadata))


if __name__ == '__main__':unittest.main()
