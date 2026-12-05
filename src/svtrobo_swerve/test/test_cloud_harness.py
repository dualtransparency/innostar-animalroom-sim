#!/usr/bin/env python3
"""Offline cloud harness contract tests. No provider, ROS or hardware requests.

Run with .venv-agent/bin/python -m unittest discover -s
src/svtrobo_swerve/test -p test_cloud_harness.py -v
"""
from __future__ import annotations

import asyncio
import base64
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from facility_agent_cloud import CloudReasoner, CloudReasonerError, read_api_key

try:
    import pydantic_ai.models
    from pydantic_ai import BinaryContent
    from pydantic_ai.exceptions import ModelHTTPError
    from pydantic_ai.messages import ModelResponse, ToolCallPart, ModelRequest, UserPromptPart
    from pydantic_ai.models.function import FunctionModel
    from pydantic_ai.usage import RequestUsage
    HAVE_SDK = True
except ImportError:
    HAVE_SDK = False

FAKE_KEY = 'sk-or-v1-offline-test-credential-do-not-use'


def final(action='hold', target_ids=None, **extra):
    value = dict(action=action, target_ids=target_ids or [], reason='Grounded local result',
                 question='', evidence=['Simulated scene evidence'])
    value.update(extra)
    return ModelResponse(parts=[ToolCallPart('submit_decision', value)])


class CredentialTests(unittest.TestCase):
    def test_secure_file_and_environment_priority(self):
        with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, {'OPENROUTER_API_KEY': ''}):
            path = Path(temp)/'openrouter.env'
            path.write_text('OPENROUTER_API_KEY='+FAKE_KEY+'\n', encoding='utf-8')
            path.chmod(0o600)
            self.assertEqual(read_api_key(path), FAKE_KEY)
            path.chmod(0o644)
            with self.assertRaises(CloudReasonerError) as error:
                read_api_key(path)
            self.assertEqual(error.exception.code, 'credential_permissions')
            self.assertNotIn(FAKE_KEY, str(error.exception))
            with patch.dict(os.environ, {'OPENROUTER_API_KEY': FAKE_KEY}):
                self.assertEqual(read_api_key(path), FAKE_KEY)

    def test_symlink_credentials_rejected(self):
        with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, {'OPENROUTER_API_KEY': ''}):
            actual = Path(temp)/'actual'
            actual.write_text('OPENROUTER_API_KEY='+FAKE_KEY+'\n', encoding='utf-8')
            actual.chmod(0o600)
            link = Path(temp)/'link'
            link.symlink_to(actual)
            with self.assertRaises(CloudReasonerError) as error:
                read_api_key(link)
            self.assertEqual(error.exception.code, 'credentials_unavailable')

    def test_explicit_model_and_budget_envelope(self):
        for model in ('openai/gpt-4', 'anthropic/claude', 'google/gemini', 'openrouter/auto'):
            with self.subTest(model=model), self.assertRaises(CloudReasonerError):
                CloudReasoner({'fast_model': model})
        for config in ({'base_url': 'https://example.com'}, {'max_requests': 4},
                       {'max_tool_calls': 5}, {'max_output_tokens': 1801},
                       {'timeout_s': float('inf')}, {'max_requests': True}):
            with self.subTest(config=config), self.assertRaises(CloudReasonerError):
                CloudReasoner(config)


@unittest.skipUnless(HAVE_SDK, 'Run SDK tests in the isolated .venv-agent')
class CloudHarnessTests(unittest.TestCase):
    def setUp(self):
        self.environment = patch.dict(os.environ, {'OPENROUTER_API_KEY': FAKE_KEY,
                                                   'PYDANTIC_AI_NO_BANNER': '1'})
        self.environment.start()
        self.addCleanup(self.environment.stop)
        # Any accidentally constructed real provider must fail in this suite.
        self.network = patch.object(pydantic_ai.models, 'ALLOW_MODEL_REQUESTS', False)
        self.network.start()
        self.addCleanup(self.network.stop)

    def reasoner(self, responder, **config):
        instance = CloudReasoner(dict(allow_fallback=False, **config))
        instance._build_model = lambda *_: (FunctionModel(responder), None)
        return instance

    def test_evaluated_target_loop_and_metrics(self):
        calls = []

        async def respond(messages, info):
            calls.append(info)
            if len(calls) == 1:
                self.assertEqual([t.name for t in info.function_tools], ['evaluate_targets'])
                return ModelResponse(parts=[ToolCallPart('evaluate_targets', {'target_ids': ['R2', 'R1']})])
            return final('plan_targets', ['R2', 'R1'])

        result = self.reasoner(respond).run('Inspect R2 then R1', {
            'evaluate_targets': lambda target_ids: {'ok': True, 'targets': target_ids}})
        self.assertEqual(result['decision']['target_ids'], ['R2', 'R1'])
        self.assertEqual(result['metrics']['request_count'], 2)
        self.assertEqual(result['metrics']['tool_calls'], 1)
        self.assertEqual(result['metrics']['image_count'], 0)
        self.assertIsNone(result['metrics']['cost_usd'])
        self.assertEqual(result['evaluations'][0]['target_ids'], ['R2', 'R1'])
        self.assertTrue(calls[0].model_settings['openrouter_provider']['require_parameters'])
        self.assertFalse(calls[0].model_settings['openrouter_reasoning']['enabled'])
        # Neither chosen fast-model endpoint advertises this optional API field;
        # sending even False makes require_parameters routing reject every one.
        self.assertNotIn('parallel_tool_calls', calls[0].model_settings)

    def test_native_client_selects_https_proxy_without_mutating_environment(self):
        from openai import DefaultAsyncHttpxClient
        with patch.dict(os.environ, {'HTTPS_PROXY': 'http://127.0.0.1:7897',
                                     'ALL_PROXY': 'socks://127.0.0.1:7897'}, clear=True), \
                patch('openai.DefaultAsyncHttpxClient', wraps=DefaultAsyncHttpxClient) as factory:
            before = dict(os.environ)
            model, client = CloudReasoner()._build_model('qwen/qwen3.5-9b', FAKE_KEY)
            try:
                self.assertEqual(factory.call_args.kwargs['proxy'], 'http://127.0.0.1:7897')
                self.assertFalse(factory.call_args.kwargs['trust_env'])
                self.assertEqual(model.model_name, 'qwen/qwen3.5-9b')
                self.assertEqual(client.max_retries, 0)
                self.assertEqual(dict(os.environ), before)
            finally:
                asyncio.run(client.close())

    def test_target_plan_requires_exact_local_evaluation(self):
        async def respond(messages, info):
            return final('plan_targets', ['unknown'])

        with self.assertRaises(CloudReasonerError) as error:
            self.reasoner(respond).run('Inspect unknown', {})
        self.assertEqual(error.exception.code, 'unevaluated_queue')

    def test_malformed_structured_decision_never_returns(self):
        async def respond(messages, info):
            return final('clarify', question='')

        with self.assertRaises(CloudReasonerError):
            self.reasoner(respond).run('Ambiguous request', {})

    def test_provider_failure_is_redacted_and_one_fallback(self):
        attempted = []
        async def fail(messages, info):
            raise ModelHTTPError(503, 'test', body={'secret': FAKE_KEY})
        async def success(messages, info):
            return final()
        instance = CloudReasoner()
        def build(name, key):
            attempted.append(name)
            return FunctionModel(fail if len(attempted) == 1 else success), None
        instance._build_model = build
        result = instance.run('Check available choices', {})
        self.assertEqual(attempted, ['qwen/qwen3.5-9b', 'qwen/qwen3.8-27b'])
        self.assertTrue(result['metrics']['fallback_used'])
        self.assertEqual(result['metrics']['request_count'], 2)
        self.assertEqual(result['metrics']['previous_failures'], ['ModelHTTPError'])
        self.assertNotIn(FAKE_KEY, str(result))

    def test_failed_request_consumes_shared_budget(self):
        attempted = []
        async def fail(messages, info):
            attempted.append(1)
            raise ModelHTTPError(503, 'test', body=FAKE_KEY)
        instance = CloudReasoner({'max_requests': 1})
        instance._build_model = lambda *_: (FunctionModel(fail), None)
        with self.assertRaises(CloudReasonerError) as error:
            instance.run('Check', {})
        self.assertEqual(len(attempted), 1)
        self.assertEqual(error.exception.code, 'budget_exhausted')
        self.assertEqual(error.exception.metrics['request_count'], 1)
        self.assertEqual(error.exception.metrics['previous_failures'], ['ModelHTTPError'])
        self.assertNotIn(FAKE_KEY, str(error.exception))
        self.assertNotIn(FAKE_KEY, str(error.exception.metrics))

    def test_ministral_does_not_receive_unsupported_reasoning_parameter(self):
        async def respond(messages, info):
            self.assertNotIn('openrouter_reasoning', info.model_settings)
            return final()
        result = self.reasoner(respond, fast_model='mistralai/ministral-3b-2512').run('Check', {})
        self.assertEqual(result['metrics']['model'], 'mistralai/ministral-3b-2512')

    def test_strong_tier_disables_reasoning_within_same_budget(self):
        async def respond(messages, info):
            self.assertFalse(info.model_settings['openrouter_reasoning']['enabled'])
            self.assertLessEqual(info.model_settings['max_tokens'], 900)
            return final()
        result = self.reasoner(respond, model_role='strong').run('Resolve complex choice', {})
        self.assertEqual(result['metrics']['model'], 'qwen/qwen3.8-27b')
        self.assertFalse(result['metrics']['fallback_used'])

    def test_tool_and_request_budgets_prevent_unbounded_loop(self):
        calls = []
        async def respond(messages, info):
            return ModelResponse(parts=[ToolCallPart('inspect_scene', {'question': 'Again?'})])
        with self.assertRaises(CloudReasonerError):
            self.reasoner(respond, max_tool_calls=1).run('Observe', {
                'inspect_scene': lambda question: calls.append(question) or {'ok': True}})
        self.assertEqual(len(calls), 1)

    def test_total_deadline_cancels_waiting_model(self):
        cancelled = []
        async def respond(messages, info):
            try:
                await asyncio.sleep(3)
            except asyncio.CancelledError:
                cancelled.append(True)
                raise
        begin = time.monotonic()
        with self.assertRaises(CloudReasonerError) as error:
            self.reasoner(respond, timeout_s=.08).run('Observe', {})
        self.assertEqual(error.exception.code, 'deadline_exceeded')
        self.assertEqual(error.exception.metrics['request_count'], 1)
        self.assertLess(time.monotonic()-begin, .8)
        self.assertTrue(cancelled)

    def test_provider_tokens_checked_before_any_tool_runs(self):
        called = []
        async def respond(messages, info):
            return ModelResponse(parts=[ToolCallPart('inspect_scene', {})],
                                 usage=RequestUsage(input_tokens=12001, output_tokens=1))
        with self.assertRaises(CloudReasonerError) as error:
            self.reasoner(respond).run('Observe', {'inspect_scene': lambda question: called.append(1) or {}})
        self.assertEqual(error.exception.code, 'token_limit')
        self.assertEqual(called, [])

    def test_output_allowance_shrinks_for_second_request(self):
        allowances = []
        async def respond(messages, info):
            allowances.append(info.model_settings['max_tokens'])
            if len(allowances) == 1:
                return ModelResponse(parts=[ToolCallPart('inspect_scene', {})],
                                     usage=RequestUsage(input_tokens=10, output_tokens=900))
            response = final()
            response.usage = RequestUsage(input_tokens=10, output_tokens=5)
            return response
        result = self.reasoner(respond, max_output_tokens=905).run('Observe', {'inspect_scene': lambda question: {}})
        self.assertEqual(allowances, [900, 5])
        self.assertEqual(result['metrics']['output_tokens'], 905)

    def test_tool_data_redaction_and_oversized_result(self):
        received = []
        async def respond(messages, info):
            received.append(str(messages))
            if len(received) == 1:
                return ModelResponse(parts=[ToolCallPart('recall_tasks', {})])
            self.assertNotIn(FAKE_KEY, received[-1])
            self.assertIn('tool_result_too_large', received[-1])
            return final(reason=FAKE_KEY)
        result = self.reasoner(respond, max_tool_result_bytes=100).run('A credential '+FAKE_KEY, {
            'recall_tasks': lambda query: {'notes': FAKE_KEY+'x'*400}})
        self.assertNotIn(FAKE_KEY, str(result))
        self.assertNotIn(FAKE_KEY, received[0])
        self.assertEqual(result['metrics']['tool_trace'][0]['status'], 'result_too_large')

    def test_only_explicit_semantic_tools_allowed(self):
        async def respond(messages, info):
            self.fail('Model must not be invoked')
        with self.assertRaises(CloudReasonerError) as error:
            self.reasoner(respond).run('Execute', {'shell': lambda cmd: {}})
        self.assertEqual(error.exception.code, 'invalid_tools')

    def test_selected_image_is_bounded_and_source_labelled(self):
        jpeg = b'\xff\xd8offline-fixture\xff\xd9'
        selection = {'source': 'simulation_capture', 'capture_age_s': 1.,
                     'data_base64': base64.b64encode(jpeg).decode('ascii')}
        async def respond(messages, info):
            contents = [part.content for message in messages if isinstance(message, ModelRequest)
                        for part in message.parts if isinstance(part, UserPromptPart)]
            self.assertTrue(any(isinstance(c, list) and any(isinstance(p, BinaryContent) for p in c) for c in contents))
            self.assertIn('SIMULATED', str(contents))
            return final()
        result = self.reasoner(respond).run('Describe simulated scene', {}, images=[selection])
        self.assertEqual(result['metrics']['image_count'], 1)
        for images in ([selection, selection], [dict(selection, capture_age_s=6)],
                       [dict(selection, source='physical_camera')],
                       [dict(selection, url='https://example.com/image.jpg')],
                       [dict(selection, data_base64='not-base64')]):
            with self.subTest(images=images), self.assertRaises(CloudReasonerError) as error:
                self.reasoner(respond).run('Describe', {}, images=images)
            self.assertEqual(error.exception.code, 'invalid_images')


if __name__ == '__main__':
    unittest.main()
