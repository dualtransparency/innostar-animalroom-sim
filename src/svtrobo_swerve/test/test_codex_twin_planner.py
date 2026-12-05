"""No live model, login, network or hardware calls: fake subprocess only."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import codex_twin_planner as planner
from test_twin_motion_plan import plan,snapshot


def events(item='agent_message'):
    return '\n'.join(json.dumps(e) for e in [dict(type='thread.started',thread_id='fake'),
        dict(type='turn.started'),dict(type='item.completed',item={'type':item,'text':'{}'}),
        dict(type='turn.completed',usage={'input_tokens':10,'output_tokens':20})])+'\n'


class FakeProcess:
    def __init__(self, command, **kwargs):
        self.command,self.kwargs=command,kwargs
        self.pid=1234567;self.returncode=0
    def communicate(self,input=None,timeout=None):
        self.kwargs['stdout'].write(events().encode());self.kwargs['stdout'].flush()
        self.kwargs['stderr'].write(b'normal diagnostic');self.kwargs['stderr'].flush()
        (Path(self.kwargs['cwd'])/'proposal.json').write_text(json.dumps(plan()))
        self.input=input
        return None,None


class CodexPlannerTests(unittest.TestCase):
    def test_command_disables_tools_ignores_config_and_uses_exact_model(self):
        command=planner.build_command('/example/codex',Path('/tmp/isolated'))
        self.assertEqual(command[command.index('--model')+1],'gpt-6-astra')
        for flag in ('--ignore-user-config','--ignore-rules','--ephemeral','--no-daemon','--json'):
            self.assertIn(flag,command)
        self.assertEqual(command[command.index('--sandbox')+1],'read-only')
        for f in planner.DISABLED_FEATURES:self.assertIn('features.'+f+'=false',command)
        self.assertIn('mcp_servers={}',command)
        self.assertIn('web_search="disabled"',command)
        self.assertIn('suppress_unstable_features_warning=true',command)
        self.assertEqual(command[-1],'-')
        self.assertNotIn('--dangerously-bypass-approvals-and-sandbox',command)

    def test_only_selected_state_leaves_host(self):
        state=snapshot();state['private_source']='secret';state['image_bytes']='image'
        state['modalities']={'zed':{'valid':True,'data':{'secret':'private'}}}
        compact=planner.compact_state(state)
        rendered=json.dumps(compact)
        for word in ('private_source','secret','image_bytes','private'):self.assertNotIn(word,rendered)
        self.assertFalse(compact['real_execution_available'])

    def test_unknown_joint_key_cannot_be_used_as_data_exfiltration_field(self):
        state=snapshot();state['joint_positions_rad_m']['API_KEY']='token'
        with self.assertRaises(ValueError):planner.compact_state(state)

    def test_subprocess_environment_excludes_api_keys_and_ros(self):
        with patch.dict(os.environ,{'OPENAI_API_KEY':'do-not-copy','ROS_DOMAIN_ID':'0','CODEX_HOME':'do-not-set'}):
            env=planner.selected_environment()
            for name in ('OPENAI_API_KEY','ROS_DOMAIN_ID','CODEX_HOME'):self.assertNotIn(name,env)
            self.assertEqual(env.get('HOME'),os.environ.get('HOME'))

    def test_model_prompt_contains_constraints_but_no_execution_request(self):
        prompt=planner.make_prompt('礼让同行',planner.compact_state(snapshot()))
        self.assertIn('KINEMATIC PREVIEW',prompt)
        self.assertIn('Do not call any tool',prompt)
        self.assertIn('hypot(dx_m,dy_m)<=0.30',prompt)

    def test_tool_or_unknown_events_fail_closed(self):
        for kind in ('command_execution','file_change','mcp_tool_call','web_search','browser','function_call','unknown'):
            with self.subTest(kind=kind):
                with self.assertRaises(ValueError):planner.inspect_events(events(kind))

    def test_missing_completed_failed_or_malformed_events_rejected(self):
        for text in ('','{}\n','not json\n','{"type":"turn.failed"}\n'):
            with self.assertRaises(ValueError):planner.inspect_events(text)

    def test_startup_error_diagnostics_remain_rejected_and_preserve_redacted_reason(self):
        diagnostic=json.dumps(dict(type='item.completed',item=dict(type='error',
            message='Startup diagnostic: Bearer private-token',command_output='private-device-data')))+'\n'
        text=diagnostic+events()
        with self.assertRaisesRegex(ValueError,'error diagnostic'):
            planner.inspect_events(text)
        rows=planner.rejection_diagnostics(text)
        self.assertTrue(rows[0]['before_turn'])
        self.assertIn('Startup diagnostic:',rows[0]['diagnostic_message'])
        self.assertNotIn('private-token',json.dumps(rows))
        self.assertNotIn('private-device-data',json.dumps(rows))
        self.assertFalse(rows[-1]['before_turn'])

    def test_exact_disabled_code_mode_startup_notice_is_accepted(self):
        rows=[json.loads(line) for line in events().splitlines()]
        rows.insert(1,dict(type='item.completed',item=dict(id='startup-warning',type='error',
            message=planner.CODE_MODE_DISABLED_STARTUP_MESSAGE)))
        accepted=planner.inspect_events('\n'.join(json.dumps(row) for row in rows))
        self.assertEqual(accepted,rows)

    def test_same_notice_after_turn_start_is_rejected(self):
        rows=[json.loads(line) for line in events().splitlines()]
        rows.insert(2,dict(type='item.completed',item=dict(type='error',
            message=planner.CODE_MODE_DISABLED_STARTUP_MESSAGE)))
        with self.assertRaises(ValueError):
            planner.inspect_events('\n'.join(json.dumps(row) for row in rows))

    def test_near_match_extra_fields_and_real_tool_items_never_bypass_notice_check(self):
        for item in (dict(type='error',message=planner.CODE_MODE_DISABLED_STARTUP_MESSAGE+' extra'),
                     dict(type='error',message=planner.CODE_MODE_DISABLED_STARTUP_MESSAGE,command='unsafe'),
                     dict(type='command_execution',message=planner.CODE_MODE_DISABLED_STARTUP_MESSAGE)):
            rows=[json.loads(line) for line in events().splitlines()]
            rows.insert(1,dict(type='item.completed',item=item))
            with self.assertRaises(ValueError):
                planner.inspect_events('\n'.join(json.dumps(row) for row in rows))

    def test_accepted_notice_is_recorded_in_invocation_metadata(self):
        class NoticeProcess(FakeProcess):
            def communicate(self,input=None,timeout=None):
                super().communicate(input,timeout)
                self.kwargs['stdout'].seek(0);self.kwargs['stdout'].truncate()
                rows=[json.loads(line) for line in events().splitlines()]
                rows.insert(1,dict(type='item.completed',item=dict(type='error',
                    message=planner.CODE_MODE_DISABLED_STARTUP_MESSAGE)))
                self.kwargs['stdout'].write(('\n'.join(json.dumps(row) for row in rows)+'\n').encode())
                self.kwargs['stdout'].flush()
                return None,None
        with tempfile.TemporaryDirectory() as d:
            unused,meta,unused_state=planner.request_proposal('邀请',snapshot(),d,
                popen_factory=NoticeProcess,executable='/fake/codex')
            self.assertEqual(len(meta['accepted_startup_diagnostics']),1)
            self.assertEqual(meta['accepted_startup_diagnostics'][0]['message'],
                             planner.CODE_MODE_DISABLED_STARTUP_MESSAGE)

    def test_successful_fake_request_is_structured_and_logged(self):
        instances=[]
        def factory(*args,**kwargs):
            proc=FakeProcess(*args,**kwargs);instances.append(proc);return proc
        with tempfile.TemporaryDirectory() as d:
            result,metadata,state=planner.request_proposal('邀请',snapshot(),d,popen_factory=factory,executable='/fake/codex')
            self.assertEqual(result['intent_zh'],'邀请同行')
            self.assertTrue(metadata['completed'])
            self.assertEqual(metadata['model'],'gpt-6-astra')
            self.assertFalse(instances[0].kwargs['shell'])
            self.assertTrue(instances[0].kwargs['start_new_session'])
            self.assertNotEqual(instances[0].kwargs['cwd'],ROOT)
            self.assertIsInstance(instances[0].input,bytes)
            self.assertTrue((Path(d)/'events.jsonl').exists())
            self.assertTrue((Path(d)/'invocation.json').exists())
            self.assertNotIn('OPENAI_API_KEY',instances[0].kwargs['env'])

    def test_timeout_terminates_entire_process_group(self):
        class TimeoutProcess(FakeProcess):
            def communicate(self,input=None,timeout=None):
                if input is not None:raise subprocess.TimeoutExpired(self.command,timeout)
                self.returncode=-15;return None,None
        with tempfile.TemporaryDirectory() as d,patch.object(os,'killpg') as kill:
            with self.assertRaises(subprocess.TimeoutExpired):
                planner.request_proposal('邀请',snapshot(),d,popen_factory=TimeoutProcess,executable='/fake/codex')
            kill.assert_called_once_with(1234567,signal.SIGTERM)
            self.assertFalse(json.loads((Path(d)/'invocation.json').read_text())['completed'])

    def test_timeout_escalates_to_group_sigkill(self):
        class Stuck:
            pid=7
            calls=0
            def communicate(self,timeout=None):
                self.calls+=1
                if self.calls==1:raise subprocess.TimeoutExpired('fake',timeout)
        with patch.object(os,'killpg') as kill:
            planner._stop_process_group(Stuck())
            self.assertEqual(kill.call_args_list[0].args,(7,signal.SIGTERM))
            self.assertEqual(kill.call_args_list[1].args,(7,signal.SIGKILL))

    def test_rejected_tool_payload_not_saved_in_audit(self):
        class ToolProcess(FakeProcess):
            def communicate(self,input=None,timeout=None):
                self.kwargs['stdout'].write(events('command_execution').replace('"text": "{}"','"aggregated_output": "private_device_data"').encode())
                self.kwargs['stdout'].flush()
                return None,None
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                planner.request_proposal('邀请',snapshot(),d,popen_factory=ToolProcess,executable='/fake/codex')
            self.assertFalse((Path(d)/'events.jsonl').exists())
            self.assertNotIn('private_device_data',(Path(d)/'rejected_event_types.json').read_text())

    def test_model_output_gets_locally_revalidated(self):
        class BadPlan(FakeProcess):
            def communicate(self,input=None,timeout=None):
                super().communicate(input,timeout)
                (Path(self.kwargs['cwd'])/'proposal.json').write_text(json.dumps(plan(dx_m=2.)))
                return None,None
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                planner.request_proposal('邀请',snapshot(),d,popen_factory=BadPlan,executable='/fake/codex')

    def test_report_is_unconditionally_ineligible_for_hardware(self):
        r=planner.make_report(plan(),snapshot(),{'mode':'fake'})
        self.assertFalse(r['hardware_execution_eligible'])
        self.assertFalse(r['physical_execution_performed'])
        self.assertFalse(r['validation']['hardware_execution_eligible'])
        self.assertEqual(r['original_context']['boot_id'],'test-boot')

    def test_sensitive_diagnostics_are_redacted(self):
        text='Bearer fake-token sk-proj-abcdefghij "access_token":"fake-access" refresh_token=\'fake-refresh\''
        safe=planner.redact(text)
        for secret in ('fake-token','sk-proj-abcdefghij','fake-access','fake-refresh'):self.assertNotIn(secret,safe)


if __name__=='__main__':unittest.main()
