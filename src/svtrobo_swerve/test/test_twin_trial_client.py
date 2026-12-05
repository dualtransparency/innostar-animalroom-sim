"""Bounded trial IPC tests: temporary files only, never real control paths."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import twin_trial_client as trial


def ready(now=10.):
    state=dict(schema_version=1,kind='gui_base_trial_v1',boot_id='boot',session_id='session',
        monotonic_s=now,phase='aborted',stage='ready',can_execute=True,stop_confirmed=True,
        ready_expires_monotonic_s=190.,request_id=None)
    inputs=dict(schema_version=1,kind='gui_base_trial_input_v1',boot_id='boot',session_id='session',
        monotonic_s=now,ready=True,neutral=True,manual_armed=False,active=False,
        awaiting_terminal=False,arm_resident_owner=None,execution_enabled=False)
    return state,inputs


class AvailabilityTests(unittest.TestCase):
    def test_validated_ready_and_every_missing_input_field(self):
        state,inputs=ready()
        self.assertTrue(trial.availability(state,inputs,boot_id='boot',now=10.)[0])
        for key in ('ready','neutral','manual_armed','active','awaiting_terminal','arm_resident_owner','execution_enabled'):
            missing=copy.deepcopy(inputs);del missing[key]
            self.assertFalse(trial.availability(state,missing,boot_id='boot',now=10.)[0],key)

    def test_stale_future_other_boot_session_and_expired_fail_closed(self):
        state,inputs=ready()
        for invalid,side in [({'monotonic_s':9.7},'state'),({'monotonic_s':10.01},'input'),
                             ({'boot_id':'other'},'state'),({'session_id':'other'},'input'),
                             ({'ready_expires_monotonic_s':10.},'state')]:
            s,i=copy.deepcopy(state),copy.deepcopy(inputs)
            (s if side=='state' else i).update(invalid)
            self.assertFalse(trial.availability(s,i,boot_id='boot',now=10.)[0],invalid)

    def test_preparing_running_fault_and_foreign_owner_cannot_execute(self):
        for change in ({'phase':'preparing'},{'phase':'running'},{'fault':'motor'},{'stop_confirmed':False},{'can_execute':False}):
            state,inputs=ready();state.update(change)
            self.assertFalse(trial.availability(state,inputs,boot_id='boot',now=10.)[0])
        state,inputs=ready();inputs['arm_resident_owner']='other'
        self.assertFalse(trial.availability(state,inputs,boot_id='boot',now=10.)[0])

    def test_fault_or_recovery_flags_at_state_or_result_deny_even_with_stop_proof(self):
        for nested in (False,True):
            for key in ('fault','fault_latched','recovery','recovery_required'):
                state,inputs=ready()
                if nested:state['result']={key:True,'stop_confirmed':True}
                else:state[key]=True
                self.assertFalse(trial.availability(state,inputs,boot_id='boot',now=10.)[0],(nested,key))


class ClientTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.now=10.;self.client=trial.TrialClient(self.temp.name,boot_id='boot',owner_id='ui',clock=lambda:self.now)
        self.write_ready();self.client.heartbeat()

    def write_ready(self):
        self.state,self.inputs=ready(self.now)
        trial.atomic_document(self.client.path('state'),self.state);trial.atomic_document(self.client.path('input'),self.inputs)

    def test_exact_request_has_no_free_trajectory_and_one_execution_per_session(self):
        request=self.client.execute_once()
        self.assertEqual(set(request),{'schema_version','kind','boot_id','session_id','ui_owner_id','request_id','action','monotonic_s','target_request_id'})
        self.assertEqual(request['action'],'execute_once');self.assertIsNone(request['target_request_id'])
        original=self.client.path('request').read_bytes()
        with self.assertRaises(ValueError):self.client.execute_once()
        self.assertEqual(self.client.path('request').read_bytes(),original)

    def test_stale_input_never_writes_execution(self):
        self.now=10.3
        with self.assertRaises(ValueError):self.client.execute_once()
        self.assertFalse(self.client.path('request').exists())

    def test_uncertain_write_consumes_session_without_retry(self):
        actual=trial.atomic_document
        def uncertain(path,document):
            actual(path,document)
            if document.get('action')=='execute_once':raise OSError('uncertain write completion')
        with patch.object(trial,'atomic_document',side_effect=uncertain):
            with self.assertRaises(OSError):self.client.execute_once()
        with self.assertRaises(ValueError):self.client.execute_once()
        self.assertEqual(len(self.client.submitted),1)

    def test_close_only_targets_owned_request_and_stops_heartbeat(self):
        executed=self.client.execute_once()
        self.state.update(session_id='another',request_id='foreign',phase='running')
        trial.atomic_document(self.client.path('state'),self.state)
        self.client.close();stopped=trial.read_document(self.client.path('request'))
        self.assertEqual((stopped['action'],stopped['session_id'],stopped['target_request_id']),('stop','session',executed['request_id']))
        heartbeat=self.client.path('heartbeat').read_bytes();self.now=12.
        self.assertFalse(self.client.heartbeat(force=True));self.assertEqual(self.client.path('heartbeat').read_bytes(),heartbeat)

    def test_close_without_own_submission_never_stops_other_request(self):
        self.state.update(request_id='foreign',phase='running');trial.atomic_document(self.client.path('state'),self.state)
        self.client.close();self.assertFalse(self.client.path('request').exists())

    def test_explicit_stop_can_target_backend_request_even_when_stale(self):
        self.state.update(request_id='current',phase='running');trial.atomic_document(self.client.path('state'),self.state)
        self.now=50.;request=self.client.stop()
        self.assertEqual((request['action'],request['target_request_id']),('stop','current'))

    def test_no_control_directory_creation(self):
        missing=Path(self.temp.name)/'absent';client=trial.TrialClient(missing,boot_id='boot',clock=lambda:10.)
        self.assertFalse(client.heartbeat());self.assertFalse(missing.exists());self.assertFalse(client.poll()['can_execute'])


if __name__=='__main__':unittest.main()
