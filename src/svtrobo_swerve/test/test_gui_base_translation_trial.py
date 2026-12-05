"""GUI backend protocol tests. Files, clocks and passive hardware are faked."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import gui_base_translation_trial as trial

CONFIG = {'wheel_perimeter_m': .647, 'calibration_id': 'calibration'}


def input_record(now=100., **changes):
    value = dict(schema_version=1, kind='gui_base_trial_input_v1', boot_id=trial.ipc.BOOT,
        session_id=None, monotonic_s=now, request_id=None, active=False,
        awaiting_terminal=False, execution_enabled=False, manual_armed=False,
        neutral=True, ready=True, reason='idle', sent_twist=[0.,0.,0.],
        steering_feedback=None, arm_resident_owner=None)
    value.update(changes)
    return value


class Held(RuntimeError):
    pass


class Harness:
    def __init__(self, *, execute=True, cancel_immediately=False, cancel_running=False, proof=True):
        self.now, self.x, self.speed = 100., 0., 0.
        self.execute, self.cancel_immediately, self.cancel_running = execute, cancel_immediately, cancel_running
        self.proof_value, self.ready_count = proof, 0
        self.session_id = self.request_id = None
        self.terminal = False
        self.states = []
        self.writes = []

    def sleep(self, dt):
        self.x += self.speed*dt; self.now += dt

    def read(self, path):
        if Path(path) != trial.INPUT:
            raise AssertionError('Backend must not read GUI requests or old social input')
        if self.execute and self.ready_count >= 2:
            self.request_id = 'new-gui-request'
        pending = self.request_id is not None and not self.terminal
        cancelled = pending and (self.cancel_immediately or self.cancel_running and self.x > .02)
        return input_record(self.now, session_id=self.session_id, request_id=self.request_id,
            active=pending and not cancelled, awaiting_terminal=pending,
            execution_enabled=pending and not cancelled,
            neutral=not cancelled, reason='button_b' if cancelled else 'idle')

    def write(self, path, value):
        path=Path(path); self.writes.append(path)
        if path.name == 'svtrobo-ui-trial-state.json':
            state=copy.deepcopy(value);self.states.append(state)
            self.session_id=state['session_id']
            if state['stage']=='ready':self.ready_count+=1
            if state['phase'] in ('finished','aborted') and state['can_execute'] is False:
                self.terminal=True
            control=state.get('distance_control') or {}
            self.speed=control.get('command_rpm',0)*.647/60. if state['base_velocity'][0] else 0.
        elif path.parent == self.folder:
            self.real_write(path,value)
        else:
            raise AssertionError('Unexpected IPC mutation: '+str(path))

    def odometry(self):
        return dict(boot_id=trial.ipc.BOOT, session_id='wheel-session', calibration_id='calibration',
            config=dict(CONFIG), valid=True, online=True, monotonic_s=self.now, sample_time_s=self.now,
            x_m=self.x, y_m=0., yaw_rad=0., path_m=self.x, vx_m_s=self.speed, vy_m_s=0.,
            wz_rad_s=0., gap_count=0, feedback=dict(valid=True, steering_rad=[0.]*4,
                source_times_s=[self.now]*8, fault_codes={'steering':[0]*4}))

    def open(self):return self
    def close(self):pass
    def poll(self):pass
    def reset_distance(self):pass
    def health(self, stationary=False):return {'stationary':stationary}
    def snapshot(self):return self.health()
    def __enter__(self):return self
    def __exit__(self,*unused):pass

    def prepare(self, request_id, direction, monitor, *, session):
        session.check_request(request_id)
        if session.INPUT != trial.INPUT or direction != 'up':raise AssertionError('Wrong endpoint/direction')
        trial.coordinator.output(request_id,'preparing',session=session,stage='steering_alignment',
                                 steering_prepare_heading=0.)

    def install(self, stack, folder):
        self.folder=folder;self.real_write=trial.ipc.write
        stack.enter_context(patch.object(trial.time,'monotonic',lambda:self.now))
        stack.enter_context(patch.object(trial.time,'sleep',self.sleep))
        stack.enter_context(patch.object(trial.ipc,'read',self.read))
        stack.enter_context(patch.object(trial.ipc,'write',self.write))
        stack.enter_context(patch.object(trial,'BaseMotionMonitor',return_value=self))
        stack.enter_context(patch.object(trial.coordinator,'load_odometry_config',lambda:dict(CONFIG)))
        stack.enter_context(patch.object(trial.coordinator,'read_distance_odometry',self.odometry))
        stack.enter_context(patch.object(trial.coordinator,'prepare_steering',self.prepare))
        self.proof=stack.enter_context(patch.object(trial.coordinator,'verify_base_stopped',return_value={'confirmed':self.proof_value}))
        self.hold=stack.enter_context(patch.object(trial,'fault_hold',side_effect=Held('hold')))
        stack.enter_context(patch.object(trial.coordinator,'STOPPED',False))
        stack.enter_context(patch.object(trial.coordinator,'RESIDENT',None))


class EndpointTests(unittest.TestCase):
    def endpoint(self):return trial.ipc.GuiTrialEndpoint('gui-session',clock=lambda:100.)

    def active(self):return input_record(session_id='gui-session',request_id='request',active=True,
                                       awaiting_terminal=True,execution_enabled=True)

    def test_endpoint_requires_f710_execution_authority_and_exact_identity(self):
        endpoint=self.endpoint()
        with patch.object(endpoint,'read',return_value=self.active()):
            self.assertTrue(endpoint.check_request('request')['execution_enabled'])
        changes=[{'manual_armed':True},{'execution_enabled':False},{'neutral':False},{'ready':False},
            {'active':False},{'awaiting_terminal':False},{'arm_resident_owner':'other'},
            {'session_id':'other'},{'request_id':'other'},{'boot_id':'other'},
            {'kind':'social_input'},{'schema_version':True},{'monotonic_s':99.7}]
        for change in changes:
            record=self.active();record.update(change)
            with self.subTest(change=change),patch.object(endpoint,'read',return_value=record):
                with self.assertRaises(RuntimeError):endpoint.check_request('request')

    def test_endpoint_finite_stamp_and_write_scope(self):
        endpoint=self.endpoint()
        for value in (float('nan'),float('inf'),True,10**400,'100'):
            record=self.active();record['monotonic_s']=value
            self.assertFalse(endpoint.fresh(record))
        for path in (endpoint.INPUT,trial.ipc.OUTPUT,trial.ipc.RUN/'svtrobo-ui-trial-request.json'):
            with self.assertRaises(RuntimeError):endpoint.write(path,{})

    def test_shared_output_injection_does_not_tick_resident_or_use_old_path(self):
        endpoint=self.endpoint();resident=Mock()
        with patch.object(trial.ipc,'write') as write,patch.object(trial.coordinator,'RESIDENT',resident):
            trial.coordinator.output('request','running',session=endpoint,base_velocity=[.04,0.,0.])
        resident.tick.assert_not_called()
        path,state=write.call_args.args
        self.assertEqual(path,endpoint.OUTPUT)
        self.assertEqual(state['kind'],'gui_base_trial_v1')
        self.assertEqual(state['session_id'],'gui-session')
        self.assertFalse(state['can_execute'])
        self.assertFalse(state['stop_confirmed'])

    def test_prepare_uses_explicit_endpoint_and_never_old_input(self):
        endpoint=self.endpoint();clock=[100.]
        monitor=Mock();monitor.health.return_value=dict(hubs={'front':{'wheel_rpm_vendor_sign':[0.,0.]},
            'rear':{'wheel_rpm_vendor_sign':[0.,0.]}},observed_wheel_travel_m=0.)
        def record():
            return {'sent_twist':[0.,0.,0.], 'steering_feedback':dict(active=True,ready=True,heading=0.,
                max_error=0.,feedback_age=0.,received_monotonic_s=clock[0],source_monotonic_s=clock[0])}
        with patch.object(trial.time,'monotonic',lambda:clock[0]), \
                patch.object(trial.time,'sleep',lambda dt:clock.__setitem__(0,clock[0]+dt)), \
                patch.object(endpoint,'check_request',side_effect=lambda request:record()) as checked, \
                patch.object(trial.ipc,'check_request',side_effect=AssertionError('old IPC used')), \
                patch.object(trial.coordinator,'output') as output, \
                patch.object(trial.coordinator,'STOPPED',False):
            trial.coordinator.prepare_steering('request','up',monitor,session=endpoint)
        self.assertGreater(checked.call_count,1)
        self.assertTrue(all(call.kwargs.get('session') is endpoint for call in output.call_args_list))


class GuiRunnerTests(unittest.TestCase):
    def run_harness(self,harness,ready_timeout=None):
        with tempfile.TemporaryDirectory() as directory,contextlib.ExitStack() as stack:
            folder=Path(directory);harness.install(stack,folder)
            if ready_timeout is not None:stack.enter_context(patch.object(trial,'READY_S',ready_timeout))
            code=trial.execute_once(folder)
            return code,json.loads((folder/'result.json').read_text())

    def test_default_only_prints_plan(self):
        with patch.object(trial,'execute_once') as execute,contextlib.redirect_stdout(io.StringIO()) as printed:
            self.assertEqual(trial.main([]),0)
        execute.assert_not_called();self.assertFalse(json.loads(printed.getvalue())['manual_armed_required'])

    def test_pending_manual_or_resident_startup_has_no_ipc_or_stop_ack(self):
        for change in ({'manual_armed':True},{'awaiting_terminal':True},{'active':True},
                       {'execution_enabled':True},{'arm_resident_owner':'other'}, {'ready':False}):
            with self.subTest(change=change), tempfile.TemporaryDirectory() as directory, \
                    patch.object(trial.time,'monotonic',return_value=100.), \
                    patch.object(trial.ipc,'read',return_value=input_record(**change)), \
                    patch.object(trial,'emit') as output, \
                    patch.object(trial,'BaseMotionMonitor') as monitor, \
                    patch.object(trial.coordinator,'verify_base_stopped') as proof:
                self.assertEqual(trial.execute_once(Path(directory)),1)
                output.assert_not_called();monitor.assert_not_called();proof.assert_not_called()

    def test_full_gui_trial_only_writes_own_state_without_manual_A(self):
        harness=Harness();code,result=self.run_harness(harness)
        self.assertEqual(code,0);self.assertTrue(result['completed']);self.assertTrue(result['f710_terminal_ack'])
        self.assertLessEqual(abs(result['distance_control']['progress_m']-.20),.005)
        positive=[s for s in harness.states if s['base_velocity'][0]>0]
        self.assertTrue(positive)
        self.assertTrue(all(s['request_id']=='new-gui-request' and s['phase']=='running' and not s['can_execute'] for s in positive))
        self.assertTrue(all(not s['can_execute'] for s in harness.states if s['stage']=='terminal'))
        self.assertEqual(harness.states[-1]['stage'],'terminal')
        terminal=[s for s in harness.states if s['stage']=='terminal']
        self.assertGreaterEqual(terminal[-1]['monotonic_s']-terminal[0]['monotonic_s'],2.)
        self.assertTrue(all(path.name not in ('svtrobo-ui-trial-input.json','svtrobo-social-state.json',
            'svtrobo-ui-trial-request.json','svtrobo-ui-trial-heartbeat.json') for path in harness.writes))
        self.assertEqual(harness.proof.call_args.kwargs['session'].session_id,result['session_id'])

    def test_first_pending_read_already_cancelled_still_acks_exact_id(self):
        harness=Harness(cancel_immediately=True);code,result=self.run_harness(harness)
        self.assertEqual(code,1);self.assertEqual(result['request_id'],'new-gui-request')
        self.assertTrue(result['stop_confirmed']);self.assertTrue(result['f710_terminal_ack'])
        self.assertFalse(any(s['base_velocity'][0] for s in harness.states))
        self.assertEqual(harness.states[-1]['request_id'],'new-gui-request')
        harness.hold.assert_not_called()

    def test_running_cancel_zeros_then_acks(self):
        harness=Harness(cancel_running=True);code,result=self.run_harness(harness)
        self.assertEqual(code,1);self.assertTrue(result['stop_confirmed'])
        self.assertTrue(result['f710_terminal_ack']);self.assertLess(harness.x,.20)
        self.assertEqual(harness.speed,0.)

    def test_no_click_timeout_acks_new_session_none_request_without_motion(self):
        harness=Harness(execute=False);code,result=self.run_harness(harness,ready_timeout=.08)
        self.assertEqual(code,1);self.assertIn('window expired',result['error'])
        self.assertTrue(result['f710_terminal_ack']);self.assertIsNone(harness.states[-1]['request_id'])
        self.assertFalse(any(s['base_velocity'][0] for s in harness.states))

    def test_unconfirmed_stop_enters_fault_hold(self):
        harness=Harness(proof=False)
        with self.assertRaises(Held):self.run_harness(harness)
        harness.hold.assert_called_once();self.assertFalse(harness.terminal)
        self.assertEqual(harness.speed,0.)


if __name__=='__main__':unittest.main()
