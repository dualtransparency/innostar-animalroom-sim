"""Four-file integration: real UI client, F710 gate, endpoint and backend.

Only clocks, passive feedback hardware and ideal wheel physics are simulated.
Every protocol document lives in TemporaryDirectory; no /run IPC/device is used.
"""
import contextlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
sys.path.insert(0,str(ROOT/'src/svtrobo_swerve/teleop/f710'))
import gui_base_translation_trial as backend
from f710_gui_trial import GuiTrialGate
from social_session import GuiTrialEndpoint
from twin_trial_client import TrialClient, read_document


class IntegrationRig:
    def __init__(self,directory,mode):
        self.directory,self.mode=Path(directory),mode
        self.now=100.;self.next_f710=100.
        self.x=self.speed=0.;self.stopped_since=self.now
        self.gate=GuiTrialGate(backend.ipc.BOOT,self.now-.01)
        self.client=TrialClient(self.directory,boot_id=backend.ipc.BOOT,clock=lambda:self.now)
        self.config={'wheel_perimeter_m':.647,'calibration_id':'test-calibration'}
        self.clicked=False;self.stop_sent=False;self.drop_at=None;self.events=[]
        self.states=[];self.inputs=[]

    def path(self,name):return self.directory/('svtrobo-ui-trial-'+name+'.json')

    def read_optional(self,name):
        try:return read_document(self.path(name))
        except FileNotFoundError:return None

    def pump_f710(self):
        if self.drop_at is None:self.client.heartbeat()
        state=self.read_optional('state')
        exclusive,velocity=self.gate.step(now=self.now,ready=True,generation=1,
            manual_armed=False,neutral=True,a=False,b=False,social_busy=False,resident_owner=None,
            request=self.read_optional('request'),heartbeat=self.read_optional('heartbeat'),state=state)
        actual_speed=math.floor(velocity[0]*60/.647+1e-9)*.647/60.
        if actual_speed==0 and self.speed!=0:self.stopped_since=self.now
        self.speed=actual_speed
        heading=self.gate.prepare_heading
        steering=dict(active=heading is not None,ready=heading is not None,
            heading=heading if heading is not None else 0.,max_error=0.,feedback_age=0.,
            received_monotonic_s=self.now,source_monotonic_s=self.now)
        record=self.gate.input_record(self.now,manual_armed=False,neutral=True,ready=True,
            sent_twist=velocity,steering_feedback=steering,arm_resident_owner=None)
        backend.ipc.write(self.path('input'),record)
        self.inputs.append(record)
        self.events.append(dict(t=self.now,x=self.x,velocity=list(velocity),
            reason=self.gate.reason,active=self.gate.active,waiting=self.gate.waiting,exclusive=exclusive))
        if state is not None:self.states.append(state)
        view=self.client.poll()
        if not self.clicked and view['can_execute']:
            self.client.execute_once();self.clicked=True
        if self.x>=.03:
            if self.mode=='stop' and not self.stop_sent:
                self.client.stop(own_only=True);self.stop_sent=True
            elif self.mode=='heartbeat_loss' and self.drop_at is None:
                self.drop_at=self.now

    def sleep(self,dt):
        target=self.now+dt
        if target>140.:raise AssertionError('Integration exceeded bounded simulated time')
        while self.next_f710<=target+1e-10:
            delta=max(0.,self.next_f710-self.now)
            self.x+=self.speed*delta;self.now=max(self.now,self.next_f710)
            self.pump_f710();self.next_f710+=.04
        self.x+=self.speed*max(0.,target-self.now);self.now=max(self.now,target)

    def odometry(self):
        return dict(boot_id=backend.ipc.BOOT,session_id='test-wheel-session',
            calibration_id='test-calibration',config=dict(self.config),valid=True,online=True,
            monotonic_s=self.now,sample_time_s=self.now,x_m=self.x,y_m=0.,yaw_rad=0.,
            path_m=self.x,vx_m_s=self.speed,vy_m_s=0.,wz_rad_s=0.,gap_count=0,
            feedback=dict(valid=True,steering_rad=[0.]*4,source_times_s=[self.now]*8,
                          fault_codes={'steering':[0]*4}))

    def monitor(self,*args,**kwargs):
        rig=self
        class PassiveMonitor:
            error=None
            def __init__(self):self.origin=rig.x
            def open(self):return self
            def close(self):pass
            def __enter__(self):return self.open()
            def __exit__(self,*unused):self.close()
            def poll(self):pass
            def health(self,stationary=False):
                if stationary and (rig.speed!=0 or rig.now-rig.stopped_since<.5-1e-9):
                    raise backend.BaseMonitorError('NOT_STATIONARY_FAKE')
                return self.snapshot()
            def reset_distance(self):self.health(stationary=True);self.origin=rig.x
            def snapshot(self):
                rpm=rig.speed*60/.647;travel=abs(rig.x-self.origin)
                return dict(hubs={'front':{'wheel_rpm_vendor_sign':[rpm,rpm]},
                    'rear':{'wheel_rpm_vendor_sign':[rpm,rpm]}},
                    observed_wheel_travel_m=travel,observed_wheel_travel_min_m=travel,
                    distance_estimate_m=travel)
        return PassiveMonitor()

    def install(self,stack):
        stack.enter_context(patch.object(backend.time,'monotonic',lambda:self.now))
        stack.enter_context(patch.object(backend.time,'sleep',self.sleep))
        stack.enter_context(patch.object(backend,'INPUT',self.path('input')))
        stack.enter_context(patch.object(backend.ipc,'GuiTrialEndpoint',
            lambda session_id:GuiTrialEndpoint(session_id,run_dir=self.directory,
                                               boot_id=backend.ipc.BOOT,clock=lambda:self.now)))
        stack.enter_context(patch.object(backend,'BaseMotionMonitor',self.monitor))
        stack.enter_context(patch.object(backend.coordinator,'BaseMotionMonitor',self.monitor))
        stack.enter_context(patch.object(backend.coordinator,'load_odometry_config',lambda:dict(self.config)))
        stack.enter_context(patch.object(backend.coordinator,'read_distance_odometry',self.odometry))
        stack.enter_context(patch.object(backend.coordinator,'STOPPED',False))
        stack.enter_context(patch.object(backend.coordinator,'RESIDENT',None))
        stack.enter_context(patch.object(backend,'fault_hold',side_effect=AssertionError('Unexpected fault latch')))
        # Guard every IPC helper access, while preserving real JSON serialization
        # and atomic rename for all four application protocol files.
        original_read,original_write=backend.ipc.read,backend.ipc.write
        def permitted(path):
            resolved=Path(path).resolve()
            if not resolved.is_relative_to(self.directory.resolve()):
                raise AssertionError('Non-temporary IPC path: '+str(path))
        def read(path):permitted(path);return original_read(path)
        def write(path,record):permitted(path);return original_write(path,record)
        stack.enter_context(patch.object(backend.ipc,'read',read))
        stack.enter_context(patch.object(backend.ipc,'write',write))
        self.sleep(0.)  # Actual gate produces the initial idle input document.


class GuiTrialIntegrationTests(unittest.TestCase):
    def run_scenario(self,mode):
        with tempfile.TemporaryDirectory() as directory,contextlib.ExitStack() as stack:
            rig=IntegrationRig(directory,mode);rig.install(stack)
            logs=Path(directory)/'logs';logs.mkdir()
            code=backend.execute_once(logs)
            result=json.loads((logs/'result.json').read_text())
            files={name:read_document(rig.path(name)) for name in ('request','heartbeat','input','state')}
            self.assertTrue(rig.clicked)
            self.assertTrue(result['stop_confirmed']);self.assertTrue(result['f710_terminal_ack'])
            self.assertEqual(rig.gate.waiting,False)
            self.assertEqual(files['state']['can_execute'],False)
            self.assertEqual(files['state']['stage'],'terminal')
            self.assertEqual(files['state']['request_id'],files['input']['request_id'])
            self.assertEqual(files['state']['session_id'],files['input']['session_id'])
            self.assertTrue(all(row['manual_armed'] is False for row in rig.inputs))
            self.assertTrue(all(event['velocity'][1:]==[0.,0.] for event in rig.events))
            self.assertLessEqual(max(event['velocity'][0] for event in rig.events),.05)
            self.assertEqual(rig.speed,0.)
            self.assertFalse(rig.client.poll()['can_execute'])
            return code,result,rig,files

    def test_actual_four_file_handshake_completes_twenty_cm_without_A(self):
        code,result,rig,files=self.run_scenario('complete')
        self.assertEqual(code,0);self.assertTrue(result['completed'])
        self.assertLessEqual(abs(rig.x-.20),.005)
        self.assertEqual(files['request']['action'],'execute_once')
        self.assertEqual(len(rig.client.submitted),1)
        self.assertTrue(any(event['reason']=='gui_execute_authorized' for event in rig.events))
        self.assertTrue(any(event['reason']=='terminal_stop_confirmed' for event in rig.events))

    def test_GUI_stop_is_selected_as_zero_on_next_25hz_gate_tick(self):
        code,result,rig,files=self.run_scenario('stop')
        self.assertEqual(code,1);self.assertFalse(result['completed'])
        stop=rig.client.submitted[-1]
        self.assertEqual(stop['action'],'stop')
        cancelled=[event for event in rig.events if event['reason']=='gui_stop']
        self.assertTrue(cancelled)
        self.assertLessEqual(cancelled[0]['t']-stop['monotonic_s'],.040001)
        self.assertEqual(cancelled[0]['velocity'],[0.,0.,0.])
        self.assertLess(rig.x,.20)

    def test_lost_GUI_heartbeat_selects_zero_without_waiting_for_backend(self):
        code,result,rig,files=self.run_scenario('heartbeat_loss')
        self.assertEqual(code,1);self.assertFalse(result['completed'])
        cancelled=[event for event in rig.events if event['reason']=='gui_heartbeat_stale_or_owner_changed']
        self.assertTrue(cancelled)
        age=cancelled[0]['t']-files['heartbeat']['monotonic_s']
        self.assertGreater(age,.5);self.assertLessEqual(age,.540001)
        self.assertEqual(cancelled[0]['velocity'],[0.,0.,0.])
        self.assertLess(rig.x,.20)


if __name__=='__main__':unittest.main()
