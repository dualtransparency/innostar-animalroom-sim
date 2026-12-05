"""Pure proof checks and actual supervisor loop with simulated workers/transport."""
from contextlib import ExitStack
import copy
import json
import math
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
sys.path.insert(0,str(ROOT/'src/svtrobo_swerve/teleop/f710'))
import motion_plan_service as service
import motion_upper_recovery as recovery
import upper_body_telemetry as telemetry
from test_motion_plan_service_execution import Rig,FakeWorker
from f710_motion_plan import MotionPlanGate


def native_states(baseline,now,*,status=1):
    return {k:dict(position_rad=v,velocity_rad_s=0.,reported_torque_Nm=0.,
                   mos_temperature_C=25.,rotor_temperature_C=25.,status_nibble=status,time=now)
            for k,v in baseline.items()}


def upper_snapshot(now,baseline,targets):
    result=dict(schema_version=1,kind='upper_body',boot_id=service.ipc.BOOT,online=True,
        timestamp_source='host_receive',physical_mapping=dict(recovery.SIDES),monotonic_ns=int(now*1e9),
        arms={},hands={})
    for bus,side in recovery.SIDES.items():
        result['arms'][side]={str(joint):dict(native_states(baseline,now,status=0)[f'{bus}:{joint}'],
            valid=True,bus=bus,monotonic_ns=int(now*1e9)) for joint in range(1,8)}
        result['hands'][side]=dict(valid=True,bus=bus,can_id=recovery.HAND_IDS[bus],fields={
            name:dict(values=list(values),monotonic_ns=int(now*1e9)) for name,values in
            [('position_raw',targets[bus]),('temperature_raw',[25]*6),('fault_raw',[0]*6)]})
    return result


class RecoveryRig(Rig):
    def __init__(self,folder,scenario='speed'):
        super().__init__(folder,'skip_range_three_missing',steps=[(.12,0.,0.,'left','left'),
                                                                (0.,.08,0.,'right','right')])
        self.scenario=scenario
        self.server.prepared['upper_body_failure_policy']=service.UPPER_BODY_FAILURE_POLICY if scenario!='no_policy' else 'stop_all'
        self.recovery_started=self.resumed_at=None
        self.hand_targets={b:[int(v) for v in vals] for b,vals in self.program['reference']['hands_raw'].items()}

    def popen(self,command,**_kwargs):
        args={command[i]:command[i+1] for i in range(len(command)-1) if command[i].startswith('--') and command[i]!='--execute'}
        worker=RecoveryWorker(self,args['--part'],Path(args['--folder']))
        self.processes.append(worker);return worker

    def emit(self,phase='aborted',**fields):
        if fields.get('stage')=='limbs_degrading' and self.recovery_started is None:
            self.recovery_started=self.clock.value
        if fields.get('stage')=='base_only_continuing' and any(fields.get('base_velocity',[])) and self.resumed_at is None:
            self.resumed_at=self.clock.value
        return super().emit(phase,**fields)

    def advance(self,dt):
        super().advance(dt)
        if self.scenario=='cancel_recovery' and self.recovery_started is not None and self.clock.value-self.recovery_started>.1:
            self.input_enabled=False;self.cancel_stamp=self.clock.value;self.publish_input()

    def upper(self):
        if self.scenario=='missing_upper':return {}
        now=self.clock.value
        values=upper_snapshot(now,self.program['reference']['native_arm_positions'],self.hand_targets)
        if self.scenario=='upper_hardware_fault':values['arms']['left']['1']['status_nibble']=8
        if self.scenario=='post_resume_stale' and self.resumed_at is not None:values['monotonic_ns']=int((now-2)*1e9)
        if self.scenario=='passive_movement' and self.resumed_at is not None:
            values['arms']['left']['1']['velocity_rad_s']=.12
            values['arms']['left']['1']['position_rad']+=math.radians(1)
        if (self.scenario in ('settling_torque','sustained_torque','torque_and_fault')
                and self.recovery_started is not None
                and (self.scenario!='settling_torque' or now-self.recovery_started<1.)):
            values['arms']['left']['4']['reported_torque_Nm']=.72
            if self.scenario=='torque_and_fault':values['arms']['right']['7']['status_nibble']=8
        if self.scenario=='post_resume_torque' and self.resumed_at is not None:
            values['arms']['left']['4']['reported_torque_Nm']=.61
        if self.scenario=='nonfinite_torque':values['arms']['left']['4']['reported_torque_Nm']=float('nan')
        return values


class RecoveryWorker(FakeWorker):
    def __init__(self,rig,part,folder):
        super().__init__(rig,part,folder)
        self.injected=False
        if part=='arms':
            before=service.ipc.read(folder/'arms_before.json')
            before['baseline_rad']=dict(rig.program['reference']['native_arm_positions'])
            service.ipc.write(folder/'arms_before.json',before)

    def finish(self,completed,error=None):
        if error=='Terminated':error='Operator/process stop'
        super().finish(completed,error)
        result=service.ipc.read(self.folder/f'{self.part}_result.json')
        if self.part=='hands':
            result['freeze'].update(targets=self.rig.hand_targets,
                confirmed=self.rig.scenario!='no_freeze')
        if self.part=='arms' and self.injected:
            result['error']='Torque: can0:1' if self.rig.scenario=='torque' else 'Speed: can0:1'
            baseline=self.rig.program['reference']['native_arm_positions']
            desired=dict(baseline)
            desired.update({k:baseline[k]+v for k,v in self.context.point()['arm_delta_rad'].items()})
            result['abort_feedback']=native_states(desired,self.rig.clock.value)
            result['abort_feedback']['can0:1']['velocity_rad_s']=-.8 if self.rig.scenario=='gross_speed' else -.25
            if self.rig.scenario=='other_drift':result['abort_feedback']['can0:2']['position_rad']+=math.radians(3)
            if self.rig.scenario=='other_speed':result['abort_feedback']['can0:2']['velocity_rad_s']=.3
            if self.rig.scenario=='wrong_result':result['request_id']='wrong-execution'
        service.ipc.write(self.folder/f'{self.part}_result.json',result)
        service.ipc.write(self.folder/f'{self.part}_state.json',service.ipc.stamped(
            phase='finished' if completed else 'aborted',result=result,**self.context.metadata()))

    def poll(self):
        if self.returncode is not None:return self.returncode
        if (self.part=='arms' and not self.injected and self.rig.motion_started is not None
                and self.rig.clock.value-self.rig.motion_started>.4):
            self.injected=True;self.rig.failure_stamp=self.rig.clock.value
            self.finish(False,'Speed: can0:1');return self.returncode
        code=super().poll()
        if code is None and self.part=='arms':
            state=service.ipc.read(self.folder/'arms_state.json')
            baseline=self.rig.program['reference']['native_arm_positions']
            targets=dict(baseline)
            targets.update({k:baseline[k]+v for k,v in self.context.point()['arm_delta_rad'].items()})
            state.update(targets_rad=targets,states=native_states(targets,self.rig.clock.value))
            service.ipc.write(self.folder/'arms_state.json',state)
        return code


class UpperRecoveryTests(unittest.TestCase):
    def run_case(self,scenario='speed'):
        with tempfile.TemporaryDirectory(prefix='upper-recovery-no-hardware-') as name,ExitStack() as patches:
            rig=RecoveryRig(Path(name),scenario)
            patches.enter_context(patch.object(service.time,'monotonic',rig.clock.now))
            patches.enter_context(patch.object(service.time,'sleep',rig.clock.sleep))
            patches.enter_context(patch.object(service,'BaseMotionMonitor',rig.monitor))
            patches.enter_context(patch.object(service,'driver_configuration',return_value='offline-driver'))
            patches.enter_context(patch.object(service,'open',rig.query_open,create=True))
            patches.enter_context(patch.object(service.fcntl,'flock',rig.query_flock))
            patches.enter_context(patch.object(telemetry.control_session,'RUN',rig.folder))
            patches.enter_context(patch.object(telemetry.control_session,'INPUT',rig.folder/'ordinary-input.json'))
            patches.enter_context(patch.object(service.subprocess,'Popen',rig.popen))
            patches.enter_context(patch.object(socket,'socket',side_effect=AssertionError('No hardware')))
            patches.enter_context(patch.object(service,'validate_start',return_value=copy.deepcopy(rig.program['reference'])))
            real_read,real_write=service.read_optional,service.ipc.write
            def read(path):
                if str(path)=='/run/svtrobo-telemetry/upper_body.json':return rig.upper()
                if str(path)=='/run/svtrobo-telemetry/distance.json':
                    return dict(schema_version=1,kind='distance',boot_id=service.ipc.BOOT,online=True,
                        monotonic_ns=int(rig.clock.value*1e9),direction_mapping_verified=True,
                        sensors={name:dict(valid=True,status_code=0,distance_m=2.,monotonic_ns=int(rig.clock.value*1e9))
                                 for name in ('front','right','rear','left')})
                self.assertTrue(Path(path).resolve().is_relative_to(rig.folder))
                return real_read(path)
            def write(path,value):
                self.assertTrue(Path(path).resolve().is_relative_to(rig.folder))
                return real_write(path,value)
            patches.enter_context(patch.object(service,'read_optional',read))
            patches.enter_context(patch.object(service.ipc,'write',write))
            execution=service.PlanExecution(rig.server,rig.program,rig.accepted)
            result=execution.run()
            for owner in rig.fault_owners:owner.close()
            return result,rig

    def test_isolated_speed_pauses_confirms_then_finishes_same_base_targets_without_new_workers(self):
        result,rig=self.run_case()
        self.assertTrue(result['completed'],result)
        self.assertTrue(result['base_completed']);self.assertTrue(result['upper_body_skipped'])
        self.assertFalse(result['upper_body_completed']);self.assertIsNone(result['error'])
        self.assertTrue(result['stop_confirmed']);self.assertEqual(len(rig.processes),2)
        self.assertEqual(len(result['segments']),2)
        self.assertAlmostEqual(rig.pose[0],.12,delta=.005)
        self.assertAlmostEqual(rig.pose[1],.08,delta=.005)
        waits=[e for e in rig.events if e['stage']=='limbs_degrading']
        self.assertTrue(waits);self.assertGreater(rig.resumed_at-waits[0]['time'],.5)
        self.assertTrue(all(e['base_velocity']==[0.,0.,0.] for e in waits))
        self.assertTrue(all(e['phase']=='running' for e in waits))
        self.assertEqual([r['index'] for r in result['segments']],[0,1])
        self.assertTrue(all(not w.context.index for w in rig.processes),'No new arm segment after recovery')
        self.assertEqual(rig.released[0],'/tmp/svtrobo-upper-query.lock')
        self.assertTrue(all(p in rig.released[1:] for p in ('/tmp/svtrobo-arm-microtrial.lock','/tmp/svtrobo-hand-flex.lock')))
        # Replay every real supervisor publication through the existing F710
        # decoder: recovery must not regress phase, skip a segment or alter caps.
        gate=MotionPlanGate(service.ipc.BOOT,999.)
        gate.active=gate.waiting=True
        gate.session_id,gate.request_id=rig.endpoint.session_id,rig.request_id
        gate.ticket_id,gate.plan_hash=rig.endpoint.ticket_id,rig.endpoint.plan_hash
        gate.ui_owner_id='offline-ui';gate.started=1000.;gate.generation=1
        gate.segment_kinds,gate.rotation_limit,gate.segment_speed_limits=gate._program_limits({'program':rig.program})
        for event in rig.events:
            now=event['time']
            state=dict(event,schema_version=1,kind='gui_motion_plan_v1',boot_id=service.ipc.BOOT,
                session_id=gate.session_id,request_id=gate.request_id,ticket_id=gate.ticket_id,
                plan_hash=gate.plan_hash,monotonic_s=now)
            heartbeat=dict(schema_version=1,kind='gui_motion_plan_heartbeat_v1',boot_id=service.ipc.BOOT,
                ui_owner_id=gate.ui_owner_id,monotonic_s=now)
            owned,command=gate.step(now=now,ready=True,generation=1,manual_armed=False,neutral=True,
                state=state,heartbeat=heartbeat)
            self.assertTrue(owned);self.assertTrue(gate.active,gate.reason)
            self.assertEqual(command,event.get('base_velocity',[0.,0.,0.]))

    def test_passive_small_movement_keeps_original_running_hold_envelope(self):
        result,_=self.run_case('passive_movement')
        self.assertTrue(result['completed'],result)

    def test_initial_torque_transient_waits_in_place_then_resumes_unchanged_route(self):
        result,rig=self.run_case('settling_torque')
        self.assertTrue(result['completed'],result)
        self.assertGreaterEqual(rig.resumed_at-rig.recovery_started,1.5)
        self.assertTrue(all(not any(e['base_velocity']) for e in rig.events
                            if rig.recovery_started<=e['time']<rig.resumed_at))
        proof=result['upper_body_recovery_proof']
        self.assertTrue(any(e['arms']['can0:4'].get('reported_torque_Nm')==.72 for e in proof['samples']))
        self.assertEqual(proof['last_outcome'],'ready')
        self.assertLessEqual(len(proof['samples']),24)
        self.assertAlmostEqual(rig.pose[0],.12,delta=.005)
        self.assertAlmostEqual(rig.pose[1],.08,delta=.005)

    def test_sustained_torque_cannot_extend_deadline_and_evidence_is_bounded(self):
        result,rig=self.run_case('sustained_torque')
        self.assertIn('confirmation timed out',result['error'])
        self.assertIsNone(rig.resumed_at)
        self.assertLess(rig.clock.value-rig.failure_stamp,10.)
        proof=result['upper_body_recovery_proof']
        self.assertGreater(proof['observations'],24)
        self.assertLessEqual(len(proof['samples']),24)
        self.assertTrue(all(e['arms']['can0:4']['reported_torque_Nm']==.72 for e in proof['samples']))
        self.assertTrue(all(not any(e['base_velocity']) for e in rig.events if e['time']>=rig.failure_stamp))

    def test_hardware_fault_beyond_settling_joint_fails_and_saves_exact_sample(self):
        result,rig=self.run_case('torque_and_fault')
        self.assertIn('arm not disabled/healthy can1:7',result['error'])
        self.assertIsNone(rig.resumed_at)
        proof=result['upper_body_recovery_proof']
        self.assertEqual(proof['last_outcome'],'failed')
        last=proof['samples'][-1]
        self.assertEqual(last['arms']['can0:4']['reported_torque_Nm'],.72)
        self.assertEqual(last['arms']['can1:7']['status_nibble'],8)
        self.assertGreater(last['arms']['can1:7']['monotonic_ns']/1e9,last['released_monotonic_s'])

    def test_torque_after_resuming_still_stops(self):
        result,rig=self.run_case('post_resume_torque')
        self.assertFalse(result['completed']);self.assertFalse(result['base_completed'])
        self.assertIsNotNone(rig.resumed_at)
        self.assertIn('disabled arm torque can0:4',result['error'])
        self.assertTrue(result['stop_confirmed'])

    def test_invalid_numeric_evidence_still_serializes_without_weakening_proof(self):
        result,rig=self.run_case('nonfinite_torque')
        self.assertIn('confirmation timed out',result['error'])
        self.assertIsNone(rig.resumed_at)
        proof=result['upper_body_recovery_proof']
        self.assertEqual(proof['samples'][-1]['arms']['can0:4']['reported_torque_Nm'],'nan')
        json.dumps(result,allow_nan=False)

    def test_nonisolated_or_unknown_failures_never_resume(self):
        for scenario in ('no_policy','torque','gross_speed','other_drift','other_speed',
                         'wrong_result','no_freeze','upper_hardware_fault'):
            with self.subTest(scenario=scenario):
                result,rig=self.run_case(scenario)
                self.assertFalse(result['completed']);self.assertFalse(result['base_completed'])
                self.assertIsNone(rig.resumed_at)
                self.assertTrue(all(not any(e['base_velocity']) for e in rig.events if e['time']>=rig.failure_stamp))

    def test_missing_new_upper_samples_has_bounded_zero_motion_timeout(self):
        result,rig=self.run_case('missing_upper')
        self.assertIn('confirmation timed out',result['error'])
        self.assertIsNone(rig.resumed_at)
        self.assertLess(rig.clock.value-rig.failure_stamp,10.)

    def test_cancel_during_recovery_does_not_resume_or_create_new_ticket(self):
        result,rig=self.run_case('cancel_recovery')
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'])
        self.assertIsNone(rig.resumed_at)
        self.assertTrue(all(not any(e['base_velocity']) for e in rig.events if e['time']>=rig.cancel_stamp))

    def test_lost_upper_feedback_after_resume_stops_original_task(self):
        result,rig=self.run_case('post_resume_stale')
        self.assertFalse(result['completed']);self.assertFalse(result['base_completed'])
        self.assertIsNotNone(rig.resumed_at)
        self.assertIn('publication stale',result['error'])
        self.assertEqual(len(rig.processes),2)

    def test_stop_proof_needs_new_samples_then_half_second_and_rejects_later_drift(self):
        baseline={k:0. for k in recovery.ARM_KEYS};targets={b:[240]*6 for b in recovery.SIDES}
        proof=recovery.UpperStoppedProof(service.ipc.BOOT,100.,targets)
        with self.assertRaises(recovery.UpperProofPending):proof.observe(upper_snapshot(100.,baseline,targets),100.,wheels_stopped=True)
        self.assertFalse(proof.observe(upper_snapshot(100.1,baseline,targets),100.1,wheels_stopped=True))
        for stamp in (100.2,100.3,100.4,100.5):
            self.assertFalse(proof.observe(upper_snapshot(stamp,baseline,targets),stamp,wheels_stopped=True))
        self.assertTrue(proof.observe(upper_snapshot(100.61,baseline,targets),100.61,wheels_stopped=True))
        changed=upper_snapshot(100.7,baseline,targets);changed['arms']['left']['1']['position_rad']=.1
        with self.assertRaisesRegex(RuntimeError,'outside stopped envelope'):proof.observe(changed,100.7,wheels_stopped=False)


if __name__=='__main__':unittest.main()
