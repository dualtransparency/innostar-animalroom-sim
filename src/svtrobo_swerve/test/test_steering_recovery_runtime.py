"""Fake-clock steering/route ownership regression. No devices or real processes."""
import copy
from contextlib import ExitStack
import io
import math
from pathlib import Path
import socket
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_plan_service as service
import route_recovery_runtime as runtime
import social_motion_coordinator as coordinator
from motion_segment_control import SegmentController, SegmentControlError
from steering_preparation import PreparationExhausted
from test_motion_segment_control import reference, segment, odom
from test_route_recovery_runtime_safety import Clock, FakeRuntime
import test_f710_local_recovery as gate_fixture


class Monitor:
    def __init__(self, owner, pulses):
        self.owner,self.pulses=owner,pulses
        self.error=None;self.roll_until=self.quiet_until=0.
        self.travel=0.;self.resets=0;self.forced_moving=False
    def poll(self):pass
    def command(self, headings):
        if headings is not None and self.owner.headings is None and self.pulses:
            self.pulses-=1;self.roll_until=self.owner.clock.now()+.08
            self.quiet_until=self.owner.clock.now()+.60
            self.travel+=.001284
    def health(self, stationary=False):
        if self.error:raise runtime.BaseMonitorError(self.error)
        if stationary and (self.owner.clock.now()<self.quiet_until or self.forced_moving):
            raise runtime.BaseMonitorError('NOT_STATIONARY_582')
        rpm=1.7 if self.owner.clock.now()<self.roll_until else 0.
        return dict(hubs=dict(front=dict(wheel_rpm_vendor_sign=[0.,0.]),
                              rear=dict(wheel_rpm_vendor_sign=[0.,rpm])),
                    observed_wheel_travel_m=self.travel,fault=None)
    def reset_distance(self):
        self.health(stationary=True);self.resets+=1;self.travel=0.
    def set_stationary_pause(self, value):pass


class Owner(FakeRuntime):
    def __init__(self, clock, pulses=1):
        super().__init__()
        self.clock=clock;self.headings=None;self.monitor=Monitor(self,pulses)
        self.index=0;self.local_step_id=1;self.local_actual_m=0.
        self.local_attempted_m=0.;self.local_active_s=0.;self.local_incident_started=clock.now()
        self.cancel=False;self.workers={};self.preparation_log=io.StringIO()
        self.program=dict(source=dict(type='waypoints'),reference=reference(),segments=[segment()])
        self.coord=SimpleNamespace(validate_preparation_wheels=coordinator.validate_preparation_wheels,
                                   read_distance_odometry=lambda:odom(clock.now()))
        self.local_planner=Mock()
        self.local_branch=dict(id=1,origin_segment_index=0,phase='preparing',monotonic_s=clock.now(),
            segment=dict(dx_m=0.,dy_m=.15,distance_m=.15,speed_limit_m_s=.05))
    def check(self):
        if self.cancel:raise RuntimeError('F710 cancelled')
        return dict(sent_twist=[0.,0.,0.])
    def local_observation(self):return odom(self.clock.now()),{},dict(left=1.),{},self.clock.now()
    def publish(self,stage,**kwargs):
        heads=kwargs.get('headings')
        self.monitor.command(heads)
        self.headings=heads
        self.publications.append(dict(stage=stage,**copy.deepcopy(kwargs),
            branch=copy.deepcopy(self.local_branch),status=copy.deepcopy(self.local_status)))


class SteeringRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.stack=ExitStack();self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(runtime.time,'monotonic',self.clock.now))
        self.stack.enter_context(patch.object(runtime.time,'sleep',self.clock.sleep))
        self.stack.enter_context(patch.object(service,'matching_steering',return_value=True))
        self.stack.enter_context(patch.object(socket,'socket',side_effect=AssertionError('No hardware')))
        self.stack.enter_context(patch.object(service.ipc,'write',side_effect=AssertionError('No IPC')))
    def controller(self):return SegmentController(segment(delta=(0.,.15,0.)),reference(),'boot')

    def test_real_17rpm_pulse_withdraws_then_resumes_same_local_target_without_reset(self):
        owner=Owner(self.clock)
        heads=owner.local_align(self.controller())
        self.assertEqual(heads,[math.pi/2]*4)
        pending=[p for p in owner.publications if p['stage']=='local_recovery_steering_settling']
        self.assertTrue(pending)
        self.assertTrue(all(p['headings'] is None and not any(p.get('velocity') or []) for p in pending))
        self.assertEqual(owner.monitor.resets,0)
        self.assertAlmostEqual(owner.monitor.travel,.001284)
        self.assertEqual(owner.local_status['steering_preparation']['retries'],1)
        self.assertEqual(owner.result['warnings'][0]['max_prepare_rpm'],1.7)
        self.assertIn('odometry',owner.preparation_log.getvalue())

    def test_ordinary_route_preparation_also_recovers_and_resets_only_once(self):
        owner=Owner(self.clock)
        controller=self.controller();controller.anchor(odom(self.clock.now()),self.clock.now())
        service.PlanExecution.prepare_steering(owner,controller)
        self.assertEqual(owner.monitor.resets,1)
        self.assertAlmostEqual(owner.monitor.travel,.001284)
        settling=[p for p in owner.publications if p['stage']=='steering_settling']
        self.assertTrue(settling);self.assertTrue(all(p['headings'] is None for p in settling))

    def test_repeated_roll_cancels_only_after_stop_and_real_gate_accepts_every_frame(self):
        owner=Owner(self.clock,pulses=3)
        with self.assertRaises(PreparationExhausted):owner.local_align(self.controller())
        owner.local_preparation_cancelled(dict(id='candidate'),dict(target_pose_xyyaw=[.3,0.,0.]),0.,'retry_limit')
        self.assertEqual(owner.local_branch['phase'],'cancelled')
        self.assertTrue(owner.local_status['stop_confirmed'])
        self.assertEqual(owner.monitor.resets,0)
        self.assertAlmostEqual(owner.monitor.travel,3*.001284)
        self.assertFalse(owner.result['local_recovery_steps'][0]['completed'])
        gate=gate_fixture.LocalRecoveryTests();gate.setUp();gate.start()
        for row in owner.publications:
            gate.tick(row['branch'],steering_prepare_headings=row.get('headings'),
                base_velocity=row.get('velocity') or [0.,0.,0.],
                frame_changes=dict(local_recovery_status=row['status']))
            self.assertTrue(gate.gate.active,(gate.gate.reason,row['stage']))

    def test_cancel_fault_and_cumulative_travel_are_not_softened(self):
        for failure in ('cancel','hardware','travel'):
            owner=Owner(self.clock,pulses=0)
            if failure=='cancel':owner.cancel=True
            elif failure=='hardware':owner.monitor.error='HUB_FAULT_582'
            else:owner.monitor.travel=.015001
            with self.assertRaises(RuntimeError):owner.local_align(self.controller())
            self.assertFalse(owner.publications)

    def test_cancelled_tick_cannot_refresh_old_true_proof_after_wheel_motion(self):
        owner=Owner(self.clock,pulses=0)
        owner.local_branch['phase']='cancelled'
        owner.local_status.update(stop_confirmed=True,cancelled_step_id=1)
        owner.monitor.forced_moving=True
        with self.assertRaisesRegex(runtime.BaseMonitorError,'NOT_STATIONARY'):
            owner.local_tick('local_recovery_held',stationary=True)
        self.assertFalse(owner.publications)
        self.assertFalse(owner.local_status['stop_confirmed'])

    def test_public_publish_cannot_bypass_cancelled_proof_via_upper_recovery(self):
        owner=Owner(self.clock,pulses=0)
        owner.local_branch['phase']='cancelled'
        owner.local_status.update(stop_confirmed=True,cancelled_step_id=1)
        owner.monitor.forced_moving=True;owner.server=SimpleNamespace(emit=Mock())
        with self.assertRaisesRegex(runtime.BaseMonitorError,'NOT_STATIONARY'):
            service.PlanExecution.publish(owner,'limbs_degrading')
        owner.server.emit.assert_not_called()
        self.assertFalse(owner.local_status['stop_confirmed'])

    def test_child_endpoint_only_failure_records_failed_step_after_stop(self):
        owner=Owner(self.clock,pulses=0);owner.local_step_id=0
        owner.local_align=Mock()
        controller=Mock()
        controller.expected_steering_headings.return_value=[0.]*4
        controller.update.side_effect=SegmentControlError('stopped_outside_target_tolerance')
        speed=dict(brake_required_directions=[],unknown_travel_directions=[],speed_limit_m_s=.05)
        with patch.object(runtime,'controller_for_program',return_value=controller), \
                patch.object(runtime,'route_speed_limit',return_value=speed), \
                patch.object(service,'actual_steering'):
            owner.local_move(dict(id='candidate',dx_m=0.,dy_m=.15),segment(),io.StringIO())
        self.assertEqual(owner.local_branch['phase'],'finished')
        self.assertFalse(owner.result['local_recovery_steps'][0]['completed'])
        self.assertEqual(owner.local_planner.record_step.call_args.kwargs['failure_reason'],
                         'stopped_outside_target_tolerance')
        self.assertTrue(all(not any(p.get('velocity') or []) for p in owner.publications))


if __name__=='__main__':unittest.main()
