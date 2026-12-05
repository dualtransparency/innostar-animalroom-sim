"""Steering contact roll and delayed stop feedback with real monitor math.

All CAN frames are synthetic and ingested in memory. No sockets, services,
hardware IPC, real sleeps or model calls are available to these tests.
"""
from contextlib import ExitStack
import math
from pathlib import Path
import socket
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import motion_plan_service as service
import route_recovery_runtime as runtime
import social_base_monitor as base
from social_motion_coordinator import validate_preparation_wheels
from test_route_recovery_runtime_safety import Clock,FakeRuntime
from test_motion_segment_control import odom


class SyntheticMonitor(base.BaseMotionMonitor):
    """Actual .3 RPM/.5 s monitor, fed by synthetic kernel-stamped CAN frames."""
    def __init__(self,clock):
        self.test_clock=clock
        super().__init__(clock=clock.now,wall_clock_ns=lambda:round((1_700_000_000+clock.now())*1e9),
                         max_speed_m_s=.08,distance_limit_m=.23)
        self.profile=lambda _t:0
        self.begun=clock.now();self.last_poll=None
        self.fault_at=None;self.stale_at=None
        self.healthy_stationary=[];self.waiting_stationary=[];self.proven_renewals=[]
        # Establish a genuinely continuous stopped interval before the test.
        for _ in range(31):self.poll();clock.sleep(.02)
        self.begun=clock.now()

    def poll(self,*_args,**_kwargs):
        now=self.test_clock.now();elapsed=now-self.begun
        if self.last_poll is not None and now<=self.last_poll:return
        self.last_poll=now
        if self.fault_at is not None and elapsed>=self.fault_at:
            self._fail('SYNTHETIC_WHEEL_FAULT');return
        if self.stale_at is not None and elapsed>=self.stale_at:return
        for node in base.NODES:
            raw=self.profile(elapsed) if node==0x582 else 0
            values=((0x606C,3,struct.pack('<hh',raw,raw)),
                    (0x6077,3,struct.pack('<hh',0,0)),(0x603F,0,struct.pack('<I',0)))
            for index,sub,payload in values:
                frame=base.FRAME.pack(node,8,bytes([0x43,index&255,index>>8,sub])+payload)
                stamp=self.wall_clock_ns()
                ancillary=[(socket.SOL_SOCKET,base.SO_TIMESTAMPNS,
                            base.STAMP.pack(stamp//1_000_000_000,stamp%1_000_000_000))]
                self.ingest(frame,ancillary)

    def health(self,stationary=False):
        try:result=super().health(stationary=stationary)
        except base.BaseMonitorError as exc:
            if stationary:self.waiting_stationary.append((self.test_clock.now(),str(exc)))
            raise
        if stationary:self.healthy_stationary.append(self.test_clock.now())
        return result

    def set_stationary_pause(self,value):
        super().set_stationary_pause(value)
        if value and self.stationary_pause_since is not None:
            self.proven_renewals.append(self.test_clock.now())


class SettlingTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.owner=FakeRuntime();self.owner.monitor=SyntheticMonitor(self.clock)
        self.monitor=self.owner.monitor
        self.owner.elapsed=3.5
        self.owner.local_observation=lambda:(odom(self.clock.now()),{}, {},{},self.clock.now())
        self.preparation_checks=[]
        def validate(snapshot):
            self.preparation_checks.append(self.clock.now())
            return validate_preparation_wheels(snapshot)
        self.owner.coord=SimpleNamespace(validate_preparation_wheels=validate)
        self.controller=SimpleNamespace(expected_steering_headings=lambda:[math.pi/2]*4)
        self.stack=ExitStack();self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(runtime.time,'monotonic',self.clock.now))
        self.stack.enter_context(patch.object(runtime.time,'sleep',self.clock.sleep))
        self.stack.enter_context(patch.object(service,'matching_steering',return_value=True))
        self.stack.enter_context(patch.object(socket,'socket',side_effect=AssertionError('No hardware')))
        self.stack.enter_context(patch.object(service.ipc,'write',side_effect=AssertionError('No IPC writes')))

    def elapsed(self):return self.clock.now()-self.monitor.begun

    def assert_zero(self):
        self.assertTrue(self.owner.publications)
        self.assertTrue(all(not any(p.get('velocity') or []) for p in self.owner.publications))
        self.assertEqual(self.owner.elapsed,3.5,'Limb trajectory clock must remain frozen')

    def test_transient_rear_roll_during_alignment_waits_for_original_half_second(self):
        self.monitor.profile=lambda t:4 if .10<=t<.40 else 0  # 0.4 RPM, below 1 RPM preparation cap
        self.owner.local_align(self.controller)
        self.assertGreaterEqual(self.elapsed(),1.18)  # stop evidence after .4+.5, then release
        self.assertLess(self.elapsed(),2.)
        self.assertTrue(self.monitor.waiting_stationary)
        self.assertTrue(all(t-self.monitor.begun>=.89 for t in self.monitor.proven_renewals))
        self.assertGreater(len(self.preparation_checks),20)
        self.monitor.health(stationary=True)
        self.assertLess(self.monitor.snapshot()['observed_wheel_travel_m'],.015)
        self.assert_zero()

    def test_never_continuously_stopped_times_out_under_original_alignment_budget(self):
        # Tiny periodic rolls reset the .5 s interval without exceeding 15 mm.
        self.monitor.profile=lambda t:4 if t%.4<.04 else 0
        with self.assertRaisesRegex(RuntimeError,'[Ss]teering preparation timed out|steering_preparation_timeout'):
            self.owner.local_align(self.controller)
        self.assertGreaterEqual(self.elapsed(),11.9);self.assertLess(self.elapsed(),12.2)
        self.assertIsNone(self.monitor.error)
        self.assertLess(self.monitor.snapshot()['observed_wheel_travel_m'],.015)
        self.assert_zero()

    def test_hardware_fault_and_stale_feedback_are_not_swallowed_as_settling(self):
        for kind in ('fault','stale'):
            with self.subTest(kind=kind):
                self.monitor.error=None;self.monitor.fault_at=self.monitor.stale_at=None
                self.clock=Clock();self.owner.monitor=SyntheticMonitor(self.clock);self.monitor=self.owner.monitor
                self.stack.enter_context(patch.object(runtime.time,'monotonic',self.clock.now))
                self.stack.enter_context(patch.object(runtime.time,'sleep',self.clock.sleep))
                if kind=='fault':self.monitor.fault_at=.12
                else:self.monitor.stale_at=.12
                with self.assertRaisesRegex(base.BaseMonitorError,'SYNTHETIC_WHEEL_FAULT|STALE_FEEDBACK'):
                    self.owner.local_align(self.controller)
                self.assertLess(self.elapsed(),.6)
                self.assert_zero()

    def test_17rpm_passive_pulse_withdraws_heading_then_recovers_after_real_stop(self):
        self.monitor.profile=lambda t:17 if .10<=t<.16 else 0
        self.owner.local_align(self.controller)
        pending=[p for p in self.owner.publications if p['stage']=='local_recovery_steering_settling']
        self.assertTrue(pending)
        self.assertTrue(all(p.get('headings') is None for p in pending))
        self.assertGreaterEqual(self.elapsed(),.95)
        self.assertLess(self.elapsed(),2.)
        self.assertEqual(self.owner.result['warnings'][0]['max_prepare_rpm'],1.7)
        self.monitor.health(stationary=True)
        self.assertLess(self.monitor.snapshot()['observed_wheel_travel_m'],.015)
        self.assert_zero()

    def test_persistent_rolling_still_fails_real_cumulative_travel_boundary(self):
        self.monitor.profile=lambda t:11 if t>=.10 else 0
        with self.assertRaisesRegex(RuntimeError,'Preparation wheel travel exceeds 0.015m'):
            self.owner.local_align(self.controller)
        self.assertGreater(self.elapsed(),.3)
        self.assertLess(self.elapsed(),2.)
        self.assert_zero()

    def test_reached_before_can_stopped_interval_waits_zero_then_confirms(self):
        self.monitor.profile=lambda t:4 if t<.10 else 0
        self.owner.local_tick('local_recovery_moving',velocity=[0.,0.,0.],
                              tracking=dict(reached=True),stationary=True)
        self.assertGreaterEqual(self.elapsed(),.59);self.assertLess(self.elapsed(),1.)
        self.assertTrue(self.monitor.proven_renewals)
        self.assertTrue(all(t-self.monitor.begun>=.59 for t in self.monitor.proven_renewals))
        self.monitor.health(stationary=True)
        self.assert_zero()

    def test_release_interval_disturbance_rechecks_stopped_before_return(self):
        self.monitor.profile=lambda t:4 if .30<=t<.36 else 0
        self.owner.local_align(self.controller)
        self.assertGreaterEqual(self.elapsed(),.85)
        self.monitor.health(stationary=True)
        self.assert_zero()

    def test_reached_never_settles_has_bounded_two_second_zero_wait(self):
        self.monitor.profile=lambda _t:4
        with self.assertRaisesRegex(base.BaseMonitorError,'NOT_STATIONARY_582'):
            self.owner.local_tick('local_recovery_moving',velocity=[0.,0.,0.],stationary=True)
        self.assertGreaterEqual(self.elapsed(),2.);self.assertLess(self.elapsed(),2.2)
        self.assertFalse(self.monitor.proven_renewals)
        self.assert_zero()

    def test_operator_cancel_during_wait_preempts_recovery(self):
        self.monitor.profile=lambda _t:4
        def check():
            if self.elapsed()>=.30:raise RuntimeError('Operator B cancel')
            return dict(sent_twist=[0.,0.,0.])
        self.owner.check=check
        with self.assertRaisesRegex(RuntimeError,'Operator B cancel'):
            self.owner.local_tick('local_recovery_moving',velocity=[0.,0.,0.],stationary=True)
        self.assertGreaterEqual(self.elapsed(),.30);self.assertLess(self.elapsed(),.34)
        self.assertFalse(self.monitor.proven_renewals)
        self.assert_zero()

    def test_other_unlatched_monitor_error_is_not_treated_as_a_stop_wait(self):
        real_health=self.monitor.health
        def health(stationary=False):
            if stationary:raise base.BaseMonitorError('MISSING_FEEDBACK_582_606c')
            return real_health()
        with patch.object(self.monitor,'health',side_effect=health):
            with self.assertRaisesRegex(base.BaseMonitorError,'MISSING_FEEDBACK'):
                self.owner.local_tick('local_recovery_moving',velocity=[0.,0.,0.],stationary=True)
        self.assertLess(self.elapsed(),.03)
        self.assertFalse(self.monitor.proven_renewals)


if __name__=='__main__':unittest.main()
