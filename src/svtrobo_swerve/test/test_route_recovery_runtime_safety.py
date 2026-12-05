"""Fast runtime boundaries with fake ownership, sensors and Codex subprocess seam.

No real threads, model calls, devices, services or IPC files are used.
"""
from contextlib import ExitStack
import copy
from pathlib import Path
import socket
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import codex_recovery_selector as selector
import motion_plan_service as service
import route_recovery_runtime as runtime
from motion_segment_control import SegmentController, SegmentControlError
from social_base_monitor import BaseMonitorError
from test_motion_segment_control import reference, segment, odom


class Clock:
    def __init__(self):self.value = 100.
    def now(self):return self.value
    def sleep(self, seconds):self.value += seconds


class Monitor:
    def __init__(self):
        self.calls = [];self.error = None;self.stationary = True;self.fresh = True
    def poll(self):self.calls.append('poll')
    def health(self, stationary=False):
        self.calls.append(('health', stationary))
        if not self.fresh:raise BaseMonitorError('STALE_FEEDBACK')
        if stationary and not self.stationary:raise BaseMonitorError('NOT_STATIONARY')
        return dict(confirmed=stationary)
    def set_stationary_pause(self, value):self.calls.append(('renew', value))


class FakeRuntime(runtime.LocalRecoveryExecution):
    def __init__(self):
        self.program = {'reference': {}}
        self.monitor = Monitor()
        self.upper_recovery = None;self.upper_degraded = False
        self.local_branch = None;self.local_status = {}
        self.request_id = 'offline-request';self.index = 2;self.local_step_id = 1
        self.folder = Path('/offline-never-written')
        self.result = {};self.publications = [];self.state_calls = 0;self.state_hook = None
    def check(self):return dict(sent_twist=[0., 0., 0.])
    def states(self, required=False):
        self.state_calls += 1
        if self.state_hook:self.state_hook(self)
        return {}
    def publish(self, stage, **kwargs):self.publications.append(dict(stage=stage, **kwargs))


class ImmediateThread:
    def __init__(self, target, daemon):self.target = target
    def start(self):self.target()
    def is_alive(self):return False


class DeferredThread(ImmediateThread):
    """Keep three supervisor ticks alive before delivering the fake answer."""
    def start(self):self.polls = 0
    def is_alive(self):
        self.polls += 1
        if self.polls <= 3:return True
        if self.polls == 4:self.target()
        return False


def candidate(key='old-rear', direction='rear'):
    dx, dy = (-.15, 0.) if direction == 'rear' else (0., .15)
    return dict(id=key, executable=True, direction=direction, dx_m=dx, dy_m=dy,
        distance_m=.15, speed_limit_m_s=.05, observed_range_m=1.2, required_range_m=.55,
        evidence='bounded_sparse_range_reactive', reason='retreat_from_original_approach')


def ranges(now, *, source=None):
    return dict(schema_version=1, kind='distance', boot_id='boot', online=True,
        direction_mapping_verified=True, monotonic_ns=int(now*1e9), sensors={
            d:dict(valid=True,status_code=0,distance_m=1.,monotonic_ns=int((now if source is None else source)*1e9))
            for d in ('front','right','rear','left')})


class RuntimeSafetyTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock();self.runtime = FakeRuntime()
        self.patches = ExitStack();self.addCleanup(self.patches.close)
        self.patches.enter_context(patch.object(runtime.time, 'monotonic', self.clock.now))
        self.patches.enter_context(patch.object(runtime.time, 'sleep', self.clock.sleep))
        self.patches.enter_context(patch.object(socket, 'socket', side_effect=AssertionError('No hardware')))
        self.patches.enter_context(patch.object(service.ipc, 'write', side_effect=AssertionError('No IPC writes')))

    def test_second_worker_check_starting_upper_recovery_overrides_precomputed_movement(self):
        def state_hook(owner):
            if owner.state_calls == 2:owner.upper_recovery = dict(started=self.clock.now())
        self.runtime.state_hook = state_hook
        self.runtime.states(required=True)  # local_move's first check allowed this command
        self.runtime.local_tick('local_recovery_moving', velocity=[-.05,0.,0.])
        self.assertEqual(self.runtime.state_calls, 2)
        self.assertEqual(self.runtime.publications[-1]['velocity'], [0.,0.,0.])

    def test_stopped_proof_completed_does_not_unnecessarily_block_qualified_base(self):
        self.runtime.upper_recovery = {'started':99.};self.runtime.upper_degraded = True
        self.runtime.local_tick('local_recovery_moving', velocity=[-.05,0.,0.])
        self.assertEqual(self.runtime.publications[-1]['velocity'], [-.05,0.,0.])

    def test_each_stationary_tick_requires_independent_confirmation_before_renewal(self):
        for _ in range(3):self.runtime.local_tick('local_recovery_held', stationary=True)
        calls = self.runtime.monitor.calls
        renewals = [i for i, value in enumerate(calls) if value == ('renew',True)]
        self.assertEqual(len(renewals), 3)
        self.assertTrue(all(calls[i-1] == ('health',True) for i in renewals))
        self.runtime.monitor.stationary = False
        before = len(self.runtime.publications)
        with self.assertRaisesRegex(BaseMonitorError, 'NOT_STATIONARY'):
            self.runtime.local_tick('local_recovery_held', stationary=True)
        self.assertEqual(calls.count(('renew',True)), 3)
        self.assertEqual(len(self.runtime.publications), before)

    def test_zero_command_alone_never_grants_stationary_allowance(self):
        self.runtime.local_tick('local_recovery_stopping', velocity=[0.,0.,0.])
        self.assertNotIn(('renew',True), self.runtime.monitor.calls)

    def select(self, *, use_codex=False, decision=None, metadata=None, fresh=None, thread=ImmediateThread):
        self.runtime.local_model_attempted=False  # Each fixture call is a distinct incident.
        plan = dict(candidates=[candidate(), candidate('old-left','left')])
        self.runtime.local_observation = Mock(side_effect=lambda: (odom(self.clock.now()),{},
            dict(rear=1.2,left=1.2),dict(rear=int(self.clock.now()*1e9)),self.clock.now()))
        self.runtime.local_plan = Mock(return_value=dict(candidates=fresh if fresh is not None else
            [candidate('fresh-rear'), candidate('fresh-left','left')]))
        with patch.object(runtime,'load_settings',return_value=dict(use_codex=use_codex)), \
             patch.object(runtime.threading,'Thread',thread), \
             patch.object(selector,'request_selection',return_value=(
                 decision or dict(candidate_id='hold',reason='synthetic timeout'),
                 metadata or dict(accepted=False,outcome='timeout'))) as model:
            result = self.runtime.local_select(plan,[.5,0.],['front'])
            return result,model

    def test_refreshed_id_is_used_only_for_the_same_direction_geometry_and_speed(self):
        selected,model = self.select()
        self.assertEqual(selected['id'],'fresh-rear');model.assert_not_called()
        self.runtime.local_observation.assert_called_once()
        self.runtime.local_plan.assert_called_once()
        for key,value in [('direction','left'),('dx_m',-.2),('dy_m',.01),
                          ('speed_limit_m_s',.06),('executable',False)]:
            with self.subTest(key=key):
                fresh=candidate('new');fresh[key]=value
                selected,_=self.select(fresh=[fresh])
                self.assertIsNone(selected)

    def test_rejected_codex_reply_uses_fresh_local_fallback_not_model_candidate(self):
        selected,_=self.select(use_codex=True,
            decision=dict(candidate_id='old-left',reason='untrusted'),metadata=dict(accepted=False))
        self.assertEqual(selected['id'],'fresh-rear')
        self.assertEqual(self.runtime.local_status['selection']['provider'],'local')
        self.assertIn('fallback',self.runtime.local_status['selection']['reason'])

    def test_accepted_codex_candidate_or_hold_obeys_current_legal_choices(self):
        selected,_=self.select(use_codex=True,
            decision=dict(candidate_id='old-left',reason='left measured clear'),metadata=dict(accepted=True))
        self.assertEqual(selected['id'],'fresh-left')
        self.assertEqual(self.runtime.local_status['selection']['provider'],'codex')
        for key in ('hold','forged-candidate'):
            selected,_=self.select(use_codex=True,
                decision=dict(candidate_id=key,reason='test'),metadata=dict(accepted=True))
            self.assertIsNone(selected)

    def test_codex_receives_rich_numeric_evidence_and_waiting_keeps_zero_output(self):
        selected,model=self.select(use_codex=True,thread=DeferredThread)
        self.assertEqual(selected['id'],'fresh-rear')
        submitted=model.call_args.args[0]
        compact=selector.validate_request(submitted,self.clock.now(),initial=True)
        evidence=compact['candidates'][0]['evidence']
        self.assertEqual(evidence['direction'],'rear')
        self.assertEqual(evidence['dx_m'],-.15);self.assertEqual(evidence['dy_m'],0.)
        self.assertEqual(evidence['observed_range_m'],1.2);self.assertEqual(evidence['required_range_m'],.55)
        self.assertEqual(evidence['original_goal_xy'],[.5,0.]);self.assertEqual(evidence['previous_steps'],1)
        self.assertFalse(evidence['space_verified_clear'])
        waits=[p for p in self.runtime.publications if p['stage']=='local_recovery_planning']
        self.assertEqual(len(waits),3)
        self.assertTrue(all(not any(p['velocity'] or []) for p in waits))
        self.assertEqual(self.runtime.monitor.calls.count(('renew',True)),3)
        self.assertGreaterEqual(self.runtime.local_observation.call_count,4)

    def test_model_is_queried_once_per_incident_not_once_per_short_step(self):
        self.select(use_codex=True)
        with patch.object(runtime,'load_settings',return_value=dict(use_codex=True)), \
             patch.object(selector,'request_selection',side_effect=AssertionError('Repeated model request')):
            selected=self.runtime.local_select(dict(candidates=[candidate()]),[.5,0.],['front'])
        self.assertEqual(selected['id'],'fresh-rear')

    def configure_real_validator(self):
        self.patches.enter_context(patch.object(runtime.ipc,'BOOT','boot'))
        self.runtime.local_validator=SegmentController(segment(),reference(),'boot')
        self.runtime.local_validator.anchor(odom(self.clock.now()),self.clock.now())
        self.runtime.coord=SimpleNamespace(read_distance_odometry=lambda: odom(self.clock.now()))
        self.patches.enter_context(patch.object(service,'read_optional',side_effect=lambda path:
            ranges(self.clock.now()) if path=='/run/svtrobo-telemetry/distance.json' else
            self.fail('Unexpected read-only path')))

    def test_held_sampling_refreshes_validator_and_zero_allowance_without_hardware(self):
        self.configure_real_validator()
        for _ in range(600):
            _,_,readings,stamps,now=self.runtime.local_observation()
            self.assertEqual(len(readings),4);self.assertEqual(len(stamps),4)
            self.assertEqual(self.runtime.local_validator.last_now,now)
            self.runtime.local_tick('local_recovery_held',stationary=True)
        self.assertEqual(self.runtime.monitor.calls.count(('renew',True)),600)
        self.assertTrue(all(not any(p['velocity'] or []) for p in self.runtime.publications))

    def test_held_stale_odometry_or_identity_change_is_rejected(self):
        self.configure_real_validator()
        for mutation in ('stale','identity','gap'):
            with self.subTest(mutation=mutation):
                self.runtime.local_validator=SegmentController(segment(),reference(),'boot')
                self.runtime.local_validator.anchor(odom(self.clock.now()),self.clock.now())
                reading=odom(self.clock.now())
                if mutation=='stale':reading['sample_time_s']-=.16
                elif mutation=='identity':reading['session_id']='other'
                else:reading['gap_count']=1
                self.runtime.coord.read_distance_odometry=lambda:reading
                with self.assertRaises(SegmentControlError):self.runtime.local_observation()

    def test_held_stale_range_never_becomes_clear_candidate_evidence(self):
        self.configure_real_validator()
        with patch.object(service,'read_optional',return_value=ranges(self.clock.now(),source=self.clock.now()-.51)):
            _,_,readings,stamps,_=self.runtime.local_observation()
        self.assertEqual(readings,{});self.assertEqual(stamps,{})


if __name__=='__main__':unittest.main()
