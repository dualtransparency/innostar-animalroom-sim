"""Offline native timeline/worker adapter tests; no physical transport.

The small compiler contract double is intentional: these tests exercise worker
leases and native output guards, not the separately tested proposal compiler.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import types
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import social_program_timeline as timeline
import social_limb_worker as worker
import motion_program as real_compiler
import twin_presets
import test_social_limb_worker as legacy_tests


def program_hash(program):
    value = {key: item for key, item in program.items() if key != 'plan_hash'}
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def sample_segment(program, index, elapsed):
    segment = program['segments'][index]
    duration = segment['duration_s']
    t = min(max(elapsed, 0.), duration)
    pulse = math.sin(math.pi*t/duration)**2 if 0 < t < duration else 0.
    velocity = math.pi/duration*math.sin(2*math.pi*t/duration) if 0 < t < duration else 0.
    selected = lambda cue, side: cue in (side, 'both')
    arms = {key: math.radians(segment['elbow_delta_deg'])*pulse
            for key, side in timeline.ELBOW_SIDES.items() if selected(segment['arm_cue'], side)}
    speeds = {key: math.radians(segment['elbow_delta_deg'])*velocity for key in arms}
    hands = {bus: [0., 0.]+[segment['finger_raw_delta']*pulse if selected(segment['hand_cue'], side) else 0.]*4
             for bus, side in timeline.HAND_SIDES.items()}
    return dict(arm_delta_rad=arms, arm_velocity_rad_s=speeds, hand_delta_raw=hands, done=elapsed >= duration)


def active_joints(program):
    return tuple(key for key, side in timeline.ELBOW_SIDES.items()
                 if any(s['arm_cue'] in (side, 'both') and s['elbow_delta_deg'] > 0 for s in program['segments']))


def make_program(baseline=None, cues=(('left', 'left'), ('right', 'right'))):
    baseline = baseline or {f'{b}:{m}': .01 for b in ('can0', 'can1') for m in range(1, 8)}
    segments = [dict(index=i, duration_s=4., arm_cue=a, elbow_delta_deg=20. if a != 'none' else 0.,
                     hand_cue=h, finger_raw_delta=-24. if h != 'none' else 0.) for i,(a,h) in enumerate(cues)]
    result = dict(reference=dict(native_arm_positions=dict(baseline),
                                 hands_raw={b: [254, 255, 254, 254, 254, 254] for b in ('can0', 'can1')}),
                  segments=segments, needs_arms=any(a != 'none' or h != 'none' for a,h in cues),
                  needs_hands=any(h != 'none' for _,h in cues))
    result['plan_hash'] = program_hash(result)
    return result


class Endpoint:
    def __init__(self):
        self.record = None

    def check_lease(self, _folder, _request):
        return copy.deepcopy(self.record)


def context_for(program):
    compiler = types.SimpleNamespace(validate_program=copy.deepcopy, program_hash=program_hash,
                                     sample_segment=sample_segment, active_joints=active_joints)
    with patch.dict(sys.modules, motion_program=compiler):
        return timeline.ProgramContext(program, 'gui-session', 'ticket', program['plan_hash'], endpoint=Endpoint())


def real_reference(baseline):
    return dict(boot_id=timeline.ipc.BOOT,
                odometry_identity=dict(boot_id=timeline.ipc.BOOT,session_id='odom-session',calibration_id='test-cal'),
                odometry_config=dict(wheel_perimeter_m=.663176,driver_chassis_radius_m=.277,
                                     wheel_xy_m=[[.1725,.1725],[.1725,-.1725],[-.1725,.1725],[-.1725,-.1725]],
                                     calibration_id='test-cal'),
                base_pose_xyyaw=[0.,0.,0.],native_arm_positions=dict(baseline),
                hands_raw={b:[254,255,254,254,254,254] for b in ('can0','can1')},
                model_joint_positions={},native_to_model={},mapping_sha256='a'*64,captured_monotonic_s=1000.)


def real_context(baseline, cues=(('left','left'),('right','right'))):
    steps = [dict(duration_s=4.,dx_m=0.,dy_m=0.,yaw_deg=0.,arm_cue=a,
                  elbow_delta_deg=20. if a!='none' else 0.,hand_cue=h,
                  finger_raw_delta=-24. if h!='none' else 0.) for a,h in cues]
    proposal = dict(schema_version=1,kind='motion_proposal',source=dict(type='preset',id='test',title='离线测试'),
                    motion=dict(type='semantic_steps',steps=steps))
    program = real_compiler.compile_proposal(proposal,real_reference(baseline))
    return timeline.ProgramContext(program,'gui-session','ticket',program['plan_hash'],endpoint=Endpoint())


def lease_record(context, *, phase='preparing', index=0, elapsed=0., stamp=1000.):
    return dict(boot_id=timeline.ipc.BOOT, session_id=context.session_id, ticket_id=context.ticket_id,
                plan_hash=context.plan_hash, request_id='offline-request', monotonic_s=stamp,
                **{'continue': True}, phase=phase, stationary=phase in ('preparing', 'finishing'),
                segment_index=index, segment_elapsed_s=elapsed)


class WorkerLeaseDriver:
    """Fake backend advances only after real worker readiness/return messages."""
    def __init__(self, context, clock, rows, trigger=None):
        self.context, self.clock, self.rows, self.trigger = context, clock, rows, trigger
        self.index, self.started = 0, None

    def lease(self, folder, request):
        ctx = self.context
        if ctx.segment_done and ctx.index == self.index:
            if ctx.complete:
                if self.trigger == 'program_postcomplete_failure':
                    raise RuntimeError('Injected lease loss before final cleanup')
                record = lease_record(ctx, phase='finishing', index=self.index, stamp=self.clock.value)
                ctx.endpoint.record = record
                return ctx.lease(folder, request)
            self.index += 1
            self.started = None
        if self.started is None and self.rows and self.rows[-1].get('segment_index') == self.index and self.rows[-1]['phase'] == 'ready':
            self.started = self.clock.value
        elapsed = 0. if self.started is None else self.clock.value-self.started
        phase = 'preparing' if self.started is None else 'running'
        if phase == 'running' and elapsed >= ctx.program['segments'][self.index]['duration_s']:
            phase = 'settling'
        if self.trigger == 'program_cancel' and phase == 'running' and elapsed > .8:
            raise RuntimeError('Injected GUI authorization cancellation')
        ctx.endpoint.record = lease_record(ctx, phase=phase, index=self.index, elapsed=elapsed, stamp=self.clock.value)
        return ctx.lease(folder, request)


class TimelineTests(unittest.TestCase):
    def setUp(self):
        self.context = context_for(make_program())
        self.clock = patch.object(timeline.ipc.time, 'monotonic', return_value=1000.)
        self.clock.start()
        self.addCleanup(self.clock.stop)

    def apply(self, **fields):
        record = lease_record(self.context)
        record.update(fields)
        self.context.endpoint.record = record
        return self.context.lease(Path('/unused-offline'), 'offline-request')

    def test_all_identities_freshness_and_continue_are_required(self):
        for key, value in [('boot_id','wrong'), ('session_id','wrong'), ('ticket_id','wrong'),
                           ('plan_hash','wrong'), ('request_id','wrong'), ('monotonic_s',999.), ('continue',False)]:
            with self.subTest(key=key), self.assertRaises(RuntimeError):
                self.apply(**{key:value})

    def test_preparation_is_baseline_and_does_not_complete(self):
        self.apply()
        point = self.context.point()
        self.assertFalse(point['done'])
        self.assertEqual(point['arm_delta_rad'], {'can0:4':0.})

    def test_segment_advance_requires_return_and_cannot_skip_or_replay(self):
        with self.assertRaises(RuntimeError):
            self.apply(segment_index=1)
        self.apply(phase='running', segment_elapsed_s=4.)
        self.assertFalse(self.context.update_settled(True, True, 1000.))
        self.assertTrue(self.context.update_settled(True, True, 1000.16))
        self.apply(segment_index=1)
        self.assertFalse(self.context.segment_done)
        with self.assertRaises(RuntimeError):
            self.apply(segment_index=0)

    def test_mid_motion_preparation_time_regression_and_early_finish_rejected(self):
        self.apply(phase='running', segment_elapsed_s=1.)
        for values in [dict(), dict(phase='running',segment_elapsed_s=.5), dict(phase='finishing'),
                       dict(phase='settling',segment_elapsed_s=1.)]:
            with self.subTest(values=values), self.assertRaises(RuntimeError):
                self.apply(**values)

    def test_return_requires_continuous_stability_and_has_timeout(self):
        ctx = self.context
        self.assertFalse(ctx.update_settled(True, True, 10.))
        self.assertFalse(ctx.update_settled(True, False, 10.1))
        self.assertFalse(ctx.update_settled(True, True, 10.2))
        self.assertTrue(ctx.update_settled(True, True, 10.36))
        with self.assertRaisesRegex(RuntimeError, 'drifted'):
            ctx.update_settled(True, False, 10.4)
        ctx.segment_done = False
        with self.assertRaisesRegex(RuntimeError, 'timed out'):
            ctx.update_settled(True, False, 12.1)

    def test_current_segment_inactive_guard_tightens_union_and_target_envelope(self):
        self.apply(phase='running', segment_elapsed_s=1.)
        baseline = self.context.program['reference']['native_arm_positions']
        states = {k:dict(position_rad=q,velocity_rad_s=0.) for k,q in baseline.items()}
        states['can1:4']['velocity_rad_s'] = .21
        with self.assertRaisesRegex(RuntimeError, 'Inactive'):
            self.context.check_inactive_arms(states, baseline)
        desired = dict(baseline)
        desired['can1:4'] += .01
        with self.assertRaisesRegex(RuntimeError, 'current native'):
            self.context.check_arm_targets(desired, baseline)
        with self.assertRaisesRegex(RuntimeError, 'hand target'):
            self.context.check_hand_targets('can1',[254,255,250,250,250,250],[254,255,254,254,254,254])

    def test_reference_mismatch_rejected_without_zero_correction(self):
        baseline = dict(self.context.program['reference']['native_arm_positions'])
        baseline['can1:5'] += math.radians(2.01)
        with self.assertRaisesRegex(RuntimeError, 'compiled preview'):
            self.context.check_arm_reference(baseline)
        hands = copy.deepcopy(self.context.program['reference']['hands_raw'])
        hands['can0'][2] -= 3
        with self.assertRaisesRegex(RuntimeError, 'compiled preview'):
            self.context.check_hand_reference(hands)

    def test_program_pose_exception_is_negative_disjoint_and_finite(self):
        baseline = dict(self.context.program['reference']['native_arm_positions'])
        center, radius = -.9317540245670255, math.radians(1)
        for value, valid in [(center,True),(center-radius,True),(center+radius,True),
                             (center-radius-1e-6,False),(center+radius+1e-6,False),
                             (-.6464,True),(-.80,True),(-.50,True),(-.49,False),
                             (-.81,False),(-.90,False),(.50,False),(math.nan,False)]:
            with self.subTest(value=value):
                baseline['can1:5'] = value
                self.assertEqual(timeline.baseline_region_valid(baseline), valid)
        baseline['can1:5'] = -.6464
        old_evidence = timeline.capture_evidence(baseline)
        self.assertTrue(old_evidence['alternate_interval_used'])
        self.assertEqual(old_evidence['alternate_interval_rad'], [-.80,-.50])
        baseline['can1:5'] = center
        evidence = timeline.capture_evidence(baseline)
        self.assertTrue(evidence['alternate_interval_used'])
        self.assertEqual(evidence['alternate_interval_rad'], [center-radius,center+radius])
        self.assertEqual(evidence['observed_center_rad'], center)
        self.assertNotEqual(evidence['observation'], old_evidence['observation'])
        for key, value in [('can1:4',2.443462),('can1:1',.2001),('can1:6',.3501),('can0:3',.5001),('can0:5',1.05)]:
            with self.subTest(key=key):
                invalid = dict(baseline, **{key:value})
                self.assertFalse(timeline.baseline_region_valid(invalid))
        baseline['can1:5'] = .01
        self.assertFalse(timeline.capture_evidence(baseline)['alternate_interval_used'])

    def test_elbow_historical_window_is_warning_but_native_start_still_required(self):
        baseline = dict(self.context.program['reference']['native_arm_positions'])
        baseline['can1:4'] = math.radians(15.8)
        self.assertTrue(timeline.baseline_region_valid(baseline))
        warning = timeline.baseline_region_warnings(baseline)
        self.assertEqual(len(warning), 1)
        self.assertIn('右臂 J4', warning[0])
        self.assertEqual(timeline.capture_evidence(baseline)['start_pose_warnings'], warning)
        baseline['can1:4'] = timeline.ELBOW_NATIVE_LIMITS[1]
        self.assertTrue(timeline.baseline_region_valid(baseline))
        for key, value in [('can1:4', -.20), ('can1:4', 2.443462),
                           ('can0:4', -.20), ('can0:1', .2001)]:
            with self.subTest(key=key, value=value):
                self.assertFalse(timeline.baseline_region_valid(dict(baseline, **{key:value})))
        self.assertTrue(timeline.baseline_region_valid(dict(baseline, **{'can0:4': -math.radians(.99)})))
        self.assertTrue(timeline.baseline_region_valid(dict(baseline, **{'can1:4': -.001})))
        self.assertTrue(timeline.baseline_region_valid(dict(baseline, **{'can0:4': -.1})))

    def test_actual_motion_endpoint_interoperates_and_cancellation_revokes_lease(self):
        ctx = self.context
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            ctx.endpoint = timeline.ipc.MotionPlanEndpoint(ctx.session_id,ctx.ticket_id,ctx.plan_hash,
                                                          run_dir=folder,clock=lambda:1000.)
            record = dict(schema_version=1,kind='gui_motion_plan_input_v1',boot_id=timeline.ipc.BOOT,
                          monotonic_s=1000.,session_id=ctx.session_id,request_id='offline-request',
                          ticket_id=ctx.ticket_id,plan_hash=ctx.plan_hash,active=True,awaiting_terminal=True,
                          execution_enabled=True,neutral=True,ready=True,manual_armed=False,arm_resident_owner=None)
            timeline.ipc.write(ctx.endpoint.INPUT,record)
            lease=lease_record(ctx)
            lease.update(schema_version=1,kind='motion_program_lease_v1')
            timeline.ipc.write(folder/'lease.json',lease)
            self.assertEqual(ctx.lease(folder,'offline-request')['phase'],'preparing')
            record['active']=record['execution_enabled']=False
            timeline.ipc.write(ctx.endpoint.INPUT,record)
            with self.assertRaisesRegex(RuntimeError,'cancelled'):
                ctx.lease(folder,'offline-request')


class ProgramWorkerTests(unittest.TestCase):
    def setUp(self):
        self.harness = legacy_tests.SocialLimbWorkerTests()
        self.harness.setUp()
        self.addCleanup(self.harness.doCleanups)

    def context(self, cues=(('left','left'),('right','right')), baseline=None):
        return context_for(make_program(baseline or self.harness.baseline, cues))

    def test_multi_segment_arm_enable_once_return_each_segment_and_final_cleanup(self):
        ctx = self.context()
        result, wire, rows, *_ = self.harness.run_arms(program_context=ctx)
        self.assertTrue(result['completed'], result)
        self.assertIsNone(result['error'])
        self.assertTrue(result['disabled_confirmed'])
        self.assertEqual(sum(code == 0xfc for _,_,code in wire.specials), 14)
        self.assertEqual(sum(code == 0xfd for _,_,code in wire.specials), 14)
        self.assertEqual({r['segment_index'] for r in rows if r.get('segment_done')}, {0,1})
        for row in rows:
            if 'targets_rad' in row:
                inactive = 'can1:4' if row['segment_index'] == 0 else 'can0:4'
                self.assertEqual(row['targets_rad'][inactive], self.harness.baseline[inactive])
        self.assertEqual(result['plan_hash'], ctx.plan_hash)

    def test_hands_only_holds_all_arms_without_empty_max_or_elbow_motion(self):
        ctx = self.context((('none','both'),))
        result, wire, *_ = self.harness.run_arms(program_context=ctx)
        self.assertTrue(result['completed'], result)
        self.assertEqual(result['elbows'], {})
        self.assertTrue(all(q == self.harness.baseline for _,q,_ in wire.commands))
        self.assertEqual(sum(code == 0xfc for _,_,code in wire.specials),14)

    def test_program_right_forearm_capture_holds_current_value_and_records_evidence(self):
        for captured in (-.6464, -.9317540245670255):
            with self.subTest(captured=captured):
                baseline = dict(self.harness.baseline, **{'can1:4':.19131,'can1:5':captured})
                context = real_context(baseline)
                result, wire, *_ = self.harness.run_arms(
                    baseline=baseline, program_context=context, real_preflight=True)
                self.assertTrue(result['completed'], result)
                self.assertTrue(result['capture_evidence']['alternate_interval_used'])
                self.assertTrue(wire.commands)
                self.assertTrue(all(q['can1:5'] == captured for _,q,_ in wire.commands))
                direction_result, direction_wire, *_ = self.harness.run_arms(
                    baseline=baseline, real_preflight=True)
                self.assertTrue(direction_result['completed'], direction_result)
                self.assertEqual(direction_result['capture_evidence'], result['capture_evidence'])
                self.assertTrue(all(q['can1:5'] == captured for _, q, _ in direction_wire.commands))

    def test_cancel_program_arm_stops_and_restores_watchdogs(self):
        result, wire, *_ = self.harness.run_arms(program_context=self.context(), trigger='program_cancel')
        self.assertFalse(result['completed'])
        self.assertTrue(result['disabled_confirmed'], result)
        self.assertEqual(len(result['restored_watchdogs']), 14)

    def test_multi_segment_hands_return_and_freeze_once(self):
        result, wire, rows, *_ = self.harness.run_hands(program_context=self.context())
        self.assertTrue(result['completed'], result)
        self.assertIsNone(result['error'])
        self.assertTrue(result['freeze']['confirmed'])
        self.assertEqual(wire.freeze_calls, 1)
        self.assertEqual({r['segment_index'] for r in rows if r.get('segment_done')}, {0,1})
        for bus in worker.hand.HANDS:
            self.assertEqual(min(q[2] for _,b,q in wire.writes if b == bus),230)

    def test_gui_cancel_during_hand_motion_freezes_fresh_position(self):
        result, wire, *_ = self.harness.run_hands(program_context=self.context(),trigger='program_cancel')
        self.assertFalse(result['completed'])
        self.assertIn('authorization cancellation',result['error'])
        self.assertTrue(result['freeze']['confirmed'],result)
        self.assertEqual(wire.freeze_calls,1)

    def test_real_compiler_two_segments_drive_native_arm_worker(self):
        ctx = real_context(self.harness.baseline)
        result, wire, rows, *_ = self.harness.run_arms(program_context=ctx)
        self.assertTrue(result['completed'],result)
        self.assertTrue(result['disabled_confirmed'])
        self.assertEqual(sum(code == 0xfc for _,_,code in wire.specials),14)
        self.assertEqual({r['segment_index'] for r in rows if r.get('segment_done')},{0,1})

    def test_real_compiler_two_segments_drive_native_hand_worker(self):
        result, wire, *_ = self.harness.run_hands(program_context=real_context(self.harness.baseline))
        self.assertTrue(result['completed'],result)
        self.assertTrue(result['freeze']['confirmed'])
        for bus in worker.hand.HANDS:
            self.assertEqual(min(q[2] for _,b,q in wire.writes if b == bus),230)

    def test_real_compiler_hands_only_keeps_all_fourteen_at_baseline(self):
        ctx = real_context(self.harness.baseline,(('none','both'),))
        result, wire, *_ = self.harness.run_arms(program_context=ctx)
        self.assertTrue(result['completed'],result)
        self.assertTrue(all(q == self.harness.baseline for _,q,_ in wire.commands))

    def test_all_real_presets_compile_and_sample_native_signs(self):
        self.assertGreaterEqual(len(twin_presets.PRESETS),14)
        for preset in twin_presets.PRESETS:
            proposal = dict(schema_version=1,kind='motion_proposal',source=dict(type='preset',id=preset['id'],title=preset['title']),
                            motion=dict(type='semantic_steps',steps=preset['plan']['steps']))
            program = real_compiler.compile_proposal(proposal,real_reference(self.harness.baseline))
            ctx = timeline.ProgramContext(program,'gui-session','ticket',program['plan_hash'],endpoint=Endpoint())
            for index, segment in enumerate(program['segments']):
                point = real_compiler.sample_segment(ctx.program,index,segment['duration_s']/2)
                self.assertTrue(all(0 <= q <= math.radians(25.) for q in point['arm_delta_rad'].values()))
                self.assertTrue(all(raw[:2] == [0.,0.] and all(-32. <= q <= 0 for q in raw[2:])
                                    for raw in point['hand_delta_raw'].values()))
                self.assertTrue(real_compiler.sample_segment(ctx.program,index,segment['duration_s'])['done'])

    def test_real_compiler_rejects_tampered_amplitude_even_if_rehashed(self):
        program = real_context(self.harness.baseline).program
        program['segments'][0]['elbow_delta_deg'] = 30.
        program['plan_hash'] = real_compiler.program_hash(program)
        with self.assertRaisesRegex(ValueError,'qualified native envelope'):
            timeline.ProgramContext(program,'gui-session','ticket',program['plan_hash'],endpoint=Endpoint())

    def test_lease_loss_after_last_return_still_reports_aborted_with_cleanup(self):
        for part in ('arms','hands'):
            with self.subTest(part=part):
                runner = self.harness.run_arms if part == 'arms' else self.harness.run_hands
                result, _, rows, *_ = runner(program_context=real_context(self.harness.baseline),
                                            trigger='program_postcomplete_failure')
                self.assertFalse(result['completed'])
                self.assertIn('lease loss',result['error'])
                self.assertEqual(rows[-1]['phase'],'aborted')
                self.assertTrue(result['disabled_confirmed'] if part == 'arms' else result['freeze']['confirmed'])

    def test_hand_running_zero_barrier_accepts_ready_only_at_zero_on_each_segment(self):
        result,_,rows,*_ = self.harness.run_hands(program_context=real_context(self.harness.baseline),
                                                trigger='program_arms_ready_at_zero')
        self.assertTrue(result['completed'],result)
        self.assertEqual({r['segment_index'] for r in rows if r.get('segment_done')},{0,1})

    def test_hand_cannot_advance_against_ready_arm_or_previous_segment_feedback(self):
        for trigger in ('program_arms_stays_ready','program_arm_old_segment'):
            with self.subTest(trigger=trigger):
                result,_,_,*_ = self.harness.run_hands(program_context=real_context(self.harness.baseline),trigger=trigger)
                self.assertFalse(result['completed'])
                self.assertIn('identity/phase unavailable',result['error'])
                self.assertTrue(result['freeze']['confirmed'])


if __name__ == '__main__':
    unittest.main()
