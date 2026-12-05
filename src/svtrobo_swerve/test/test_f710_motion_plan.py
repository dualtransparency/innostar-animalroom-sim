"""Pure ticket authorization and mocked sole-publisher arbitration."""
import json
import math
from pathlib import Path
import sys
import unittest
import uuid

HERE = Path(__file__).resolve().parents[1]/'teleop/f710'
sys.path.insert(0, str(HERE))
from f710_motion_plan import MotionPlanGate, KIND, HEARTBEAT_KIND, TOTAL_TIMEOUT
from f710_gui_trial import GuiTrialGate
from f710_safety import ArmingGate
import test_f710_social as support
import test_f710_gui_trial as old


def prepared(ticket, *, kinds=('translate', 'rotate', 'hold'), radius=.0875, **changes):
    result = dict(ticket_id=ticket, plan_hash='a'*64, ui_owner_id='window', eligible=True,
        blockers=[], expires_monotonic_s=610., program=dict(segments=[dict(index=i,base_type=kind)
        for i,kind in enumerate(kinds)], reference=dict(odometry_config=dict(driver_chassis_radius_m=radius))))
    result.update(changes)
    return result


def state(t, ticket, **changes):
    result = dict(schema_version=1, kind=KIND, boot_id='boot', session_id='session', monotonic_s=t,
        request_id=None, phase='aborted', stage='ready', can_execute=True, stop_confirmed=True,
        prepared=prepared(ticket), base_velocity=[0.,0.,0.], active_segment_index=None, active_segment_kind=None)
    result.update(changes)
    return result


def click(t, ticket, **changes):
    result = dict(schema_version=1, kind=KIND, boot_id='boot', session_id='session',
        request_id=str(uuid.uuid4()), ui_owner_id='window', monotonic_s=t, action='execute',
        ticket_id=ticket, plan_hash='a'*64, preview_checked=True)
    result.update(changes)
    return result


def heartbeat(t, **changes):
    result=dict(schema_version=1, kind=HEARTBEAT_KIND, boot_id='boot', ui_owner_id='window',monotonic_s=t)
    result.update(changes)
    return result


class PlanGateTests(unittest.TestCase):
    def setUp(self):
        self.ticket=str(uuid.uuid4());self.request=click(10.,self.ticket)
        self.gate=MotionPlanGate('boot',9.)

    def step(self,t=10.,**changes):
        args=dict(now=t,ready=True,generation=1,manual_armed=False,neutral=True,
                  request=self.request,heartbeat=heartbeat(t),state=state(t,self.ticket))
        args.update(changes);return self.gate.step(**args)

    def lease(self,t,**changes):
        args=dict(request_id=self.request['request_id'],ticket_id=self.ticket,plan_hash='a'*64,
            can_execute=False,stop_confirmed=False,phase='preparing',stage='preparing',
            active_segment_index=0,active_segment_kind='translate')
        args.update(changes);return state(t,self.ticket,**args)

    def start(self):
        self.assertEqual(self.step(),(True,[0.,0.,0.]))
        self.assertEqual(self.step(10.04,state=self.lease(10.04)),(True,[0.,0.,0.]))
        self.assertTrue(self.gate.active)

    def finish(self,t=10.12):
        self.step(t,state=self.lease(t,phase='finished',stop_confirmed=True))
        self.assertFalse(self.gate.busy)

    def test_prepare_and_preview_do_not_authorize(self):
        self.assertFalse(self.step(request=click(10.,self.ticket,action='prepare'))[0])
        self.assertFalse(self.gate.active)
        self.assertFalse(self.step(10.04,request=click(10.04,self.ticket,preview_checked=False))[0])
        self.assertFalse(self.gate.active)

    def test_extended_routes_still_have_a_finite_segment_budget(self):
        artifact=prepared(self.ticket,kinds=('translate',)*256)
        self.assertEqual(len(self.gate._program_limits(artifact)[0]),256)
        self.assertIsNone(self.gate._program_limits(prepared(self.ticket,kinds=('translate',)*257)))

    def test_one_ticket_and_next_ticket_same_session(self):
        self.start();self.finish()
        self.assertFalse(self.step(10.16,request=click(10.16,self.ticket))[0])
        self.ticket=str(uuid.uuid4());self.request=click(10.2,self.ticket)
        self.step(10.18,request=None)
        self.assertIsNone(self.gate.request_id)
        self.assertEqual(self.gate.ticket_id,self.ticket)
        self.assertEqual(self.step(10.2),(True,[0.,0.,0.]))
        self.assertTrue(self.gate.active)

    def test_admission_binding_and_fault_checks(self):
        modifications=[dict(preview_checked=1),dict(ticket_id=str(uuid.uuid4())),dict(plan_hash='b'*64),
                       dict(ui_owner_id='other'),dict(session_id='other'),dict(kind='wrong'),
                       dict(boot_id='other'),dict(monotonic_s=9.),dict(monotonic_s=10.1)]
        for change in modifications:
            with self.subTest(change=change):
                self.setUp();self.request.update(change)
                self.assertFalse(self.step()[0]);self.assertFalse(self.gate.active)
        for change in (dict(stage='idle'),dict(request_id='old'),dict(stop_confirmed=1),
                       dict(fault=True),dict(result={'recovery_required':True})):
            with self.subTest(state=change):
                self.setUp();self.assertFalse(self.step(state=state(10.,self.ticket,**change))[0])

    def test_prepared_eligible_expiry_owner_program_and_radius_are_required(self):
        for change in (dict(eligible=False),dict(expires_monotonic_s=10.),dict(blockers=['not ready']),
                       dict(plan_hash='bad'),dict(ui_owner_id='other'),dict(fault_latched=True),
                       dict(program=None),dict(radius=0.),dict(radius=math.inf),dict(kinds=())):
            with self.subTest(change=change):
                self.setUp();p=prepared(self.ticket,**change)
                self.assertFalse(self.step(state=state(10.,self.ticket,prepared=p))[0])

    def test_manual_other_owners_and_heartbeat_reject_and_consume_click(self):
        for change in (dict(ready=False),dict(neutral=False),dict(a=True),dict(b=True),
                       dict(manual_armed=True),dict(trial_busy=True),dict(social_busy=True),
                       dict(resident_owner='owner'),dict(heartbeat=None)):
            with self.subTest(change=change):
                self.setUp();self.assertFalse(self.step(**change)[0])
                self.assertFalse(self.step(10.04)[0])

    def test_complete_ordered_multisegment_sequence(self):
        self.start()
        self.assertEqual(self.step(10.08,state=self.lease(10.08,phase='running',base_velocity=[.03,.03,0.])),
                         (True,[.03,.03,0.]))
        headings=[-math.pi/4,math.pi/4,math.pi/4,-math.pi/4]
        self.step(10.12,state=self.lease(10.12,active_segment_index=1,active_segment_kind='rotate',
                                      steering_prepare_headings=headings))
        self.assertTrue(self.gate.active);self.assertEqual(self.gate.prepare_headings,headings)
        self.assertEqual(self.step(10.16,state=self.lease(10.16,phase='running',active_segment_index=1,
                          active_segment_kind='rotate',base_velocity=[0.,0.,-.5])),(True,[0.,0.,-.5]))
        self.step(10.2,state=self.lease(10.2,active_segment_index=2,active_segment_kind='hold'))
        self.assertTrue(self.gate.active)
        self.step(10.24,state=self.lease(10.24,phase='running',active_segment_index=2,active_segment_kind='hold'))
        self.assertTrue(self.gate.active)
        self.finish(10.28)

    def test_segment_index_type_kind_and_phase_regressions_cancel(self):
        for changes in (dict(active_segment_index=True),dict(active_segment_index=-1),dict(active_segment_index=2),
                        dict(active_segment_kind='rotate'),dict(phase='running'),dict(active_segment_index=None)):
            with self.subTest(first=changes):
                self.setUp();self.step();self.step(10.04,state=self.lease(10.04,**changes))
                self.assertFalse(self.gate.active)
        self.setUp();self.start();self.step(10.08,state=self.lease(10.08,phase='running'))
        self.step(10.12,state=self.lease(10.12));self.assertFalse(self.gate.active)

    def test_mixed_overlimit_nan_and_wrong_group_velocity_cancel(self):
        for values in ([.04,.04,0.],[.01,0.,.1],[0.,0.,.1],[math.nan,0.,0.],[True,0.,0.],None,[0.,0.]):
            with self.subTest(values=values):
                self.setUp();self.start()
                self.assertEqual(self.step(10.08,state=self.lease(10.08,phase='running',base_velocity=values)),
                                 (True,[0.,0.,0.]))
                self.assertFalse(self.gate.active)

    def test_rotation_cap_tracks_prepared_driver_geometry(self):
        self.step(state=state(10.,self.ticket,prepared=prepared(self.ticket,kinds=('rotate',),radius=.25)))
        self.step(10.04,state=self.lease(10.04,active_segment_kind='rotate'))
        self.assertEqual(self.gate.rotation_limit,.2)
        self.assertEqual(self.step(10.08,state=self.lease(10.08,phase='running',active_segment_kind='rotate',
            base_velocity=[0.,0.,.2])),(True,[0.,0.,.2]))
        self.step(10.12,state=self.lease(10.12,phase='running',active_segment_kind='rotate',base_velocity=[0.,0.,.20001]))
        self.assertFalse(self.gate.active)

    def test_translation_cap_is_frozen_per_segment_not_global_or_mutable_state(self):
        p=prepared(self.ticket,kinds=('translate','translate'))
        p['program']['compiler_version']='3'
        for row,cap in zip(p['program']['segments'],(.5,.1)):row['speed_limit_m_s']=cap
        self.assertEqual(self.step(state=state(10.,self.ticket,prepared=p)),(True,[0.,0.,0.]))
        self.step(10.04,state=self.lease(10.04))
        self.assertEqual(self.step(10.08,state=self.lease(10.08,phase='running',base_velocity=[.3,.4,0.])),
                         (True,[.3,.4,0.]))
        self.step(10.12,state=self.lease(10.12,active_segment_index=1))
        self.assertTrue(self.gate.active)
        # Even a later prepared payload claiming a larger cap cannot change the
        # authorization tuple captured when the checked ticket was accepted.
        p['program']['segments'][1]['speed_limit_m_s']=.5
        self.step(10.16,state=self.lease(10.16,prepared=p,active_segment_index=1,
                                       phase='running',base_velocity=[.10001,0.,0.]))
        self.assertFalse(self.gate.active)

    def test_compiled_versions_require_valid_cap_and_legacy_missing_cap_stays_slow(self):
        self.assertEqual(self.gate._program_limits(prepared(self.ticket))[2],(.05,.05,0.))
        for version in ('3','4'):
            for kind,cap in (('translate',None),('translate',.50001),('translate',True),
                             ('translate',math.nan),('rotate',.5),('hold',.05)):
                with self.subTest(version=version,kind=kind,cap=cap):
                    p=prepared(self.ticket,kinds=(kind,));p['program']['compiler_version']=version
                    if cap is not None:p['program']['segments'][0]['speed_limit_m_s']=cap
                    self.assertIsNone(self.gate._program_limits(p))
        valid=prepared(self.ticket);valid['program']['compiler_version']='4'
        for segment,cap in zip(valid['program']['segments'],(.15,.05,0.)):
            segment['speed_limit_m_s']=cap
        self.assertEqual(self.gate._program_limits(valid)[2],(.15,.05,0.))

    def test_fixed_plan_identity_cannot_be_changed_during_execution(self):
        for change in (dict(ticket_id=str(uuid.uuid4())),dict(plan_hash='b'*64),dict(request_id=str(uuid.uuid4())),
                       dict(session_id='other'),dict(prepared=prepared(str(uuid.uuid4())))):
            with self.subTest(change=change):
                self.setUp();self.start();self.step(10.08,state=self.lease(10.08,**change))
                self.assertFalse(self.gate.active);self.assertTrue(self.gate.busy)

    def test_every_override_is_sticky_until_exact_terminal(self):
        for change in (dict(a=True),dict(b=True),dict(neutral=False),dict(ready=False),dict(generation=2),
                       dict(manual_armed=True),dict(trial_busy=True),dict(social_busy=True),dict(resident_owner='arm'),
                       dict(heartbeat=None),dict(heartbeat=heartbeat(10.08,ui_owner_id='other'))):
            with self.subTest(change=change):
                self.setUp();self.start();self.step(10.08,state=self.lease(10.08),**change)
                self.assertFalse(self.gate.active);self.assertTrue(self.gate.busy)
                self.assertEqual(self.step(10.12,state=self.lease(10.12,phase='running',base_velocity=[.04,0,0])),
                                 (True,[0.,0.,0.]))

    def test_prepare_headings_only_during_prepare_and_never_for_hold(self):
        for change in (dict(steering_prepare_heading=math.nan),dict(steering_prepare_headings=[0,0,0]),
                       dict(steering_prepare_headings=[0,0,0,True]),
                       dict(steering_prepare_heading=0.,steering_prepare_headings=[0,0,0,0]),
                       dict(phase='running',steering_prepare_heading=0.)):
            with self.subTest(change=change):
                self.setUp();self.start();self.step(10.08,state=self.lease(10.08,**change))
                self.assertFalse(self.gate.active)
        self.setUp();self.start();self.step(10.08,state=self.lease(10.08,steering_prepare_heading=-.5))
        self.assertEqual(self.gate.prepare_heading,-.5)

    def test_stale_backend_clock_regression_and_deadlines(self):
        for change in (dict(state=None),dict(state=self.lease(9.)),dict(state=self.lease(10.1))):
            with self.subTest(change=change):
                self.setUp();self.start();self.step(10.08,**change)
                self.assertFalse(self.gate.active)
        self.setUp();self.start();self.step(10.03,state=self.lease(10.03));self.assertFalse(self.gate.active)
        self.setUp();self.start();self.step(40.05,state=self.lease(40.05));self.assertFalse(self.gate.active)
        self.setUp();self.start();self.step(10.08,state=self.lease(10.08,phase='running'))
        deadline=10.+TOTAL_TIMEOUT+.01
        self.step(deadline,state=self.lease(deadline,phase='running'));self.assertFalse(self.gate.active)

    def test_first_lease_handoff_is_bounded_and_zero(self):
        self.step();self.step(10.04);self.assertTrue(self.gate.active)
        self.step(10.26);self.assertFalse(self.gate.active);self.assertTrue(self.gate.waiting)

    def test_stop_request_and_terminal_require_exact_identity_and_proof(self):
        self.start()
        stop=click(10.08,self.ticket,action='stop',target_request_id=self.request['request_id'])
        self.step(10.08,request=stop,state=self.lease(10.08));self.assertEqual(self.gate.reason,'gui_stop')
        for change in (dict(stop_confirmed=1),dict(plan_hash='b'*64),dict(result={'fault':True}),
                       dict(ticket_id=str(uuid.uuid4()))):
            terminal=self.lease(10.12,phase='aborted',stop_confirmed=True);terminal.update(change)
            self.step(10.12,state=terminal);self.assertTrue(self.gate.busy)
        self.finish(10.16)

    def test_restart_pending_only_zero_and_keeps_spent_ticket_history(self):
        self.start()
        record=self.gate.input_record(10.04,manual_armed=False,neutral=True,ready=True,sent_twist=[0,0,0])
        self.gate=MotionPlanGate('boot',10.05);self.gate.restore_pending(record)
        self.assertFalse(self.gate.active);self.assertTrue(self.gate.busy)
        self.assertEqual(self.step(10.08,state=self.lease(10.08,phase='running',base_velocity=[.04,0,0])),
                         (True,[0.,0.,0.]))
        self.finish(10.12)
        self.assertFalse(self.step(10.16,request=click(10.16,self.ticket))[0])
        newticket=str(uuid.uuid4())
        self.assertTrue(self.step(10.2,request=click(10.2,newticket),state=state(10.2,newticket))[0])


class PlanCallbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.module=support.load_teleop()
    def setUp(self):
        support.CallbackTests.setUp(self)
        n=self.node;n._motion_plan=MotionPlanGate('boot',9.);n._gui_trial=GuiTrialGate('boot',9.)
        n._gui_ready=n._gui_neutral=False
        n._plan_paths={name:Path(self.temp.name)/('plan-'+name+'.json') for name in ('state','input','request','heartbeat')}
        n._gui_paths={name:Path(self.temp.name)/('trial-'+name+'.json') for name in ('state','input','request','heartbeat')}
        n._arming_gate=ArmingGate(False,True)
        n._arming_gate.update(True,1,False,False,True);n._arming_gate.update(True,1,False,False,True)
        self.ticket=str(uuid.uuid4());self.request=click(10.,self.ticket)
    def write(self,name,value,*,trial=False):
        paths=self.node._gui_paths if trial else self.node._plan_paths;paths[name].write_text(json.dumps(value))
    def tick(self,t):support.CallbackTests.tick(self,t)
    def lease(self,t,**changes):
        values=dict(request_id=self.request['request_id'],ticket_id=self.ticket,plan_hash='a'*64,
            phase='preparing',can_execute=False,stop_confirmed=False,active_segment_index=0,active_segment_kind='translate')
        values.update(changes);return state(t,self.ticket,**values)
    def step(self,t,**changes):
        self.write('state',self.lease(t,**changes));self.write('heartbeat',heartbeat(t));self.tick(t)
    def start(self):
        self.write('state',state(10.,self.ticket));self.write('request',self.request);self.write('heartbeat',heartbeat(10.))
        self.tick(10.);self.step(10.04)

    def test_plan_selects_single_output_lift_stop_and_does_not_arm_legacy(self):
        self.start();count=len(self.node.cmd_vel_pub.messages)
        self.step(10.08,phase='running',base_velocity=[-.03,.03,0.])
        self.assertEqual(len(self.node.cmd_vel_pub.messages),count+1)
        self.assertEqual(self.node._last_sent_twist,[-.03,.03,0.])
        self.assertEqual(self.node.lift_pub.messages[-1].data,[0,0])
        self.assertFalse(json.loads(self.node.social_input_path.read_text())['armed'])
        self.assertFalse(json.loads(self.node._gui_paths['input'].read_text())['execution_enabled'])
        plan=json.loads(self.node._plan_paths['input'].read_text())
        self.assertTrue(plan['execution_enabled']);self.assertFalse(plan['manual_armed'])

    def test_vector_preparation_uses_existing_publisher(self):
        self.start();values=[-.5,.5,.5,-.5]
        self.step(10.08,steering_prepare_headings=values)
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data,[2.]+values)
        self.assertEqual(self.node._last_sent_twist,[0,0,0])

    def test_simultaneous_clicks_choose_plan_and_consume_fixed_request(self):
        old_request=old.request(10.)
        self.write('state',old.state(10.),trial=True);self.write('request',old_request,trial=True)
        self.write('heartbeat',old.heartbeat(10.),trial=True)
        self.start()
        self.assertTrue(self.node._motion_plan.active)
        self.assertFalse(self.node._gui_trial.busy)
        self.step(10.08,phase='finished',stop_confirmed=True)
        self.write('state',old.state(10.12),trial=True);self.write('heartbeat',old.heartbeat(10.12),trial=True)
        self.tick(10.12);self.assertFalse(self.node._gui_trial.active)

    def test_busy_fixed_trial_prevents_plan_and_reports_other_owner(self):
        request=old.request(10.)
        self.write('state',old.state(10.),trial=True);self.write('request',request,trial=True)
        self.write('heartbeat',old.heartbeat(10.),trial=True);self.tick(10.)
        self.assertTrue(self.node._gui_trial.active)
        self.request=click(10.04,self.ticket)
        self.write('state',state(10.04,self.ticket));self.write('request',self.request);self.write('heartbeat',heartbeat(10.04))
        self.write('state',old.state(10.04,phase='preparing',request_id=request['request_id'],can_execute=False),trial=True)
        self.tick(10.04)
        self.assertFalse(self.node._motion_plan.busy)
        self.assertTrue(json.loads(self.node._plan_paths['input'].read_text())['other_control_busy'])

    def test_a_override_does_not_replay_after_terminal(self):
        self.start();self.buttons[self.node.btn_a]=1;self.step(10.08)
        self.assertFalse(self.node._motion_plan.active);self.assertFalse(self.node._arming_gate.armed)
        self.axes[1]=-.8;self.step(10.12,phase='aborted',stop_confirmed=True)
        self.tick(10.16);self.tick(10.2)
        self.assertEqual(self.node._last_sent_twist,[0,0,0]);self.assertFalse(self.node._arming_gate.armed)
        self.buttons[self.node.btn_a]=0;self.axes[1]=0;self.tick(10.24)
        self.buttons[self.node.btn_a]=1;self.tick(10.28);self.assertTrue(self.node._arming_gate.armed)

    def test_new_resident_report_cancels_before_same_tick_output(self):
        self.start()
        self.node.social_state_path.write_text(json.dumps(dict(boot_id='boot',monotonic_s=10.08,
            request_id=None,phase='aborted',stop_confirmed=True,arm_resident=dict(owner_id='new-owner',
            phase='holding',feedback_monotonic_s=10.08,disabled_confirmed=False,stop_token_ack=None))))
        self.step(10.08,phase='running',base_velocity=[.04,0,0])
        self.assertEqual(self.node._last_sent_twist,[0,0,0])
        self.assertFalse(self.node._motion_plan.active)
        self.assertEqual(self.node._motion_plan.reason,'other_control_owner_after_refresh')

    def test_shutdown_cancels_all_guigate_state(self):
        self.start();self.node.joy.stop=lambda:None;self.node.destroy_node()
        self.assertFalse(self.node._motion_plan.active)
        self.assertEqual(self.node._last_sent_twist,[0,0,0])
        record=json.loads(self.node._plan_paths['input'].read_text())
        self.assertTrue(record['awaiting_terminal']);self.assertFalse(record['execution_enabled'])


if __name__ == '__main__':unittest.main()
