"""GUI intent authorization and mocked F710 output; no ROS/devices/runtime IPC."""
import json
import math
from pathlib import Path
import sys
import unittest
import uuid
from unittest.mock import patch

HERE = Path(__file__).resolve().parents[1] / 'teleop/f710'
sys.path.insert(0, str(HERE))
from f710_gui_trial import GuiTrialGate, KIND, HEARTBEAT_KIND, INPUT_KIND
from f710_safety import ArmingGate
import test_f710_social as callback_support


def request(t=10., **changes):
    data = dict(schema_version=1, kind=KIND, boot_id='boot', session_id='session',
                request_id=str(uuid.uuid4()), ui_owner_id='window',
                action='execute_once', monotonic_s=t, target_request_id=None)
    data.update(changes)
    return data


def heartbeat(t=10., **changes):
    data = dict(schema_version=1, kind=HEARTBEAT_KIND, boot_id='boot',
                ui_owner_id='window', monotonic_s=t)
    data.update(changes)
    return data


def state(t=10., **changes):
    data = dict(schema_version=1, kind=KIND, boot_id='boot', session_id='session',
                monotonic_s=t, phase='aborted', stage='ready', request_id=None,
                can_execute=True, stop_confirmed=True, ready_expires_monotonic_s=610.,
                base_velocity=[0., 0., 0.], steering_prepare_heading=None, result=None)
    data.update(changes)
    return data


class GateTests(unittest.TestCase):
    def setUp(self):
        self.gate = GuiTrialGate('boot', 9.)
        self.click = request()

    def step(self, t=10., **changes):
        data = dict(now=t, ready=True, generation=1, manual_armed=False, neutral=True,
                    request=self.click, heartbeat=heartbeat(t), state=state(t))
        data.update(changes)
        return self.gate.step(**data)

    def lease(self, t, **changes):
        data = dict(request_id=self.click['request_id'], phase='running', stage='moving',
                    can_execute=False, stop_confirmed=False, base_velocity=[.04, 0., 0.])
        data.update(changes)
        return state(t, **data)

    def start(self):
        self.assertEqual(self.step(), (True, [0., 0., 0.]))
        self.assertTrue(self.gate.active)
        self.assertEqual(self.step(10.04, state=self.lease(10.04)), (True, [.04, 0., 0.]))

    def test_explicit_click_only_and_physical_manual_state_stays_false(self):
        self.assertEqual(self.step(request=None), (False, [0., 0., 0.]))
        self.start()
        record = self.gate.input_record(10.04, manual_armed=False, neutral=True,
                                       ready=True, sent_twist=[.04, 0., 0.])
        self.assertTrue(record['execution_enabled'])
        self.assertFalse(record['manual_armed'])
        self.assertEqual(record['kind'], INPUT_KIND)
        self.assertIn('arm_resident_owner', record)

    def test_admission_rejections_consume_click_without_later_replay(self):
        cases = [dict(manual_armed=True), dict(ready=False), dict(neutral=False), dict(a=True),
                 dict(b=True), dict(social_busy=True), dict(resident_owner='arm-owner'),
                 dict(heartbeat=None), dict(heartbeat=heartbeat(ui_owner_id='other')),
                 dict(state=state(can_execute=False)), dict(state=state(stop_confirmed=1)),
                 dict(state=state(fault_latched=True)), dict(state=state(result={'recovery_required': True})),
                 dict(state=state(fault=True)), dict(state=state(recovery=True)),
                 dict(state=state(result={'fault':True})),dict(state=state(result={'recovery':True})),
                 dict(state=state(ready_expires_monotonic_s=9.)),
                 dict(state=state(phase='running')), dict(state=state(session_id='other')),
                 dict(state=state(stage='terminal')), dict(state=state(request_id='previous')),
                 dict(state=state(9.7)), dict(state=state(10.01))]
        for changes in cases:
            with self.subTest(changes=changes):
                self.setUp()
                self.assertFalse(self.step(**changes)[0])
                self.assertFalse(self.gate.active)
                self.assertFalse(self.step(10.04)[0])

    def test_request_schema_staleness_startup_and_owner(self):
        for changes in ({'schema_version': True}, {'kind': 'social'}, {'boot_id': 'other'},
                        {'monotonic_s': 8.}, {'monotonic_s': 10.01}, {'monotonic_s': math.nan},
                        {'request_id': 'not-a-uuid'}, {'ui_owner_id': ''}, {'action': 'unknown'}):
            with self.subTest(changes=changes):
                self.setUp(); self.click.update(changes)
                self.assertFalse(self.step()[0])
                self.assertFalse(self.gate.active)

    def test_stale_future_request_does_not_poison_later_valid_click(self):
        self.step(request=request(1e30))
        self.assertTrue(self.step(10.1, request=request(10.1))[0])

    def test_first_state_handoff_is_bounded_and_zero(self):
        self.step()
        self.assertEqual(self.step(10.04), (True, [0., 0., 0.]))
        self.assertTrue(self.gate.active)
        self.assertEqual(self.step(10.26), (True, [0., 0., 0.]))
        self.assertFalse(self.gate.active)
        self.assertTrue(self.gate.waiting)

    def test_prepare_only_accepts_zero_speed_zero_heading(self):
        self.step()
        lease=self.lease(10.04, phase='preparing', base_velocity=[0., 0., 0.], steering_prepare_heading=0.)
        self.assertEqual(self.step(10.04, state=lease), (True, [0., 0., 0.]))
        self.assertEqual(self.gate.prepare_heading, 0.)

    def test_manual_disconnect_heartbeat_and_backend_fault_cancel_sticky_zero(self):
        cases = [dict(a=True), dict(b=True), dict(manual_armed=True), dict(neutral=False),
                 dict(ready=False), dict(generation=2), dict(social_busy=True),
                 dict(resident_owner='owner'), dict(heartbeat=None),
                 dict(heartbeat=heartbeat(9.)), dict(heartbeat=heartbeat(10.08, ui_owner_id='other')),
                 dict(state=None), dict(state=state(10.08, session_id='other')),
                 dict(state=state(10.08, request_id='other'))]
        for changes in cases:
            with self.subTest(changes=changes):
                self.setUp(); self.start()
                args=dict(state=self.lease(10.08)); args.update(changes)
                self.assertEqual(self.step(10.08, **args), (True, [0., 0., 0.]))
                self.assertFalse(self.gate.active)
                self.assertTrue(self.gate.waiting)
                self.assertEqual(self.step(10.12, state=self.lease(10.12)), (True, [0., 0., 0.]))

    def test_invalid_velocities_are_rejected_never_clamped(self):
        for values in ([-.001, 0, 0], [.050001, 0, 0], [0, .001, 0], [0, 0, .001],
                       [math.nan, 0, 0], [math.inf, 0, 0], [True, 0, 0], ['.01', 0, 0],
                       [0, 0], {}, [10**1000, 0, 0]):
            with self.subTest(values=str(values)[:80]):
                self.setUp(); self.start()
                self.assertEqual(self.step(10.08, state=self.lease(10.08, base_velocity=values)),
                                 (True, [0., 0., 0.]))
                self.assertFalse(self.gate.active)

    def test_invalid_heading_preparing_motion_phase_regression_and_fault(self):
        cases = [dict(steering_prepare_heading=0.), dict(steering_prepare_heading=True),
                 dict(steering_prepare_heading=.01), dict(phase='preparing', base_velocity=[0,0,0]),
                 dict(phase='unknown'), dict(fault_latched=True), dict(result={'recovery_required':True})]
        for changes in cases:
            with self.subTest(changes=changes):
                self.setUp(); self.start()
                self.assertEqual(self.step(10.08, state=self.lease(10.08, **changes)), (True, [0.,0.,0.]))
                self.assertFalse(self.gate.active)
        self.setUp();self.step()
        self.step(10.04,state=self.lease(10.04,phase='preparing'))
        self.assertFalse(self.gate.active)

    def test_stop_matches_session_and_target_even_from_different_window(self):
        self.start()
        self.step(10.08, request=request(10.08, action='stop', target_request_id='wrong'),
                  state=self.lease(10.08))
        self.assertTrue(self.gate.active)
        stop=request(10.12, action='stop', ui_owner_id='other', target_request_id=self.click['request_id'])
        self.assertEqual(self.step(10.12, request=stop, state=self.lease(10.12)), (True,[0.,0.,0.]))
        self.assertEqual(self.gate.reason,'gui_stop')

    def test_stop_ack_requires_matching_identity_freshness_and_exact_proof(self):
        cases=[dict(stop_confirmed=False),dict(stop_confirmed=1),dict(session_id='other'),
               dict(request_id='other'),dict(monotonic_s=9.),dict(fault_latched=True),
               dict(result={'recovery_required':True})]
        for changes in cases:
            with self.subTest(changes=changes):
                self.setUp();self.start();self.gate.cancel('test')
                terminal=self.lease(10.08,phase='aborted',stop_confirmed=True,base_velocity=[0,0,0])
                terminal.update(changes)
                self.step(10.08,state=terminal)
                self.assertTrue(self.gate.waiting)
        self.step(10.12,state=self.lease(10.12,phase='aborted',stop_confirmed=True))
        self.assertFalse(self.gate.waiting)

    def test_terminal_does_not_allow_same_session_replay_or_new_id(self):
        self.start()
        self.assertEqual(self.step(10.08,state=self.lease(10.08,phase='finished',stop_confirmed=True)),
                         (True,[0.,0.,0.]))
        self.assertFalse(self.gate.waiting)
        self.assertFalse(self.step(10.12)[0])
        self.assertFalse(self.step(10.16,request=request(10.16))[0])
        self.assertTrue(self.step(10.2,request=request(10.2,session_id='new'),
                                  state=state(10.2,session_id='new'))[0])

    def test_clock_and_backend_stamp_reversal_cannot_resume(self):
        self.start();self.step(10.03,state=self.lease(10.03))
        self.assertFalse(self.gate.active)
        self.setUp();self.start()
        self.step(10.08,state=self.lease(10.02))
        self.assertFalse(self.gate.active)

    def test_preparing_and_total_deadlines(self):
        self.step()
        self.step(30.1,state=self.lease(30.1,phase='preparing',base_velocity=[0,0,0]))
        self.assertFalse(self.gate.active)
        self.setUp();self.start()
        self.step(45.1,state=self.lease(45.1))
        self.assertFalse(self.gate.active)

    def test_restart_restores_pending_zero_and_never_resumes(self):
        self.start()
        old=self.gate.input_record(10.04,manual_armed=False,neutral=True,ready=True,sent_twist=[.04,0,0])
        self.gate=GuiTrialGate('boot',10.05);self.gate.restore_pending(old)
        self.assertTrue(self.gate.busy)
        self.assertFalse(self.gate.active)
        self.assertEqual(self.step(10.08,state=self.lease(10.08)),(True,[0.,0.,0.]))
        self.step(10.12,state=self.lease(10.12,phase='aborted',stop_confirmed=True))
        self.assertFalse(self.gate.busy)
        self.assertFalse(self.step(10.16,request=request(10.16))[0])

    def test_idle_adopts_new_session_without_reusing_request(self):
        self.start();self.step(10.08,state=self.lease(10.08,phase='finished',stop_confirmed=True))
        self.step(10.12,state=state(10.12,session_id='new'),request=None)
        self.assertEqual(self.gate.session_id,'new')
        self.assertIsNone(self.gate.request_id)


class GuiCallbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.module=callback_support.load_teleop()

    def setUp(self):
        callback_support.CallbackTests.setUp(self)
        n=self.node
        n._gui_trial=GuiTrialGate('boot',9.)
        n._gui_ready=n._gui_neutral=False
        n._gui_paths={name:Path(self.temp.name)/('gui-'+name+'.json')
                      for name in ('state','request','heartbeat','input')}
        n._arming_gate=ArmingGate(False,True)
        n._arming_gate.update(True,1,False,False,True)
        n._arming_gate.update(True,1,False,False,True)
        self.click=request()

    def write(self,name,record):self.node._gui_paths[name].write_text(json.dumps(record))
    def tick(self,t):callback_support.CallbackTests.tick(self,t)
    def lease(self,t,**changes):
        data=dict(phase='running',request_id=self.click['request_id'],can_execute=False,
                  stop_confirmed=False,base_velocity=[.04,0.,0.]);data.update(changes)
        return state(t,**data)
    def tick_lease(self,t,**changes):
        self.write('state',self.lease(t,**changes));self.write('heartbeat',heartbeat(t));self.tick(t)
    def start(self):
        self.write('state',state());self.write('heartbeat',heartbeat());self.write('request',self.click)
        self.tick(10.);self.tick_lease(10.04)

    def test_gui_selects_one_existing_publisher_and_stops_lift(self):
        self.start()
        count=len(self.node.cmd_vel_pub.messages)
        self.tick_lease(10.08)
        self.assertEqual(len(self.node.cmd_vel_pub.messages),count+1)
        self.assertEqual(self.node._last_sent_twist,[.04,0.,0.])
        self.assertEqual(self.node.lift_pub.messages[-1].data,[0,0])
        record=json.loads(self.node._gui_paths['input'].read_text())
        self.assertTrue(record['execution_enabled'])
        self.assertFalse(record['manual_armed'])
        self.assertFalse(json.loads(self.node.social_input_path.read_text())['armed'])

    def test_a_override_never_queues_held_manual_motion_after_terminal(self):
        self.start();self.buttons[self.node.btn_a]=1
        self.tick_lease(10.08)
        self.assertEqual(self.node._last_sent_twist,[0.,0.,0.])
        self.assertFalse(self.node._arming_gate.armed)
        self.assertFalse(self.node._gui_trial.active)
        self.axes[1]=-.8
        self.tick_lease(10.12,phase='aborted',stop_confirmed=True,base_velocity=[0,0,0])
        for t in (10.16,10.20):self.tick(t)
        self.assertEqual(self.node._last_sent_twist,[0.,0.,0.])
        self.assertFalse(self.node._arming_gate.armed)
        self.buttons[self.node.btn_a]=0;self.axes[1]=0.;self.tick(10.24)
        self.buttons[self.node.btn_a]=1;self.tick(10.28)
        self.assertTrue(self.node._arming_gate.armed)
        self.assertEqual(self.node._last_sent_twist,[0.,0.,0.])

    def test_all_motion_controls_override_before_output(self):
        cases=[('axis',i) for i in range(6)]+[('button',i) for i in (1,2,4,5,6,7)]
        for kind,index in cases:
            with self.subTest(kind=kind,index=index):
                self.setUp();self.start()
                (self.axes if kind=='axis' else self.buttons)[index]=1
                self.tick_lease(10.08)
                self.assertEqual(self.node._last_sent_twist,[0.,0.,0.])
                self.assertFalse(self.node._gui_trial.active)
                self.assertFalse(self.node._arming_gate.armed)

    def test_fresh_state_written_after_timer_start_uses_read_completion_time(self):
        self.start();clock=[10.08];original=self.module.read_json
        def read(path):
            if path==self.node._gui_paths['state']:
                self.write('state',self.lease(10.081));clock[0]=10.082
            return original(path)
        with patch.object(self.module.time,'monotonic',side_effect=lambda:clock[0]), \
                patch.object(self.module,'read_json',side_effect=read):self.node._on_timer_checked()
        self.assertTrue(self.node._gui_trial.active)
        self.assertEqual(self.node._last_sent_twist,[.04,0.,0.])

    def test_shutdown_cancels_gui_and_writes_zero(self):
        self.start();self.node.joy.stop=lambda:None
        self.node.destroy_node()
        self.assertEqual(self.node._last_sent_twist,[0.,0.,0.])
        record=json.loads(self.node._gui_paths['input'].read_text())
        self.assertFalse(record['execution_enabled'])
        self.assertTrue(record['awaiting_terminal'])


if __name__=='__main__':unittest.main()
