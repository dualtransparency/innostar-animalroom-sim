"""Offline arbitration/IPC and mocked ROS callbacks. Never opens real devices."""
import copy
from array import array
import importlib.util
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch


HERE = Path(__file__).resolve().parents[1] / 'teleop/f710'
sys.path.insert(0, str(HERE))
import f710_social as social


class SocialTests(unittest.TestCase):
    def setUp(self):
        self.counter = 0
        def request():
            self.counter += 1
            return f'request-{self.counter}'
        self.gate = social.SocialArbiter('boot', request)

    def step(self, now=10., **kw):
        args = dict(now=now, ready=True, generation=1, armed=True,
                    neutral=True, hat=(0., 0.), b=False, state=None)
        args.update(kw)
        return self.gate.step(**args)

    def start(self):
        self.step(state=self.idle(10.))
        self.assertEqual(self.step(10.04, hat=(0., -1.), state=self.idle(10.04)),
                         (False, [0., 0., 0.]))
        self.assertTrue(self.gate.active)

    def idle(self, t, **kw):
        value = dict(boot_id='boot', monotonic_s=t, request_id='previous-id',
                     phase='aborted', stop_confirmed=True)
        value.update(kw)
        return value

    def state(self, t, phase='running', **kw):
        value = dict(boot_id='boot', monotonic_s=t, request_id=self.gate.request_id,
                     phase=phase, base_velocity=[.1, 0., 0.], stop_confirmed=phase in social.TERMINAL)
        value.update(kw)
        return value

    def resident(self, t, phase='holding', owner='owner-1', **kw):
        value = dict(owner_id=owner, phase=phase, feedback_monotonic_s=t,
                     disabled_confirmed=phase == 'disabled', stop_token_ack=None)
        value.update(kw)
        return value

    def test_terminal_without_verified_stop_does_not_release_macro(self):
        for change in ({'stop_confirmed': False}, {'stop_confirmed': 1},
                       {'stop_confirmed': None}, {'fault_latched': True},
                       {'result': {'recovery_required': True}}):
            with self.subTest(change=change):
                self.setUp(); self.start()
                self.step(10.1, state=self.state(10.1, 'finished', **change))
                self.assertTrue(self.gate.waiting)
                self.assertFalse(self.gate.active)

    def test_resident_holding_survives_macro_terminal_and_allows_idle_manual(self):
        self.start()
        self.step(10.1, state=self.state(10.1, 'ready', arm_resident=self.resident(10.1, 'ready')))
        self.step(10.2, state=self.state(10.2, 'finished', arm_resident=self.resident(10.2)))
        self.assertFalse(self.gate.waiting)
        self.assertEqual(self.gate.resident_owner, 'owner-1')
        self.assertTrue(self.step(10.24, neutral=False,
            state=self.idle(10.24, arm_resident=self.resident(10.24)))[0])
        self.assertIsNone(self.gate.resident_stop_token)
        self.step(10.28, state=self.idle(10.28, arm_resident=self.resident(10.28)))
        self.step(10.32, hat=(1., 0.), state=self.idle(10.32, arm_resident=self.resident(10.32)))
        self.assertTrue(self.gate.active)
        self.assertEqual(self.gate.direction, 'right')

    def test_resident_stop_latches_for_b_disarm_usb_and_macro_override(self):
        for change in ({'b': True}, {'armed': False}, {'ready': False}, {'generation': 2}):
            with self.subTest(change=change):
                self.setUp()
                self.step(state=self.idle(10., arm_resident=self.resident(10.)))
                self.assertFalse(self.step(10.04,
                    state=self.idle(10.04, arm_resident=self.resident(10.04)), **change)[0])
                token = self.gate.resident_stop_token
                self.assertIsInstance(token, str)
                self.assertFalse(self.step(10.08,
                    state=self.idle(10.08, arm_resident=self.resident(10.08)))[0])
                self.assertEqual(self.gate.resident_stop_token, token)
        self.setUp(); self.start()
        self.step(10.1, state=self.state(10.1, arm_resident=self.resident(10.1, 'running')))
        self.step(10.14, neutral=False,
                  state=self.state(10.14, arm_resident=self.resident(10.14, 'running')))
        self.assertEqual(self.gate.resident_stop_reason, 'manual_override')

    def test_resident_stale_or_replaced_owner_never_falls_back_to_manual(self):
        for state in (None, self.idle(10.1),
                      self.idle(10.1, arm_resident=self.resident(9.8)),
                      self.idle(10.1, arm_resident=self.resident(10.1, owner='owner-2')),
                      self.idle(10.1, fault_latched=True, arm_resident=self.resident(10.1)),
                      self.idle(10.1, arm_resident=self.resident(10.1, 'fault')),
                      self.idle(10.1, arm_resident=self.resident(10.2))):
            with self.subTest(state=state):
                self.setUp()
                self.step(state=self.idle(10., arm_resident=self.resident(10.)))
                self.assertFalse(self.step(10.1, neutral=False, state=state)[0])
                self.assertEqual(self.gate.resident_owner, 'owner-1')
                self.assertTrue(self.gate.resident_stop_token)
                self.assertFalse(self.step(10.14, hat=(1., 0.),
                    state=self.idle(10.14, arm_resident=self.resident(10.14)))[0])
                self.assertFalse(self.gate.active)

    def test_resident_stop_requires_exact_owner_token_freshness_and_full_cleanup(self):
        self.step(state=self.idle(10., arm_resident=self.resident(10.)))
        self.step(10.04, b=True, state=self.idle(10.04, arm_resident=self.resident(10.04)))
        token = self.gate.resident_stop_token
        for change in ({'owner_id': 'other'}, {'stop_token_ack': 'old'},
                       {'disabled_confirmed': False}, {'disabled_confirmed': 1},
                       {'phase': 'holding'}, {'feedback_monotonic_s': 0.}):
            ack = self.resident(10.1, 'disabled', stop_token_ack=token)
            ack.update(change)
            self.assertFalse(self.step(10.1, state=self.idle(10.1, arm_resident=ack))[0])
            self.assertEqual(self.gate.resident_stop_token, token)
        ack = self.resident(10.14, 'disabled', stop_token_ack=token)
        self.step(10.14, state=self.idle(10.14, stop_confirmed=False, arm_resident=ack))
        self.assertEqual(self.gate.resident_stop_token, token)
        self.assertFalse(self.step(10.14, state=self.idle(10.14, arm_resident=ack))[0])
        self.assertIsNone(self.gate.resident_owner)
        self.assertIsNone(self.gate.resident_stop_token)
        self.assertTrue(self.step(10.18, state=self.idle(10.18, arm_resident=ack))[0])
        self.assertIsNone(self.gate.resident_owner)

    def test_spontaneous_disabled_requires_new_stop_token_ack(self):
        self.step(state=self.idle(10., arm_resident=self.resident(10.)))
        self.step(10.04, state=self.idle(10.04, arm_resident=self.resident(10.04, 'disabled')))
        token = self.gate.resident_stop_token
        self.assertTrue(token)
        self.assertEqual(self.gate.resident_owner, 'owner-1')
        self.step(10.08, state=self.idle(10.08, arm_resident=self.resident(10.08, 'disabled')))
        self.assertEqual(self.gate.resident_stop_token, token)

    def test_resident_restart_restores_owner_and_cancels_even_without_pending_macro(self):
        self.step(state=self.idle(10., arm_resident=self.resident(10.)))
        record = self.gate.input_record(10., armed=True, neutral=True, sent_twist=[0., 0., 0.])
        restored = social.SocialArbiter('boot')
        restored.restore_pending(record, 10.1)
        self.assertEqual(restored.resident_owner, 'owner-1')
        self.assertEqual(restored.resident_stop_reason, 'teleop_restarted')
        token = restored.resident_stop_token
        record = restored.input_record(10.1, armed=False, neutral=True, sent_twist=[0., 0., 0.])
        again = social.SocialArbiter('boot')
        again.restore_pending(record, 10.2)
        self.assertEqual(again.resident_stop_token, token)
        old_boot = social.SocialArbiter('new-boot')
        old_boot.restore_pending(record, 10.2)
        self.assertIsNone(old_boot.resident_owner)

    def test_resident_initialization_grace_is_first_start_only_and_at_most_two_seconds(self):
        self.start()
        state = self.state(10.1, 'preparing',
                           arm_resident=self.resident(10.1, 'starting', feedback_monotonic_s=None))
        self.step(10.1, state=state)
        self.assertIsNone(self.gate.resident_stop_token)
        self.step(12.09, state=self.state(12.09, 'preparing',
            arm_resident=self.resident(12.09, 'initializing', feedback_monotonic_s=None)))
        self.assertIsNone(self.gate.resident_stop_token)
        self.step(12.101, state=self.state(12.101, 'preparing',
            arm_resident=self.resident(12.101, 'initializing', feedback_monotonic_s=None)))
        self.assertTrue(self.gate.resident_stop_token)
        self.setUp(); self.start()
        self.step(10.1, state=state)
        self.step(10.14, state=self.state(10.14, 'preparing',
            arm_resident=self.resident(10.14, 'initializing')))
        self.step(10.4, state=self.state(10.4, 'preparing',
            arm_resident=self.resident(10.4, 'initializing', feedback_monotonic_s=None)))
        self.assertTrue(self.gate.resident_stop_token)

    def test_a_gate_and_center_before_direction(self):
        for t in (1., 2., 3.):
            self.step(t, armed=False, hat=(0., -1.))
        self.step(4., hat=(0., -1.))
        self.assertFalse(self.gate.active)
        self.step(5., state=self.idle(5.))
        self.step(6., hat=(0., -1.), state=self.idle(6.))
        self.assertEqual(self.gate.direction, 'up')

    def test_all_four_directions_and_diagonal_rejection(self):
        for hat, expected in (((0,-1),'up'), ((0,1),'down'), ((-1,0),'left'), ((1,0),'right')):
            self.assertEqual(social.direction_from_hat(*hat), expected)
        self.step(state=self.idle(10.))
        self.step(10.1, hat=(1., 1.), state=self.idle(10.1))
        self.step(10.2, hat=(1., 0.), state=self.idle(10.2))
        self.assertFalse(self.gate.active)
        self.step(10.3, state=self.idle(10.3))
        self.step(10.4, hat=(1., 0.), state=self.idle(10.4))
        self.assertEqual(self.gate.direction, 'right')

    def test_offline_direction_is_discarded_while_manual_control_remains_available(self):
        for t, hat in ((10., (0., 0.)), (10.04, (0., 1.)), (10.08, (0., 1.)),
                       (10.12, (0., 0.)), (10.16, (0., 1.))):
            self.assertEqual(self.step(t, hat=hat, state=None), (True, [0., 0., 0.]))
            self.assertFalse(self.gate.active or self.gate.busy)
            self.assertIsNone(self.gate.request_id)
        self.assertEqual(self.counter, 0)
        self.assertTrue(self.step(10.2, neutral=False, state=None)[0])

    def test_start_requires_live_verified_terminal_and_rejects_fault_recovery_or_stopped(self):
        changes = ({'boot_id': 'old'}, {'monotonic_s': 9.7}, {'monotonic_s': 10.2},
                   {'monotonic_s': math.nan}, {'monotonic_s': True},
                   {'phase': 'preparing'}, {'phase': 'running'}, {'phase': 'ready'},
                   {'stop_confirmed': False}, {'stop_confirmed': 1}, {'stop_confirmed': None},
                   {'fault_latched': True}, {'recovery_required': True},
                   {'result': {'fault_latched': True}}, {'result': {'recovery_required': True}},
                   {'reason': 'coordinator_stopped'})
        for change in changes:
            with self.subTest(change=change):
                self.setUp()
                self.step(state=self.idle(10.))
                rejected = self.idle(10.04, **change)
                self.assertTrue(self.step(10.04, hat=(0., 1.), state=rejected)[0])
                self.assertFalse(self.gate.active or self.gate.busy)
                self.assertEqual(self.counter, 0)
                self.assertFalse(self.gate.hat_center_seen)

    def test_coordinator_recovery_never_replays_offline_held_hat_until_new_center_edge(self):
        self.step(10., state=None)
        self.step(10.04, hat=(0., 1.), state=None)
        for t in (10.08, 10.12):
            self.step(t, hat=(0., 1.), state=self.idle(t, request_id=None))
            self.assertFalse(self.gate.active)
        self.step(10.16, state=self.idle(10.16, request_id='other-action'))
        self.step(10.20, hat=(0., 1.), state=self.idle(10.20, request_id='other-action'))
        self.assertTrue(self.gate.active)
        self.assertEqual(self.gate.direction, 'down')
        self.assertEqual(self.counter, 1)

    def test_idle_heartbeat_loss_clears_prior_center_and_teleop_restart_has_no_pending_work(self):
        self.step(state=self.idle(10.))
        self.step(10.04, state=None)
        self.step(10.08, hat=(0., 1.), state=self.idle(10.08))
        self.assertFalse(self.gate.active)
        record = self.gate.input_record(10.1, armed=True, neutral=True, sent_twist=[0., 0., 0.])
        self.gate = social.SocialArbiter('boot')
        self.gate.restore_pending(record, 10.12)
        self.step(10.12, hat=(0., 1.), state=self.idle(10.12))
        self.assertFalse(self.gate.active or self.gate.busy)
        self.assertIsNone(self.gate.request_id)

    def test_any_request_id_and_freshness_boundary_can_advertise_verified_idle(self):
        for request_id in (None, 'old-request', 'unrelated-request'):
            for phase in ('finished', 'aborted'):
                self.setUp()
                self.step(state=self.idle(10., request_id=request_id, phase=phase))
                self.step(10.25, hat=(0., -1.), state=self.idle(10., request_id=request_id, phase=phase))
                self.assertTrue(self.gate.active)

    def test_start_waits_for_coordinator_but_has_thirty_second_limit(self):
        self.start()
        for t in (10.1, 12., 39.9):
            self.assertEqual(self.step(t), (False, [0., 0., 0.]))
            self.assertTrue(self.gate.active)
        self.step(40.05)
        self.assertEqual(self.gate.cancel_reason, 'coordinator_prepare_timeout')
        self.assertTrue(self.gate.busy)

    def test_preparing_and_ready_do_not_drive(self):
        self.start()
        for phase in ('preparing', 'ready'):
            self.assertEqual(self.step(10.1, state=self.state(10.1, phase)), (False, [0., 0., 0.]))
        self.assertEqual(self.step(10.2, state=self.state(10.2)), (False, [.1, 0., 0.]))

    def test_preparation_timeout_also_rejects_late_first_running(self):
        self.start()
        self.assertEqual(self.step(41., state=self.state(41.)), (False, [0., 0., 0.]))
        self.assertEqual(self.gate.cancel_reason, 'coordinator_prepare_timeout')

    def test_steering_prepare_requires_fresh_matching_preparing_state_and_zero_twist(self):
        self.start()
        state = self.state(10.1, 'preparing', steering_prepare_heading=math.pi,
                           base_velocity=[.1, .1, .1])
        self.assertEqual(self.step(10.1, state=state), (False, [0., 0., 0.]))
        self.assertEqual(self.gate.prepare_heading, math.pi)
        self.step(10.14, state=self.state(10.14, 'preparing'))
        self.assertIsNone(self.gate.prepare_heading)
        self.assertTrue(self.gate.active)
        self.step(10.18, state=self.state(10.18, 'preparing', steering_prepare_heading=0.))
        self.assertEqual(self.gate.prepare_heading, 0.)
        self.assertEqual(self.step(10.22, state=self.state(10.22)), (False, [.1, 0., 0.]))
        self.assertIsNone(self.gate.prepare_heading)

    def test_prepare_heading_rejected_for_invalid_values_or_wrong_phase(self):
        for heading in (True, '0', math.nan, math.inf, math.pi+.001, -math.pi-.001):
            with self.subTest(heading=heading):
                self.setUp(); self.start()
                self.step(10.1, state=self.state(10.1, 'preparing', steering_prepare_heading=heading))
                self.assertIsNone(self.gate.prepare_heading)
                self.assertFalse(self.gate.active)
        for phase in ('ready', 'running'):
            self.setUp(); self.start()
            self.assertEqual(self.step(10.1, state=self.state(10.1, phase,
                steering_prepare_heading=.5)), (False, [0., 0., 0.]))
            self.assertIsNone(self.gate.prepare_heading)
            self.assertFalse(self.gate.active)

    def test_prepare_is_cleared_on_every_cancel_or_stale_input_path(self):
        changes = ({'b': True}, {'neutral': False}, {'armed': False}, {'ready': False},
                   {'generation': 2}, {'state': None},
                   {'state_change': {'monotonic_s': 9.}},
                   {'state_change': {'request_id': 'wrong'}},
                   {'state_change': {'boot_id': 'wrong'}})
        for case in changes:
            with self.subTest(case=case):
                self.setUp(); self.start()
                self.step(10.1, state=self.state(10.1, 'preparing', steering_prepare_heading=.5))
                kw = dict(case)
                state_change = kw.pop('state_change', {})
                kw.setdefault('state', self.state(10.14, 'preparing',
                                                 steering_prepare_heading=.5, **state_change))
                self.assertEqual(self.step(10.14, **kw), (False, [0., 0., 0.]))
                self.assertIsNone(self.gate.prepare_heading)
                self.assertFalse(self.gate.active)

    def test_old_prepare_state_cannot_start_turning_before_matching_acknowledgement(self):
        self.start()
        self.step(10.1, state=self.state(10.1, 'preparing', request_id='previous',
                                       steering_prepare_heading=math.pi))
        self.assertIsNone(self.gate.prepare_heading)
        self.assertTrue(self.gate.active)
        self.gate.cancel('explicit_stop')
        self.step(10.14, state=self.state(10.14, 'preparing', steering_prepare_heading=.5))
        self.assertIsNone(self.gate.prepare_heading)

    def test_prior_request_file_does_not_cancel_new_request_during_startup(self):
        self.start()
        self.step(10.1, state=self.state(10.1, 'finished', request_id='previous'))
        self.assertTrue(self.gate.active)
        self.assertEqual(self.step(10.2, state=self.state(10.2)), (False,[.1,0.,0.]))

    def test_running_cannot_regress_then_resume(self):
        self.start()
        self.step(10.1, state=self.state(10.1))
        self.step(10.2, state=self.state(10.2, 'ready'))
        self.assertEqual(self.gate.cancel_reason, 'coordinator_phase_regression')
        self.assertEqual(self.step(10.3, state=self.state(10.3)), (False,[0.,0.,0.]))

    def test_cancel_on_b_sticks_shoulders_disconnect_disarm_or_reconnect(self):
        cases = ({'b': True}, {'neutral': False}, {'ready': False}, {'armed': False}, {'generation': 2})
        for change in cases:
            with self.subTest(change=change):
                self.setUp(); self.start()
                output = self.step(10.1, state=self.state(10.1), **change)
                self.assertEqual(output, (False, [0., 0., 0.]))
                self.assertFalse(self.gate.active)
                self.assertTrue(self.gate.busy)

    def test_stale_or_wrong_identity_cancels_after_first_fresh_state(self):
        for change in ({'monotonic_s': 9.8}, {'boot_id': 'old'}, {'request_id': 'old'},
                       {'phase': 'unknown'}, {'monotonic_s': float('nan')}, {'monotonic_s': 10.3}):
            with self.subTest(change=change):
                self.setUp(); self.start()
                self.step(10.1, state=self.state(10.1))
                self.assertEqual(self.step(10.2, state=self.state(10.2, **change)), (False, [0.,0.,0.]))
                self.assertFalse(self.gate.active)

    def test_state_loss_latches_cancel_and_only_matching_terminal_releases(self):
        self.start()
        self.step(10.1, state=self.state(10.1))
        self.step(10.2)
        self.assertFalse(self.gate.active)
        self.assertEqual(self.step(10.3, state=self.state(10.3)), (False, [0.,0.,0.]))
        self.step(10.4, state=self.state(10.4, 'aborted', request_id='wrong'))
        self.assertTrue(self.gate.busy)
        self.assertEqual(self.step(10.5, state=self.state(10.5, 'aborted')), (False,[0.,0.,0.]))
        self.assertFalse(self.gate.busy)
        self.assertTrue(self.step(10.6)[0])

    def test_long_press_and_busy_input_never_queue_or_repeat(self):
        self.start()
        request = self.gate.request_id
        self.step(10.2, hat=(0.,-1.), state=self.state(10.2))
        self.step(10.3, hat=(0.,-1.), state=self.state(10.3,'finished'))
        for t in (10.4, 10.5, 10.6):
            self.step(t, hat=(0.,-1.))
        self.assertFalse(self.gate.active)
        self.assertEqual(self.gate.request_id, request)
        self.step(10.7, state=self.idle(10.7))
        self.step(10.8, hat=(0.,-1.), state=self.idle(10.8))
        self.assertNotEqual(self.gate.request_id, request)

    def test_norm_and_rotation_hard_limits(self):
        self.start()
        manual, velocity = self.step(10.1, state=self.state(10.1, base_velocity=[10.,10.,10.]))
        self.assertFalse(manual)
        self.assertAlmostEqual(math.hypot(*velocity[:2]), .15)
        self.assertEqual(velocity[2], .25)

    def test_nonfinite_or_malformed_velocity_cancels(self):
        for values in ([float('nan'),0.,0.], [True,0.,0.], [0.,0.], 'bad'):
            self.setUp(); self.start()
            self.step(10.1, state=self.state(10.1, base_velocity=values))
            self.assertEqual(self.gate.cancel_reason, 'invalid_base_velocity')

    def test_restart_cancels_old_request_never_replays(self):
        self.start()
        record = self.gate.input_record(10.1, armed=True, neutral=True, sent_twist=[.1,0.,0.])
        self.gate = social.SocialArbiter('boot')
        self.gate.restore_pending(record, 11.)
        self.assertFalse(self.gate.active)
        self.assertEqual(self.gate.cancel_reason, 'teleop_restarted')
        self.assertTrue(self.gate.busy)
        self.assertEqual(self.step(11., state=self.state(11.)), (False,[0.,0.,0.]))

    def test_acknowledged_cancel_is_not_restored_as_pending_on_restart(self):
        self.start()
        self.step(10.1, b=True)
        self.step(10.2, state=self.state(10.2,'aborted'))
        record=self.gate.input_record(10.2,armed=True,neutral=True,sent_twist=[0.,0.,0.])
        replacement=social.SocialArbiter('boot')
        replacement.restore_pending(record,11.)
        self.assertFalse(replacement.busy)

    def test_cancelled_request_cannot_be_replaced_until_terminal(self):
        self.start()
        request=self.gate.request_id
        self.step(10.1,b=True)
        self.step(10.2)
        self.step(10.3,hat=(1.,0.))
        self.assertEqual(self.gate.request_id,request)
        self.assertTrue(self.gate.busy)

    def test_atomic_record_and_invalid_json(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'input.json'
            record = self.gate.input_record(1., armed=False, neutral=True, sent_twist=[0.,0.,0.])
            social.atomic_write_json(path, record)
            self.assertEqual(social.read_json(path), record)
            self.assertEqual(list(Path(folder).iterdir()), [path])
            path.write_text('{bad')
            self.assertIsNone(social.read_json(path))


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0., y=0., z=0.)
        self.angular = SimpleNamespace(x=0., y=0., z=0.)


class Publisher:
    def __init__(self): self.messages = []
    def publish(self, msg): self.messages.append(copy.deepcopy(msg))


def load_teleop():
    node_stub = type('OfflineNode', (), {'destroy_node': lambda self: True})
    stubs = {'rclpy': SimpleNamespace(ok=lambda: True), 'rclpy.node': SimpleNamespace(Node=node_stub),
             'geometry_msgs.msg': SimpleNamespace(Twist=Twist),
             'std_msgs.msg': SimpleNamespace(Float32=SimpleNamespace, Float64MultiArray=SimpleNamespace,
                                             Int32MultiArray=SimpleNamespace),
             'rclpy.qos': SimpleNamespace(DurabilityPolicy=object, HistoryPolicy=object,
                                         QoSProfile=object, ReliabilityPolicy=object)}
    spec = importlib.util.spec_from_file_location('f710_teleop_offline', HERE/'f710_teleop_node.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module


class CallbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.module = load_teleop()

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.node = self.module.F710TeleopNode.__new__(self.module.F710TeleopNode)
        n = self.node
        n._social = social.SocialArbiter('boot')
        n.social_input_path = Path(self.temp.name)/'input.json'
        n.social_state_path = Path(self.temp.name)/'state.json'
        self.axes, self.buttons = {}, {}
        n.joy = SimpleNamespace(ready_and_generation=lambda *a: (True,1),
                                get_axis=lambda i:self.axes.get(i,0.), get_button=lambda i:self.buttons.get(i,0),
                                button_level_or_press=lambda i:self.buttons.get(i,0))
        n.axis_left_x,n.axis_left_y,n.axis_right_x,n.axis_dpad_x,n.axis_dpad_y = 0,1,2,4,5
        n.btn_a,n.btn_b,n.btn_lb,n.btn_rb,n.btn_lt,n.btn_rt = 1,2,4,5,6,7
        n.deadzone=.15; n.startup_zero_cmd_sec=0.; n._t_mono_start=0.
        n.require_deadman=False
        n._last_speed_scale_heartbeat=100.; n._input_timed_out=False
        n._arming_gate=SimpleNamespace(armed=True,estop=False,update=lambda ready,g,a,b,neutral:ready and not b)
        n._handle_speed_scale_change=lambda:None
        n._maybe_log_axes=lambda _:None
        n._compute_cmd_vel=lambda:Twist()
        n._last_lift_direction=n._last_lift_speed=0; n.lift_speed=100
        n._prev_cmd_vel_active=False; n.cmd_vel_publish_always=True
        n._last_sent_twist=[0.,0.,0.]
        n._steering_feedback=None
        n.cmd_vel_pub, n.lift_pub = Publisher(), Publisher()
        n.steering_prepare_pub = Publisher()
        n.get_logger=lambda:SimpleNamespace(info=lambda *a:None,warn=lambda *a:None)

    def tick(self, t):
        with patch.object(self.module.time, 'monotonic', return_value=t):
            self.node._on_timer()

    def start(self):
        self.node.social_state_path.write_text(json.dumps(dict(
            boot_id='boot', monotonic_s=10., request_id=None, phase='aborted', stop_confirmed=True)))
        self.tick(10.)
        self.axes[5]=-1.
        self.tick(10.04)
        self.axes[5]=0.

    def state(self, t, **kw):
        record=dict(boot_id='boot',monotonic_s=t,request_id=self.node._social.request_id,
                    phase='running',base_velocity=[.1,0.,0.])
        record.update(kw)
        record.setdefault('stop_confirmed', record['phase'] in social.TERMINAL)
        self.node.social_state_path.write_text(json.dumps(record))

    def test_macro_publishes_exactly_one_velocity_and_freezes_lift(self):
        self.start(); self.state(10.08)
        before=len(self.node.cmd_vel_pub.messages)
        self.tick(10.08)
        self.assertEqual(len(self.node.cmd_vel_pub.messages),before+1)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x,.1)
        self.assertEqual(self.node.lift_pub.messages[-1].data,[0,0])
        record=json.loads(self.node.social_input_path.read_text())
        self.assertEqual(record['sent_twist'],[.1,0.,0.])
        self.assertTrue(record['active'])

    def tick_with_state_published_during_read(self, timer_start, state_stamp, read_complete):
        clock = [timer_start]
        real_read_json = self.module.read_json
        def publish_then_read(path):
            # A separate coordinator replaces the file after this tick began.
            self.state(state_stamp)
            clock[0] = read_complete
            return real_read_json(path)
        with patch.object(self.module.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(self.module, 'read_json', side_effect=publish_then_read):
            self.node._on_timer_checked()

    def test_timer_accepts_fresh_state_published_after_tick_started(self):
        self.start(); self.state(10.06); self.tick(10.06)
        self.assertTrue(self.node._social.seen_state)
        self.tick_with_state_published_during_read(10.08, 10.081, 10.082)
        self.assertTrue(self.node._social.active)
        self.assertIsNone(self.node._social.cancel_reason)
        self.assertEqual(self.node._last_sent_twist, [.1, 0., 0.])
        self.assertTrue(json.loads(self.node.social_input_path.read_text())['active'])

    def test_timer_rejects_genuine_future_and_expired_state_at_read_completion(self):
        for timer_start, state_stamp, read_complete in ((10.08, 10.083, 10.082),
                                                        (10.12, 10.10, 10.351)):
            with self.subTest(state_stamp=state_stamp, read_complete=read_complete):
                self.setUp(); self.start(); self.state(10.06); self.tick(10.06)
                self.tick_with_state_published_during_read(timer_start, state_stamp, read_complete)
                self.assertFalse(self.node._social.active)
                self.assertEqual(self.node._social.cancel_reason, 'coordinator_state_invalid_or_stale')
                self.assertEqual(self.node._last_sent_twist, [0., 0., 0.])
                self.assertFalse(json.loads(self.node.social_input_path.read_text())['active'])

    def test_offline_coordinator_does_not_create_pending_input_or_block_manual_sticks(self):
        def manual():
            twist = Twist()
            twist.linear.x = .04
            return twist
        self.node._compute_cmd_vel = manual
        self.tick(10.)
        self.axes[5] = 1.
        self.tick(10.04)
        record = json.loads(self.node.social_input_path.read_text())
        self.assertIsNone(record['request_id'])
        self.assertFalse(record['active'] or record['awaiting_terminal'])
        self.assertEqual(record['sent_twist'], [.04, 0., 0.])
        self.state(10.08, phase='aborted', stop_confirmed=True, request_id='previous-id')
        self.tick(10.08)
        self.assertFalse(self.node._social.active)
        self.axes[5] = 0.
        self.tick(10.12)
        self.axes[5] = 1.
        self.tick(10.16)
        self.assertTrue(self.node._social.active)
        self.assertEqual(self.node._last_sent_twist, [0., 0., 0.])

    def test_shoulder_and_unused_right_vertical_stick_cancel_before_output(self):
        for kind in ('shoulder','right_y'):
            self.setUp(); self.start(); self.state(10.08)
            if kind=='shoulder': self.buttons[5]=1
            else: self.axes[3]=.8
            self.tick(10.08)
            self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x,0.)
            self.assertEqual(self.node.lift_pub.messages[-1].data,[0,0])
            self.assertFalse(self.node._social.active)

    def test_exception_stops_and_publishes_cancel(self):
        self.start()
        with patch.object(self.node, '_on_timer_checked', side_effect=RuntimeError('test')):
            with self.assertRaises(RuntimeError): self.tick(10.08)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x,0.)
        record=json.loads(self.node.social_input_path.read_text())
        self.assertFalse(record['active']); self.assertFalse(record['armed'])
        self.assertEqual(record['cancel_reason'],'teleop_exception')

    def test_feature_disabled_does_not_read_or_write_ipc(self):
        self.node._social=None
        with patch.object(self.module,'read_json',side_effect=AssertionError('unexpected IPC')):
            self.tick(10.)
        self.assertFalse(self.node.social_input_path.exists())
        self.assertEqual(len(self.node.cmd_vel_pub.messages),1)

    def test_manual_output_resumes_only_after_terminal_ack(self):
        self.start(); self.state(10.08)
        def manual():
            twist=Twist(); twist.linear.x=.04
            return twist
        self.node._compute_cmd_vel=manual
        self.axes[1]=-.8
        self.tick(10.08)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x,0.)
        self.state(10.12)
        self.tick(10.12)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x,0.)
        self.state(10.16,phase='aborted')
        self.tick(10.16)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x,0.)
        self.tick(10.20)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x,.04)

    def test_usb_disconnect_immediately_zeroes_and_cancels(self):
        self.start(); self.state(10.08)
        self.node.joy.ready_and_generation=lambda *args:(False,1)
        self.tick(10.08)
        record=json.loads(self.node.social_input_path.read_text())
        self.assertFalse(record['active']); self.assertFalse(record['armed'])
        self.assertEqual(record['sent_twist'],[0.,0.,0.])
        self.assertEqual(record['cancel_reason'],'joystick_disconnected')

    def test_preparation_publishes_only_steering_heading_and_zero_twist(self):
        self.start(); self.state(10.08, phase='preparing', steering_prepare_heading=-math.pi/2,
                                 base_velocity=[.1, 0., 0.])
        before = len(self.node.cmd_vel_pub.messages)
        self.tick(10.08)
        self.assertEqual(len(self.node.cmd_vel_pub.messages), before+1)
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [1., -math.pi/2])
        self.assertEqual(self.node._last_sent_twist, [0., 0., 0.])
        self.state(10.12, phase='preparing')
        self.tick(10.12)
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [0., 0.])
        self.assertEqual(self.node._last_sent_twist, [0., 0., 0.])

    def test_b_override_stale_and_exception_cancel_preparation(self):
        for event in ('b', 'stick', 'stale', 'exception'):
            with self.subTest(event=event):
                self.setUp(); self.start()
                self.state(10.08, phase='preparing', steering_prepare_heading=.5)
                self.tick(10.08)
                self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [1., .5])
                if event == 'exception':
                    with patch.object(self.node, '_on_timer_checked', side_effect=RuntimeError('injected')):
                        with self.assertRaises(RuntimeError): self.tick(10.12)
                else:
                    if event == 'b': self.buttons[2] = 1
                    elif event == 'stick': self.axes[1] = .8
                    self.tick(10.40 if event == 'stale' else 10.12)
                self.assertIsNone(self.node._social.prepare_heading)
                self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [0., 0.])
                self.assertEqual(self.node._last_sent_twist, [0., 0., 0.])

    def test_steering_feedback_preserves_receive_time_and_reports_actual_age(self):
        self.start()
        with patch.object(self.module.time, 'monotonic', return_value=10.1):
            self.node._on_steering_prepare_status(SimpleNamespace(data=array('d', [1., 1., .5, .01, .04, 9.8])))
        self.tick(10.14)
        feedback = json.loads(self.node.social_input_path.read_text())['steering_feedback']
        self.assertEqual(feedback, {'active': True, 'ready': True, 'heading': .5,
                                   'max_error': .01, 'feedback_age': .04, 'source_monotonic_s': 9.8,
                                   'received_monotonic_s': 10.1})
        self.tick(10.18)
        self.assertEqual(json.loads(self.node.social_input_path.read_text())['steering_feedback'], feedback)

    def test_invalid_steering_feedback_clears_previous_valid_feedback(self):
        invalid = (None, '1,1,0,0,0,10', [1, 1, 0, 0], [1, 1, 0, 0, 0],
                   [1, 1, 0, 0, 0, 10, 0],
                   [True, 1, 0, 0, 0, 10], [1, 2, 0, 0, 0, 10], [2, 0, 0, 0, 0, 10],
                   [0, 1, 0, 0, 0, 10], [1, 1, math.nan, 0, 0, 10], [1, 1, 0, math.inf, 0, 10],
                   [1, 1, 0, 0, -1, 10], [1, 1, 0, -1, 0, 10], [1, 1, math.pi+.1, 0, 0, 10],
                   [1, 1, 0, '0', 0, 10], [1, 1, 0, 0, 0, math.nan],
                   [1, 1, 0, 0, 0, math.inf], [1, 1, 0, 0, 0, True])
        for data in invalid:
            with self.subTest(data=data):
                self.node._on_steering_prepare_status(SimpleNamespace(data=[1., 1., 0., .01, .04, 10.]))
                self.assertIsNotNone(self.node._steering_feedback)
                self.node._on_steering_prepare_status(SimpleNamespace(data=data))
                self.assertIsNone(self.node._steering_feedback)

    def test_shutdown_cancels_steering_preparation_and_publishes_zero_twist(self):
        self.start(); self.state(10.08, phase='preparing', steering_prepare_heading=.5)
        self.tick(10.08)
        stopped = []
        self.node.joy.stop = lambda: stopped.append(True)
        self.assertTrue(self.node.destroy_node())
        self.assertEqual(stopped, [True])
        self.assertIsNone(self.node._social.prepare_heading)
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [0., 0.])
        self.assertEqual(self.node._last_sent_twist, [0., 0., 0.])
        self.assertFalse(json.loads(self.node.social_input_path.read_text())['active'])


class JoystickPressTests(unittest.TestCase):
    """Real js-event decoding and arming gate, without starting a reader thread."""
    @classmethod
    def setUpClass(cls): cls.module = load_teleop()

    def setUp(self):
        CallbackTests.setUp(self)
        self.node._social = None
        self.reader = self.module.LinuxJoystickReader('/not-a-real-device')
        self.node.joy = self.reader
        self.node._arming_gate = self.module.ArmingGate()
        def manual():
            twist = Twist()
            twist.linear.x = .04
            return twist
        self.node._compute_cmd_vel = manual
        self.initialize()

    tick = CallbackTests.tick

    def event(self, number, value, at, initial=False, axis=False):
        etype = self.module.JS_EVENT_AXIS if axis else self.module.JS_EVENT_BUTTON
        if initial:
            etype |= self.module.JS_EVENT_INIT
        frame = struct.pack('IhBB', round(at*1000), value, etype, number)
        with patch.object(self.module.time, 'monotonic', return_value=at):
            self.reader._ingest_event(frame)

    def initialize(self, a=0, b=0):
        self.reader._clear_input()
        with self.reader._lock:
            self.reader._connected = True
            self.reader._generation += 1
        for axis in range(6):
            self.event(axis, 0, 9., initial=True, axis=True)
        for button in (1, 2, 4, 5, 6, 7):
            self.event(button, a if button == 1 else b if button == 2 else 0, 9., initial=True)

    def neutral_ticks(self):
        self.tick(10.)
        self.tick(10.04)

    def short_press(self, button, start=10.05):
        self.event(button, 1, start)
        self.event(button, 0, start+.020)

    def test_20ms_a_arms_and_20ms_b_locks_between_40ms_timer_ticks(self):
        self.neutral_ticks()
        self.short_press(1)
        self.assertEqual(self.reader.get_button(1), 0)
        self.tick(10.08)
        self.assertTrue(self.node._arming_gate.armed)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x, 0.)
        self.tick(10.12)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x, .04)
        self.short_press(2, 10.13)
        self.tick(10.16)
        self.assertFalse(self.node._arming_gate.armed)
        self.assertTrue(self.node._arming_gate.estop)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x, 0.)
        self.tick(10.20)
        self.assertFalse(self.node._arming_gate.armed)

    def test_b_wins_when_both_short_presses_arrive_in_one_tick(self):
        self.neutral_ticks()
        self.short_press(1)
        self.short_press(2)
        self.tick(10.08)
        self.assertFalse(self.node._arming_gate.armed)
        self.assertTrue(self.node._arming_gate.estop)
        self.tick(10.12)
        self.assertFalse(self.node._arming_gate.armed)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x, 0.)

    def test_latched_edges_are_consumed_once_and_ordinary_buttons_are_level_only(self):
        for button in (1, 2):
            self.short_press(button)
            self.assertEqual(self.reader.button_level_or_press(button), 1)
            self.assertEqual(self.reader.button_level_or_press(button), 0)
        self.short_press(4)
        self.assertEqual(self.reader.button_level_or_press(4), 0)
        self.event(1, 1, 11.)
        self.assertEqual(self.reader.button_level_or_press(1), 1)
        self.event(1, 1, 11.01)  # Duplicate held level is not a second rising edge.
        self.event(1, 0, 11.02)
        self.assertEqual(self.reader.button_level_or_press(1), 0)

    def test_init_held_a_never_arms_or_creates_a_pending_press(self):
        self.initialize(a=1)
        for tick in (10., 10.04, 10.08, 10.12):
            self.tick(tick)
            self.assertFalse(self.node._arming_gate.armed)
            self.assertFalse(self.reader._pending_button_presses)
        self.event(1, 0, 10.13)
        self.tick(10.16)
        self.assertFalse(self.node._arming_gate.armed)
        self.short_press(1, 10.17)
        self.tick(10.20)
        self.assertTrue(self.node._arming_gate.armed)

    def test_init_press_and_release_without_real_press_has_no_edge(self):
        for button in (1, 2):
            self.event(button, 1, 10., initial=True)
            self.event(button, 0, 10.02, initial=True)
            self.assertEqual(self.reader.button_level_or_press(button), 0)

    def test_disconnect_discards_both_pending_edges_and_reconnect_cannot_replay(self):
        self.neutral_ticks()
        self.short_press(1)
        self.short_press(2)
        old_generation = self.reader._generation
        self.initialize()
        self.assertEqual(self.reader._generation, old_generation+1)
        self.assertEqual(self.reader.button_level_or_press(1), 0)
        self.assertEqual(self.reader.button_level_or_press(2), 0)
        self.tick(10.08)
        self.tick(10.12)
        self.assertFalse(self.node._arming_gate.armed)
        self.short_press(1, 10.13)
        self.tick(10.16)
        self.assertTrue(self.node._arming_gate.armed)

    def test_deadman_uses_real_a_level_and_never_extends_a_released_short_press(self):
        self.node.require_deadman = True
        self.node._arming_gate = self.module.ArmingGate(require_deadman=True)
        self.neutral_ticks()
        self.short_press(1)
        self.tick(10.08)
        self.assertFalse(self.node._arming_gate.armed)
        self.event(1, 1, 10.09)
        self.tick(10.12)
        self.assertTrue(self.node._arming_gate.armed)
        self.tick(10.16)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x, .04)
        self.event(1, 0, 10.17)
        self.short_press(1, 10.18)
        self.tick(10.24)
        self.assertEqual(self.reader.get_button(1), 0)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x, 0.)
        self.event(1, 1, 10.25)
        self.short_press(2, 10.25)
        self.tick(10.28)
        self.assertFalse(self.node._arming_gate.armed)
        self.assertEqual(self.node.cmd_vel_pub.messages[-1].linear.x, 0.)

    def test_custom_a_b_indices_latch_only_the_configured_buttons(self):
        self.reader = self.module.LinuxJoystickReader('/not-a-real-device', press_button_indices=(0, 3))
        for button in (0, 1, 2, 3):
            self.short_press(button)
            self.assertEqual(self.reader.button_level_or_press(button), int(button in (0, 3)))


if __name__ == '__main__':
    unittest.main()
