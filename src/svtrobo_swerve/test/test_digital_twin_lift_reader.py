"""Pure lift-state, fake ROS and temporary-file lifecycle checks only."""
from contextlib import ExitStack
import fcntl
import json
import math
from pathlib import Path
import socket
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import digital_twin_lift_reader as bridge
import digital_twin_state as twin


class LiftStateTests(unittest.TestCase):
    def state(self):
        return bridge.LiftState('boot', 'session', .5)

    def test_missing_message_is_unknown_not_zero_height(self):
        data = self.state().snapshot(1_000_000_000)
        self.assertFalse(data['valid'])
        self.assertIsNone(data['raw_motor_turns'])
        self.assertIsNone(data['height_m'])
        self.assertIsNone(data['received_monotonic_ns'])
        self.assertFalse(data['hardware_timestamp_known'])

    def test_preserves_raw_turns_without_converting_to_metres(self):
        state = self.state()
        self.assertTrue(state.ingest(-23.45, 1_000_000_000, 1_700_000_000_000_000_000))
        data = state.snapshot(1_100_000_000)
        self.assertTrue(data['valid'])
        self.assertEqual(data['raw_motor_turns'], -23.45)
        self.assertEqual(data['source_message_type'], 'std_msgs/msg/Float64')
        self.assertEqual(data['monotonic_ns'], 1_000_000_000)
        self.assertEqual(data['published_monotonic_ns'], 1_100_000_000)
        self.assertFalse(data['height_calibrated'])
        self.assertFalse(data['hardware_freshness_verified'])
        self.assertIsNone(data['metres_per_motor_turn'])
        self.assertIsNone(data['height_m'])

    def test_republishing_does_not_extend_ros_receipt_freshness(self):
        state = self.state(); state.ingest(0., 1_000_000_000, 2_000_000_000)
        first, later = state.snapshot(1_100_000_000), state.snapshot(1_600_000_000)
        self.assertTrue(first['valid'])
        self.assertFalse(later['valid'])
        self.assertEqual(later['reason'], 'stale_or_future_ros_message')
        self.assertEqual(first['monotonic_ns'], later['monotonic_ns'])
        self.assertEqual(later['raw_motor_turns'], 0.)

    def test_same_value_with_new_callback_is_a_new_receipt_not_motion_proof(self):
        state=self.state(); state.ingest(1.23, 1_000_000_000, 2_000_000_000)
        state.ingest(1.23, 2_000_000_000, 3_000_000_000)
        data=state.snapshot(2_010_000_000)
        self.assertTrue(data['valid'])
        self.assertEqual(data['sequence'], 2)
        self.assertEqual(data['raw_motor_turns'], 1.23)
        self.assertFalse(data['hardware_freshness_verified'])

    def test_nonfinite_messages_invalidate_instead_of_reusing_previous_value(self):
        for value in (math.nan, math.inf, -math.inf, True, '3', 10**1000):
            with self.subTest(value=str(value)[:30]):
                state=self.state(); state.ingest(4., 1, 1)
                self.assertFalse(state.ingest(value, 2, 2))
                data=state.snapshot(3)
                self.assertFalse(data['valid'])
                self.assertIsNone(data['raw_motor_turns'])
                json.dumps(data, allow_nan=False)

    def test_reversed_future_and_stopped_states_are_invalid(self):
        state=self.state(); state.ingest(4., 2_000_000_000, 3_000_000_000)
        self.assertFalse(state.snapshot(1_000_000_000)['valid'])
        self.assertFalse(state.ingest(5., 1_000_000_000, 3_100_000_000))
        self.assertFalse(state.snapshot(2_100_000_000)['valid'])
        state.ingest(4., 3_000_000_000, 4_000_000_000)
        data=state.snapshot(3_100_000_000,online=False)
        self.assertFalse(data['valid']); self.assertFalse(data['online'])
        self.assertEqual(data['reason'],'lift_reader_stopped')


class LiftRosTests(unittest.TestCase):
    def setUp(self):
        stack=ExitStack(); self.addCleanup(stack.close)
        stack.enter_context(patch.object(socket,'socket',side_effect=AssertionError('No hardware/network')))
        self.node=Mock(); self.ros=ModuleType('rclpy')
        self.ros.init=Mock(); self.ros.create_node=Mock(return_value=self.node)
        self.ros.try_shutdown=Mock(); self.ros.shutdown=Mock(side_effect=AssertionError('Use try_shutdown'))
        self.ros.spin_once=Mock(); self.ros.ok=Mock(return_value=True)
        signals=ModuleType('rclpy.signals'); self.no_handlers=object()
        signals.SignalHandlerOptions=SimpleNamespace(NO=self.no_handlers)
        messages=ModuleType('std_msgs.msg'); messages.Float64=type('Float64',(),{})
        stack.enter_context(patch.dict(sys.modules,{'rclpy':self.ros,'rclpy.signals':signals,
                                                    'std_msgs':ModuleType('std_msgs'),'std_msgs.msg':messages}))

    def test_subscription_only_and_process_keeps_signal_ownership(self):
        state=bridge.LiftState('b','s'); subscriber=bridge.RosLiftInput(state,lambda:100,lambda:200)
        self.ros.init.assert_called_once_with(args=[],signal_handler_options=self.no_handlers)
        self.assertEqual(self.node.create_subscription.call_args.args[1],bridge.TOPIC)
        self.node.create_publisher.assert_not_called()
        subscriber.on_message(SimpleNamespace(data=1.25))
        self.assertEqual(state.snapshot(110)['raw_motor_turns'],1.25)
        subscriber.poll(); self.ros.spin_once.assert_called_once_with(self.node,timeout_sec=.05)
        subscriber.close(); subscriber.close()
        self.node.destroy_node.assert_called_once_with(); self.ros.try_shutdown.assert_called_once_with()

    def test_partial_subscription_setup_cleans_context(self):
        self.node.create_subscription.side_effect=RuntimeError('subscribe failed')
        with self.assertRaisesRegex(RuntimeError,'subscribe failed'):
            bridge.RosLiftInput(bridge.LiftState('b','s'))
        self.node.destroy_node.assert_called_once_with(); self.ros.try_shutdown.assert_called_once_with()

    def test_node_destroy_error_still_shuts_context_once(self):
        reader=bridge.RosLiftInput(bridge.LiftState('b','s'))
        self.node.destroy_node.side_effect=RuntimeError('destroy failed')
        with self.assertRaisesRegex(RuntimeError,'destroy failed'):reader.close()
        reader.close()
        self.node.destroy_node.assert_called_once_with();self.ros.try_shutdown.assert_called_once_with()

    def test_failed_context_shutdown_can_be_retried_without_redestroy(self):
        reader=bridge.RosLiftInput(bridge.LiftState('b','s'))
        self.ros.try_shutdown.side_effect=[RuntimeError('shutdown failed'),None]
        with self.assertRaisesRegex(RuntimeError,'shutdown failed'):reader.close()
        reader.close()
        self.node.destroy_node.assert_called_once_with();self.assertEqual(self.ros.try_shutdown.call_count,2)


class LiftTwinBridgeTests(unittest.TestCase):
    def setUp(self):
        self.now=1_000_000_000
        state=bridge.LiftState('boot','lift-session')
        state.ingest(12.34,self.now-100_000_000,2_000_000_000)
        self.document=state.snapshot(self.now)
        self.mapping={'joints':[{'model_joint':'lift_joint','preview_enabled':True,
                       'feedback':{'kind':'ros_scalar','topic':bridge.TOPIC}}]}

    def build(self,document=None):
        return twin.build_snapshot({} if document is None else {'lift':document},
                                   'boot',self.now,self.mapping)

    def test_fresh_raw_turns_are_visible_but_height_never_mapped(self):
        result=self.build(self.document);lift=result['modalities']['lift']
        self.assertTrue(lift['valid'])
        self.assertEqual(lift['raw_motor_turns'],12.34)
        self.assertIsNone(lift['height_m'])
        self.assertFalse(lift['hardware_freshness_verified'])
        self.assertFalse(lift['hardware_timestamp_known'])
        self.assertNotIn('lift_joint',result['joint_positions_rad_m'])
        self.assertIn('lift_joint',result['withheld_joints'])
        self.assertEqual(set(result['modalities']), {
            'upper_body', 'wheel_odometry', 'wheel_imu_odometry', 'zed_imu',
            'zed', 'zed_depth', 'thermal', 'distance', 'lift'})

    def test_missing_lift_remains_explicitly_unknown(self):
        lift=self.build()['modalities']['lift']
        self.assertFalse(lift['valid'])
        self.assertEqual(lift['reason'],'lift_file_bridge_missing_height_uncalibrated')
        self.assertIsNone(lift['raw_motor_turns'])

    def test_new_header_cannot_renew_stale_ros_receipt(self):
        self.document['monotonic_ns']=self.now
        self.document['received_monotonic_ns']=self.now-600_000_000
        lift=self.build(self.document)['modalities']['lift']
        self.assertFalse(lift['valid'])
        self.assertEqual(lift['reason'],'stale_or_future_lift_ros_receipt')

    def test_invalid_raw_unit_boot_or_calibration_claim_is_withheld(self):
        for change in ({'valid':False},{'online':False},{'raw_motor_turns':True},
                       {'raw_motor_turns':math.nan},{'boot_id':'old'},{'raw_unit':'m'},
                       {'source_topic':'/other'},{'source_message_type':'Float32'},
                       {'ros_receive_fresh':False},{'height_m':.2},{'height_calibrated':True}):
            with self.subTest(change=change):
                document=dict(self.document,**change)
                result=self.build(document);lift=result['modalities']['lift']
                self.assertFalse(lift['valid'])
                self.assertIsNone(lift['raw_motor_turns'])
                self.assertIsNone(lift['height_m'])
                self.assertNotIn('lift_joint',result['joint_positions_rad_m'])
                json.dumps(result,allow_nan=False)

    def test_optional_file_reader_loads_lift_json(self):
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory);mapping=folder/'mapping.json'
            mapping.write_text(json.dumps(self.mapping))
            (folder/'lift.json').write_text(json.dumps(self.document))
            result=twin.read_snapshot(folder,mapping,boot_id='boot',now_ns=self.now)
            self.assertTrue(result['modalities']['lift']['valid'])
            self.assertNotIn('lift',result['file_read_errors'])


class LiftProcessTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.output=Path(self.temp.name)/'lift.json'
        guard=patch.object(socket,'socket',side_effect=AssertionError('No hardware/network'))
        guard.start();self.addCleanup(guard.stop)

    def reader_factory(self,state):
        self.reader=Mock()
        self.reader.is_running.side_effect=[True,False]
        self.reader.poll.side_effect=lambda:state.ingest(12.34,100,200)
        return self.reader

    def test_bounded_run_writes_stopped_state_and_closes(self):
        bridge.run_reader(self.output,1,ros_factory=self.reader_factory,clock_ns=lambda:150,
                          stop_requested=lambda:False,boot_id='boot',session_id='session')
        data=json.loads(self.output.read_text())
        self.assertFalse(data['online']);self.assertFalse(data['valid'])
        self.assertEqual(data['raw_motor_turns'],12.34)
        self.reader.close.assert_called_once_with()
        self.assertNotIn(b'\r',self.output.read_bytes())

    def test_lock_is_acquired_before_any_ros_initialization(self):
        factory=Mock(side_effect=AssertionError('Must not init ROS'))
        with self.output.with_suffix('.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            with self.assertRaisesRegex(RuntimeError,'Another lift bridge'):
                bridge.run_reader(self.output,ros_factory=factory)
        factory.assert_not_called()

    def test_final_write_failure_releases_ros_and_file_lock(self):
        def writer(path,data):
            if not data['online']:raise OSError('final write')
        with self.assertRaisesRegex(OSError,'final write'):
            bridge.run_reader(self.output,1,ros_factory=self.reader_factory,writer=writer,
                              clock_ns=lambda:150,stop_requested=lambda:False)
        self.reader.close.assert_called_once_with()
        with self.output.with_suffix('.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)

    def test_stop_signal_prevents_poll_and_persists_offline(self):
        factory=lambda state:Mock()
        bridge.run_reader(self.output,1,ros_factory=factory,clock_ns=lambda:150,
                          stop_requested=lambda:True)
        self.assertEqual(json.loads(self.output.read_text())['reason'],'lift_reader_stopped')


if __name__=='__main__':
    unittest.main()
