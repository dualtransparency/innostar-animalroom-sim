"""Wheel-odometry runtime boundaries, using files/fake clocks and fake ROS only."""
import ast
import json
from pathlib import Path
import socket
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import wheel_odometry as runtime


REQUEST = '00000000-0000-4000-8000-000000000001'
NEXT_REQUEST = '00000001-0000-4000-8000-000000000002'


def sample(t, **changes):
    result = dict(boot_id='boot', session_id='session', calibration_id='config',
                  monotonic_s=t, sample_time_s=t, x_m=0., y_m=0., yaw_rad=0., path_m=0.,
                  vx_m_s=0., vy_m_s=0., wz_rad_s=0., valid=True, reason='integrated',
                  gap_count=0, coverage_complete=True, residual_rms_m_s=0.,
                  wheel_speed_m_s=[0.]*4, steering_rad=[0.]*4, feedback={'valid': True})
    result.update(changes)
    return result


def request(t, request_id=REQUEST, command=(.5, 0., 0.)):
    return dict(request_id=request_id, direction='up', active=True, armed=True,
                monotonic_s=t, sent_twist=list(command))


def idle(t):
    return dict(boot_id=runtime.ipc.BOOT, monotonic_s=t, request_id=None,
                direction=None, active=False, armed=False, sent_twist=[0., 0., 0.])


def terminal(request_id=REQUEST, **changes):
    result = dict(request_id=request_id, phase='finished', stop_confirmed=True,
                  result={'completed': True, 'error': None})
    result.update(changes)
    return result


class RuntimeTrialTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = Path(temporary.name)
        self.clock = [100.]
        clock = patch.object(runtime.time, 'monotonic', side_effect=lambda: self.clock[0])
        clock.start()
        self.addCleanup(clock.stop)
        sockets = patch.object(socket, 'socket', side_effect=AssertionError('No hardware/network sockets'))
        sockets.start()
        self.addCleanup(sockets.stop)
        self.recorder = runtime.TrialRecorder(self.folder, {'translation_scale': 1., 'calibration_id': 'config'})
        self.addCleanup(lambda: self.recorder.finish(reason='offline_test_end'))

    def observe(self, t, req, state=None, **changes):
        self.clock[0] = t
        self.recorder.observe(req, state, sample(t, **changes))

    def result(self):
        return json.loads(Path(self.recorder.last_trial['path']).read_text())

    def test_complete_action_keeps_stationary_sample_times_and_real_delta(self):
        self.observe(100., idle(100.))
        # Both pre-motion and post-motion stationary windows exceed the maximum
        # data gap: dropping zero-displacement samples would make this invalid.
        for index in range(13):
            t = 100.1+index*.1
            x = min(.1, max(0., (index-4)*.05))
            self.observe(t, request(t), terminal() if index == 12 else None, x_m=x, path_m=x)
        result = self.result()
        self.assertTrue(result['quality']['valid'], result['quality'])
        self.assertEqual(result['quality']['sample_count'], 13)
        self.assertLessEqual(result['quality']['max_sample_gap_s'], .100001)
        self.assertAlmostEqual(result['estimated']['dx_m'], .1)
        self.assertAlmostEqual(result['estimated']['path_m'], .1)
        self.assertAlmostEqual(result['command_error']['dx_m'], -.2)
        self.assertAlmostEqual(result['commanded']['dx_m'], .6)
        self.assertTrue(result['control_completed'])
        self.assertTrue(result['control_stop_confirmed'])
        folder = Path(self.recorder.last_trial['path']).parent
        stream = [json.loads(line) for line in (folder/'samples.jsonl').read_text().splitlines()]
        self.assertEqual(len(stream), 13)
        self.assertEqual(stream[0]['odom']['x_m'], stream[4]['odom']['x_m'])
        self.assertGreater(stream[4]['odom']['sample_time_s'], stream[0]['odom']['sample_time_s'])

    def test_starting_mid_action_does_not_replay_or_invent_missing_start(self):
        self.observe(100., request(100.), x_m=.2, path_m=.2)
        self.observe(100.1, request(100.1), terminal(), x_m=.3, path_m=.3)
        self.assertIsNone(self.recorder.active)
        self.assertIsNone(self.recorder.last_trial)
        self.assertEqual(list(self.folder.iterdir()), [])
        self.observe(100.2, request(100.2, NEXT_REQUEST), x_m=.3, path_m=.3)
        self.observe(100.3, request(100.3, NEXT_REQUEST), terminal(NEXT_REQUEST), x_m=.4, path_m=.4)
        self.assertEqual(self.result()['request_id'], NEXT_REQUEST)
        self.assertAlmostEqual(self.result()['estimated']['dx_m'], .1)

    def test_missing_startup_then_active_skips_partial_action_but_records_next_request(self):
        self.observe(100., None)
        self.observe(100.1, None, terminal())
        self.assertFalse(self.recorder.initialized)
        self.assertIsNone(self.recorder.active)
        self.observe(100.2, request(100.2), x_m=.2, path_m=.2)
        self.assertTrue(self.recorder.initialized)
        self.assertIn(REQUEST, self.recorder.seen)
        self.assertIsNone(self.recorder.active)
        self.observe(100.3, request(100.3), terminal(), x_m=.3, path_m=.3)
        self.assertIsNone(self.recorder.last_trial)
        self.assertEqual(list(self.folder.iterdir()), [])
        self.observe(100.4, request(100.4, NEXT_REQUEST), x_m=.3, path_m=.3)
        self.observe(100.5, request(100.5, NEXT_REQUEST), terminal(NEXT_REQUEST), x_m=.4, path_m=.4)
        result = self.result()
        self.assertEqual(result['request_id'], NEXT_REQUEST)
        self.assertTrue(result['quality']['valid'])
        self.assertAlmostEqual(result['estimated']['dx_m'], .1)

    def test_same_timestamp_session_change_is_retained_and_invalidates_trial(self):
        self.observe(100., idle(100.))
        self.observe(100.1, request(100.1))
        self.recorder.observe(request(100.1), None, sample(100.1, session_id='replacement'))
        self.observe(100.2, request(100.2), terminal())
        result = self.result()
        self.assertFalse(result['quality']['valid'])
        self.assertIn('changed_session_id', result['quality']['reasons'])
        self.assertIsNone(result['estimated'])

    def test_same_timestamp_changed_pose_is_not_discarded_as_cached_duplicate(self):
        self.observe(100., idle(100.))
        self.observe(100.1, request(100.1))
        self.recorder.observe(request(100.1), None, sample(100.1, x_m=.1, path_m=.1))
        self.observe(100.2, request(100.2), terminal(), x_m=.1, path_m=.1)
        self.assertIn('changed_pose_at_same_sample_time', self.result()['quality']['reasons'])

    def test_gap_and_invalid_samples_are_preserved_even_after_feedback_recovers(self):
        self.observe(100., idle(100.))
        self.observe(100.1, request(100.1))
        self.observe(100.2, request(100.2), valid=False, reason='feedback_stale', gap_count=1,
                     coverage_complete=False)
        self.observe(100.3, request(100.3), terminal(), gap_count=1, coverage_complete=False)
        result = self.result()
        self.assertFalse(result['quality']['valid'])
        self.assertEqual(result['quality']['sample_count'], 3)
        self.assertIn('invalid_feedback', result['quality']['reasons'])
        self.assertIn('gap_count_changed', result['quality']['reasons'])

    def test_previous_global_gap_does_not_invalidate_fresh_complete_action(self):
        self.observe(100., idle(100.), gap_count=2, coverage_complete=False)
        self.observe(100.1, request(100.1), gap_count=2, coverage_complete=False)
        self.observe(100.2, request(100.2), terminal(), gap_count=2, coverage_complete=False)
        self.assertTrue(self.result()['quality']['valid'])

    def test_control_failure_or_missing_terminal_cannot_make_complete_measurement(self):
        self.observe(100., idle(100.))
        self.observe(100.1, request(100.1))
        self.observe(100.2, request(100.2), terminal(phase='aborted', result={'completed': False}))
        self.assertFalse(self.result()['quality']['valid'])
        self.assertFalse(self.result()['control_completed'])
        self.observe(100.3, request(100.3, NEXT_REQUEST))
        self.observe(102.4, None)
        self.assertFalse(self.result()['quality']['valid'])
        self.assertEqual(self.result()['recorder_error'], 'control_input_missing_or_changed')

    def test_command_reference_cannot_change_feedback_estimate(self):
        self.observe(100., idle(100.))
        estimates, commands = [], []
        for index, (identity, velocity) in enumerate(((REQUEST, 0.), (NEXT_REQUEST, 100.))):
            base = 100.1+index
            self.observe(base, request(base, identity, (velocity, 0., 1.)))
            self.observe(base+.1, request(base+.1, identity, (velocity, 0., 1.)),
                         terminal(identity), x_m=.1, path_m=.1)
            result = self.result()
            estimates.append(result['estimated'])
            commands.append(result['commanded'])
        self.assertEqual(estimates[0], estimates[1])
        self.assertNotEqual(commands[0]['dx_m'], commands[1]['dx_m'])
        self.assertNotEqual(estimates[1]['dyaw_rad'], commands[1]['dyaw_rad'])

    def test_ground_scale_changes_translation_only_and_retains_original_feedback(self):
        original = sample(100., x_m=.2, y_m=-.1, path_m=.25, yaw_rad=.3,
                          vx_m_s=.08, vy_m_s=-.01, wz_rad_s=.02,
                          wheel_speed_m_s=[.1, .12, .08, .11], steering_rad=[.1]*4)
        snapshot = runtime.scaled_snapshot(original, 1.2)
        for key in ('x_m', 'y_m', 'path_m', 'vx_m_s', 'vy_m_s'):
            self.assertAlmostEqual(snapshot[key], original[key]*1.2)
            self.assertEqual(snapshot['raw_estimate'][key], original[key])
        for key in ('yaw_rad', 'wz_rad_s', 'wheel_speed_m_s', 'steering_rad',
                    'sample_time_s', 'residual_rms_m_s'):
            self.assertEqual(snapshot[key], original[key])
        self.assertNotIn('raw_estimate', original)
        snapshot['wheel_speed_m_s'][0] = 999.
        self.assertEqual(original['wheel_speed_m_s'][0], .1)


class FakeOdometry:
    def __init__(self):
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id='')
        self.child_frame_id = ''
        self.pose = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=0.),
                                   orientation=SimpleNamespace(x=0., y=0., z=0., w=0.)), covariance=[0.]*36)
        self.twist = SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0., y=0., z=0.),
                                    angular=SimpleNamespace(x=0., y=0., z=0.)), covariance=[0.]*36)


class RosOutputTests(unittest.TestCase):
    def setUp(self):
        self.monotonic, self.ros_ns, self.publishers = 100., 1_000_000_000_000, {}
        self.node = Mock()
        self.node.create_publisher.side_effect = self.publisher
        self.node.get_clock.return_value.now.side_effect = lambda: SimpleNamespace(nanoseconds=self.ros_ns)
        self.ros = ModuleType('rclpy')
        self.ros.init, self.ros.shutdown, self.ros.spin_once = Mock(), Mock(), Mock()
        self.ros.try_shutdown = Mock()
        self.ros.create_node = Mock(return_value=self.node)
        signals = ModuleType('rclpy.signals')
        signals.SignalHandlerOptions = SimpleNamespace(NO=0)
        modules = {'rclpy': self.ros, 'rclpy.signals': signals}
        for package, name, cls in [('nav_msgs', 'Odometry', FakeOdometry),
                                   ('std_msgs', 'String', lambda: SimpleNamespace(data=''))]:
            modules[package] = ModuleType(package)
            messages = modules[package+'.msg'] = ModuleType(package+'.msg')
            setattr(messages, name, cls)
        patched = patch.dict(sys.modules, modules)
        patched.start()
        self.addCleanup(patched.stop)
        clock = patch.object(runtime.time, 'monotonic', side_effect=lambda: self.monotonic)
        clock.start()
        self.addCleanup(clock.stop)
        sockets = patch.object(socket, 'socket', side_effect=AssertionError('No sockets in fake ROS tests'))
        sockets.start()
        self.addCleanup(sockets.stop)
        self.output = runtime.RosOutput({'frame_id': 'odom', 'child_frame_id': 'base_link'})
        self.addCleanup(self.output.close)

    def publisher(self, message_type, topic, depth):
        publisher = self.publishers[topic] = Mock()
        return publisher

    def test_only_odometry_and_status_publishers_exist_and_no_command_topics_in_AST(self):
        self.assertEqual(set(self.publishers), {'/wheel/odometry', '/svtrobo/odometry/status'})
        tree = ast.parse(Path(runtime.__file__).read_text())
        calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)
                 and isinstance(node.func, ast.Attribute) and node.func.attr == 'create_publisher']
        self.assertEqual([ast.literal_eval(call.args[1]) for call in calls],
                         ['/wheel/odometry', '/svtrobo/odometry/status'])
        methods = {node.func.attr for node in ast.walk(tree) if isinstance(node, ast.Call)
                   and isinstance(node.func, ast.Attribute)}
        self.assertFalse(methods & {'send', 'sendto', 'sendmsg', 'create_client', 'create_service'})

    def test_invalid_sample_only_updates_status_without_fresh_odometry(self):
        self.output.publish(sample(99.9, valid=False, reason='stale_feedback'))
        self.publishers['/wheel/odometry'].publish.assert_not_called()
        status = self.publishers['/svtrobo/odometry/status'].publish.call_args.args[0]
        self.assertFalse(json.loads(status.data)['valid'])

    def test_pose_twist_and_source_timestamp_are_preserved_on_republication(self):
        point = sample(99.9, x_m=.2, y_m=-.1, yaw_rad=.3, path_m=.24,
                       vx_m_s=.08, vy_m_s=-.01, wz_rad_s=.02)
        self.output.publish(point)
        first = self.publishers['/wheel/odometry'].publish.call_args.args[0]
        self.assertEqual(first.header.frame_id, 'odom')
        self.assertEqual(first.child_frame_id, 'base_link')
        self.assertEqual(first.pose.pose.position.x, .2)
        self.assertEqual(first.twist.twist.linear.x, .08)
        self.assertEqual(first.twist.twist.angular.z, .02)
        first_stamp = first.header.stamp.sec*1_000_000_000+first.header.stamp.nanosec
        self.monotonic += .05
        self.ros_ns += 50_000_000
        self.output.publish(point)
        second = self.publishers['/wheel/odometry'].publish.call_args.args[0]
        second_stamp = second.header.stamp.sec*1_000_000_000+second.header.stamp.nanosec
        self.assertLessEqual(abs(second_stamp-first_stamp), 2)  # Float-to-nanosecond rounding only.


if __name__ == '__main__':
    unittest.main()
