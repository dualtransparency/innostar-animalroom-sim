"""Odometry lifecycle regression tests; fake ROS/CAN and temporary files only."""
import copy
from contextlib import ExitStack
import json
from pathlib import Path
import signal
import socket
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import wheel_odometry as wheel
import wheel_imu_odometry as fusion


class RosShutdownTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch.object(socket, 'socket', side_effect=AssertionError('No sockets')))
        self.node = Mock()
        self.ros = ModuleType('rclpy')
        self.ros.init = Mock()
        self.ros.create_node = Mock(return_value=self.node)
        self.ros.shutdown = Mock(side_effect=RuntimeError('strict shutdown must not be called'))
        self.ros.try_shutdown = Mock()
        signals = ModuleType('rclpy.signals')
        self.no_handlers = object()
        signals.SignalHandlerOptions = SimpleNamespace(NO=self.no_handlers)
        modules = {'rclpy': self.ros, 'rclpy.signals': signals}
        for package, name in [('nav_msgs', 'Odometry'), ('std_msgs', 'String')]:
            modules[package] = ModuleType(package)
            messages = modules[package + '.msg'] = ModuleType(package + '.msg')
            setattr(messages, name, Mock())
        stack.enter_context(patch.dict(sys.modules, modules))

    def outputs(self):
        return (wheel.RosOutput, fusion.RosFusionOutput)

    def test_both_outputs_leave_signal_ownership_with_process_and_close_once(self):
        for output_type in self.outputs():
            with self.subTest(output=output_type.__name__):
                self.node.reset_mock()
                self.ros.try_shutdown.reset_mock()
                output = output_type({})
                self.ros.init.assert_called_with(args=[], signal_handler_options=self.no_handlers)
                output.close()
                output.close()
                self.node.destroy_node.assert_called_once_with()
                self.ros.try_shutdown.assert_called_once_with()
                self.ros.shutdown.assert_not_called()

    def test_already_shutdown_context_is_a_successful_close(self):
        for output_type in self.outputs():
            with self.subTest(output=output_type.__name__):
                context_alive = [True]
                self.ros.try_shutdown.side_effect = lambda: context_alive.__setitem__(0, False)
                output = output_type({})
                context_alive[0] = False  # Simulates the original external shutdown.
                output.close()
                output.close()
                self.assertTrue(output._closed)
                self.assertFalse(context_alive[0])
                self.ros.shutdown.assert_not_called()

    def test_node_destroy_error_still_shuts_context_and_does_not_destroy_twice(self):
        for output_type in self.outputs():
            with self.subTest(output=output_type.__name__):
                self.node.reset_mock()
                self.ros.try_shutdown.reset_mock()
                output = output_type({})
                self.node.destroy_node.side_effect = RuntimeError('destroy failed')
                with self.assertRaisesRegex(RuntimeError, 'destroy failed'):
                    output.close()
                output.close()
                self.node.destroy_node.assert_called_once_with()
                self.ros.try_shutdown.assert_called_once_with()

    def test_shutdown_failure_can_be_retried_without_redestroying_node(self):
        output = wheel.RosOutput({})
        self.ros.try_shutdown.side_effect = [RuntimeError('context failed'), None]
        with self.assertRaisesRegex(RuntimeError, 'context failed'):
            output.close()
        output.close()
        self.assertTrue(output._closed)
        self.node.destroy_node.assert_called_once_with()
        self.assertEqual(self.ros.try_shutdown.call_count, 2)

    def test_partial_publisher_initialization_releases_context_and_node(self):
        for output_type in self.outputs():
            with self.subTest(output=output_type.__name__):
                self.node.reset_mock()
                self.ros.try_shutdown.reset_mock()
                self.node.create_publisher.side_effect = RuntimeError('publisher failed')
                with self.assertRaisesRegex(RuntimeError, 'publisher failed'):
                    output_type({})
                self.node.destroy_node.assert_called_once_with()
                self.ros.try_shutdown.assert_called_once_with()


class ProcessShutdownTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.folder = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        stack.enter_context(patch.object(socket, 'socket', side_effect=AssertionError('No sockets')))

    def run_process(self, kind, failure=None, imu_fields=None):
        module = wheel if kind == 'wheel' else fusion
        reason = 'odometry_observer_stopped' if kind == 'wheel' else 'fusion_observer_stopped'
        recorder = Mock(last_trial=None)
        reader = Mock()
        reader.snapshot.return_value = {'valid': False, 'reason': 'offline fake CAN'}
        ros = Mock()
        writes, locks, handlers = [], [], {}
        original_open = Path.open
        self.last_run = dict(recorder=recorder, reader=reader, ros=ros, writes=writes, locks=locks)

        def open_file(path, *args, **kwargs):
            stream = original_open(path, *args, **kwargs)
            if path.name == 'collector.lock':
                locks.append(stream)
            return stream

        def write(path, value):
            writes.append(copy.deepcopy(value))
            if failure == 'final_write' and value.get('reason') == reason:
                raise OSError('final_write')

        def install_handler(sig, callback):
            handlers[sig] = callback

        def sleep(_seconds):
            handlers[signal.SIGTERM](signal.SIGTERM, None)

        if failure == 'finish':
            recorder.finish.side_effect = RuntimeError('finish')
        elif failure == 'ros_close':
            ros.close.side_effect = RuntimeError('ros_close')
        elif failure == 'reader_close':
            reader.close.side_effect = RuntimeError('reader_close')
        elif failure == 'publish':
            ros.publish.side_effect = RuntimeError('publish')

        with ExitStack() as stack:
            stack.enter_context(patch.object(Path, 'open', open_file))
            stack.enter_context(patch.object(module, 'TrialRecorder', return_value=recorder))
            stack.enter_context(patch.object(module, 'write_json', side_effect=write))
            stack.enter_context(patch.object(module, 'read_ipc', return_value=None))
            stack.enter_context(patch.object(module.signal, 'signal', side_effect=install_handler))
            stack.enter_context(patch.object(module.time, 'monotonic', return_value=100.))
            stack.enter_context(patch.object(module.time, 'sleep', side_effect=sleep))
            factory = 'RosOutput' if kind == 'wheel' else 'RosFusionOutput'
            stack.enter_context(patch.object(module, factory, return_value=ros,
                side_effect=RuntimeError('ros_init') if failure == 'ros_init' else None))
            if kind == 'wheel':
                config = dict(wheel_xy_m=[[.175, .175], [.175, -.175], [-.175, .175], [-.175, -.175]],
                              freshness_s=.15, max_skew_s=.08, translation_scale=1.,
                              steering_zeros_rad=[0.] * 4, wheel_perimeter_m=.647,
                              calibration_id='test-calibration', distance_calibrated=False)
                stack.enter_context(patch.object(wheel, 'STOPPED', False))
                stack.enter_context(patch.object(wheel, 'load_config', return_value=config))
                stack.enter_context(patch.object(wheel, 'PassiveWheelFeedback', return_value=reader))
                wheel.main(['--ros', '--output', str(self.folder/'wheel.json'),
                            '--log-root', str(self.folder/'wheel_logs')])
            else:
                args = SimpleNamespace(ros=True, tau_s=5., duration_s=0.,
                                       wheel=self.folder/'wheel.json', imu=self.folder/'imu.json',
                                       output=self.folder/'fusion.json', log_root=self.folder/'fusion_logs')
                stack.enter_context(patch.object(fusion, 'read_json',
                    side_effect=lambda path: imu_fields if path == args.imu else None))
                fusion.run(args)
        return self.last_run

    def assert_released(self, kind, initialized=True):
        run = self.last_run
        self.assertEqual(len(run['locks']), 1)
        self.assertTrue(run['locks'][0].closed)
        run['recorder'].finish.assert_called_once()
        if initialized:
            run['ros'].close.assert_called_once_with()
            if kind == 'wheel':
                run['reader'].close.assert_called_once_with()
        else:
            run['ros'].close.assert_not_called()
            run['reader'].open.assert_not_called()
        self.assertFalse(run['writes'][-1]['valid'])
        expected = 'odometry_observer_stopped' if kind == 'wheel' else 'fusion_observer_stopped'
        self.assertEqual(run['writes'][-1]['reason'], expected)

    def test_sigterm_saves_invalid_state_and_releases_resources_for_both_processes(self):
        for kind in ('wheel', 'fusion'):
            with self.subTest(process=kind):
                self.run_process(kind)
                self.assert_released(kind)

    def test_recorder_error_still_saves_invalid_state_and_releases_resources(self):
        for kind in ('wheel', 'fusion'):
            with self.subTest(process=kind):
                with self.assertRaisesRegex(RuntimeError, 'finish'):
                    self.run_process(kind, failure='finish')
                self.assert_released(kind)

    def test_final_write_error_still_releases_resources(self):
        for kind in ('wheel', 'fusion'):
            with self.subTest(process=kind):
                with self.assertRaisesRegex(OSError, 'final_write'):
                    self.run_process(kind, failure='final_write')
                self.assert_released(kind)

    def test_ros_close_error_still_releases_process_lock(self):
        for kind in ('wheel', 'fusion'):
            with self.subTest(process=kind):
                with self.assertRaisesRegex(RuntimeError, 'ros_close'):
                    self.run_process(kind, failure='ros_close')
                self.assert_released(kind)

    def test_reader_close_error_still_closes_ros_and_lock(self):
        with self.assertRaisesRegex(RuntimeError, 'reader_close'):
            self.run_process('wheel', failure='reader_close')
        self.assert_released('wheel')

    def test_publish_error_still_invalidates_state_and_releases_resources(self):
        for kind in ('wheel', 'fusion'):
            with self.subTest(process=kind):
                with self.assertRaisesRegex(RuntimeError, 'publish'):
                    self.run_process(kind, failure='publish')
                self.assert_released(kind)

    def test_ros_init_error_releases_lock_without_opening_can(self):
        for kind in ('wheel', 'fusion'):
            with self.subTest(process=kind):
                with self.assertRaisesRegex(RuntimeError, 'ros_init'):
                    self.run_process(kind, failure='ros_init')
                self.assert_released(kind, initialized=False)

    def test_bias_maintenance_audit_fields_are_preserved_without_relabelling_validity(self):
        imu = dict(boot_id=fusion.ipc.BOOT, session_id='imu-session', calibration_id='imu-calibration',
                   sample_time_s=99.99, valid=False, raw_valid=True, bias_ready=False,
                   reason='startup_bias_waiting', gyro_bias_rad_s=[.001, .002, .003],
                   startup_gyro_bias_rad_s=[.0001, .0002, .0003],
                   bias_revision=2, bias_event_id='bias-event',
                   vertical_wz_rad_s=.01, vertical_wz_raw_rad_s=.013,
                   vertical_wz_startup_bias_rad_s=.0127, yaw_startup_bias_rad=.123,
                   bias_maintenance={'eligible': False, 'reason': 'warmup'})
        run = self.run_process('fusion', imu_fields=imu)
        for record in run['writes']:
            self.assertEqual(record['feedback']['imu'], {
                key: imu.get(key) for key in record['feedback']['imu']})
            self.assertFalse(record['valid'])
        recorded = run['writes'][0]['feedback']['imu']
        for key in imu:
            if key != 'boot_id':
                self.assertIn(key, recorded)
        recorder = wheel.TrialRecorder(self.folder/'audit_trials', {'calibration_id': 'offline'})
        recorder.begin({'request_id': '00000000-0000-4000-8000-000000000020',
                        'direction': 'up'}, run['writes'][0])
        sample_path = recorder.active['folder']/'samples.jsonl'
        recorder.finish(reason='offline_test')
        saved = json.loads(sample_path.read_text().splitlines()[0])
        self.assertEqual(saved['feedback']['imu'], recorded)


if __name__ == '__main__':
    unittest.main()
