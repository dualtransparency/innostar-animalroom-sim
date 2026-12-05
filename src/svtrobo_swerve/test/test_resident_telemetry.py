"""Resident telemetry bridge regressions; no devices or real ROS nodes."""
import copy
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import upper_body_telemetry as upper
from telemetry_pose import feedback_pose


class ResidentTelemetryTests(unittest.TestCase):
    def setUp(self):
        stamp = {'boot_id': upper.control_session.BOOT, 'monotonic_s': 100.}
        self.record = dict(stamp, owner_id='resident-1', phase='holding', holding_confirmed=True,
                           states={}, limits={}, baseline_rad={})
        for bus in upper.MAPPING:
            for motor in range(1, 8):
                key = f'{bus}:{motor}'
                self.record['states'][key] = dict(position_rad=motor*.1, velocity_rad_s=.01,
                    reported_torque_Nm=.2, mos_temperature_C=30, rotor_temperature_C=29,
                    status_nibble=1, time=99.98)
                self.record['limits'][key] = [12.5, 10., 28.]
        self.public = dict(stamp, phase='finished', arm_resident={
            'owner_id': 'resident-1', 'phase': 'holding', 'feedback_monotonic_s': 100.,
            'disabled_confirmed': False, 'stop_token_ack': None})
        self.request = dict(stamp, armed=True, active=False, arm_resident={
            'owner_id': 'resident-1', 'stop_token': None, 'stop_reason': None})

    def snapshot(self):
        return upper.resident_snapshot(self.record, self.public, self.request, 7, now=100.)

    def test_bridge_uses_measured_native_pose_and_keeps_original_receive_time(self):
        result = self.snapshot()
        self.assertTrue(result['online'])
        self.assertTrue(result['paused_for_controller'])
        self.assertEqual(len(result['joints']), 14)
        self.assertEqual(result['missing_arm_ids'], {'left': [], 'right': []})
        item = result['joints']['openarm_left_joint4']
        self.assertEqual(item['position_rad'], .4)
        self.assertEqual(item['monotonic_ns'], 99_980_000_000)
        self.assertEqual(result['arms']['right']['4']['parameters']['vmax'], 10.)
        positions, missing = feedback_pose(result, ['openarm_left_joint4'], 100_000_000_000)
        self.assertEqual(positions, {'openarm_left_joint4': .4})
        self.assertFalse(missing)
        self.assertTrue(all(hand['valid'] is False and not hand['fields']
                            for hand in result['hands'].values()))
        self.assertFalse(any(name.startswith(('lh_', 'rh_')) for name in result['joints']))

    def test_source_boot_freshness_and_all_three_owner_ids_must_match(self):
        for which, changes in (('record', {'monotonic_s': 99.74}),
                               ('record', {'monotonic_s': 100.1}),
                               ('record', {'boot_id': 'previous'}),
                               ('record', {'owner_id': 'replacement'}),
                               ('record', {'phase': 'initializing'}),
                               ('public', {'monotonic_s': 99.74}),
                               ('request', {'boot_id': 'previous'}),
                               ('request', {'arm_resident': {'owner_id': 'other'}}),
                               ('public', {'arm_resident': {'owner_id': 'other', 'phase': 'holding'}})):
            with self.subTest(which=which, changes=changes):
                self.setUp()
                getattr(self, which).update(changes)
                result = self.snapshot()
                self.assertFalse(result['online'])
                self.assertFalse(result['joints'])

    def test_stale_joint_is_not_refreshed_by_new_controller_or_publication_heartbeat(self):
        self.record['states']['can0:4']['time'] = 99.84
        self.record['states']['can1:2']['time'] = 100.01
        result = self.snapshot()
        self.assertTrue(result['online'])
        self.assertFalse(result['joints']['openarm_left_joint4']['valid'])
        self.assertEqual(result['joints']['openarm_left_joint4']['monotonic_ns'], 99_840_000_000)
        self.assertFalse(result['joints']['openarm_right_joint2']['valid'])
        self.assertEqual(result['missing_arm_ids'], {'left': [4], 'right': [2]})
        positions, missing = feedback_pose(result, ['openarm_left_joint4'], 100_000_000_000)
        self.assertFalse(positions)
        self.assertEqual(missing, ['openarm_left_joint4'])

    def test_fault_nonfinite_or_missing_scale_cannot_publish_valid_joint(self):
        self.record['states']['can0:1']['status_nibble'] = 8
        self.record['states']['can0:2']['position_rad'] = float('nan')
        self.record['limits']['can0:3'] = [12.5, True, 28.]
        del self.record['states']['can0:4']
        result = self.snapshot()
        self.assertEqual(result['missing_arm_ids']['left'], [1, 2, 3, 4])
        self.assertFalse(result['joints']['openarm_left_joint1']['valid'])
        for motor in (2, 3, 4):
            self.assertNotIn(f'openarm_left_joint{motor}', result['joints'])

    def test_loader_missing_files_produces_offline_without_any_socket(self):
        with patch.object(upper.control_session, 'read', side_effect=FileNotFoundError), \
             patch.object(upper.socket, 'socket', side_effect=AssertionError('No CAN socket')):
            self.assertFalse(upper.read_resident_snapshot(0)['online'])

    def test_busy_query_lock_never_opens_can_and_publishes_bridge_through_existing_ros_path(self):
        clock = [100.]
        writes, publishers = [], []
        class Publisher:
            def __init__(self):
                self.messages = []
            def publish(self, message):
                self.messages.append(copy.deepcopy(message))
        class Node:
            def create_publisher(self, *_):
                result = Publisher()
                publishers.append(result)
                return result
            def get_clock(self):
                return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 'now'))
            def destroy_node(self):
                pass
        class JointState:
            def __init__(self):
                self.header, self.name, self.position = SimpleNamespace(stamp=None), [], []
        ros = SimpleNamespace(init=lambda **_: None, create_node=lambda _: Node(), try_shutdown=lambda: None)
        modules = {'rclpy': ros, 'rclpy.signals': SimpleNamespace(
            SignalHandlerOptions=SimpleNamespace(NO=0)), 'sensor_msgs.msg': SimpleNamespace(JointState=JointState),
            'std_msgs.msg': SimpleNamespace(String=lambda **kw: SimpleNamespace(**kw))}
        def flock(_file, operation):
            if operation & upper.fcntl.LOCK_SH:
                raise BlockingIOError
        def sleep(seconds):
            clock[0] += seconds
        with tempfile.TemporaryDirectory() as folder, \
             patch.dict(sys.modules, modules), \
             patch.object(sys, 'argv', ['upper_body_telemetry.py', '--output', folder+'/state.json',
                                       '--duration', '.15', '--ros']), \
             patch.object(upper.fcntl, 'flock', side_effect=flock), \
             patch.object(upper.signal, 'signal'), \
             patch.object(upper.time, 'monotonic', side_effect=lambda: clock[0]), \
             patch.object(upper.time, 'sleep', side_effect=sleep), \
             patch.object(upper, 'query_reserved', return_value=False), \
             patch.object(upper, 'load_program_snapshot', return_value=None), \
             patch.object(upper, 'UpperBodyReader', side_effect=AssertionError('CAN must stay closed')), \
             patch.object(upper, 'read_resident_snapshot', side_effect=lambda seq: upper.resident_snapshot(
                 self.record, self.public, self.request, seq, now=clock[0])), \
             patch.object(upper, 'write_json', side_effect=lambda _, value: writes.append(value)):
            upper.main()
        self.assertTrue(any(row['online'] for row in writes))
        self.assertFalse(writes[-1]['online'])
        self.assertEqual(len(publishers), 2)
        self.assertTrue(publishers[0].messages)
        self.assertEqual(len(publishers[0].messages[0].name), 14)
        self.assertEqual(publishers[0].messages[0].header.stamp, 'now')


if __name__ == '__main__':
    unittest.main()
