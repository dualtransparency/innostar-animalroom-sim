"""Offline regressions for sensor replies, missing feedback, and mirror freshness."""
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import read_distance_sensors as distance
import upper_body_telemetry as upper
from telemetry_common import BOOT_ID, fresh
from telemetry_pose import feedback_pose
from zed_uvc_telemetry import split_stereo


class DistanceTests(unittest.TestCase):
    def test_official_modbus_examples_and_read_only_registers(self):
        self.assertEqual(distance.read_request(0x50, 0x34).hex(), '500300340001c845')
        self.assertEqual(distance.decode_reply(bytes.fromhex('500302070b067f'), 0x50), 1803)
        for addr, reg in ((0, 0x34), (248, 0x34), (81, 0x1a), (81, 0x00), (81, 0x36)):
            with self.assertRaises(ValueError):
                distance.read_request(addr, reg)

    def test_corruption_wrong_address_and_exceptions_are_not_distances(self):
        for frame in ('500302070b067e', '500302070b067f00', '500304070b067f'):
            with self.assertRaises(ValueError):
                distance.decode_reply(bytes.fromhex(frame), 0x50)
        with self.assertRaises(ValueError):
            distance.decode_reply(bytes.fromhex('500302070b067f'), 0x51)
        payload = bytes.fromhex('508302')
        with self.assertRaisesRegex(ValueError, 'Modbus exception'):
            distance.decode_reply(payload + distance.crc16(payload), 0x50)
        with self.assertRaises(TimeoutError):
            distance.decode_reply(b'', 0x50)

    def test_invalid_measurements_preserve_raw_but_never_become_valid_zero(self):
        bus = distance.DistanceBus.__new__(distance.DistanceBus)
        for replies, expected in (([1000, 0], 1.0), ([1000, 2], None), ([0, 0], None)):
            with patch.object(bus, 'read', side_effect=replies):
                result = bus.sample(81)
            self.assertEqual(result['distance_m'], expected)
            self.assertEqual(result['valid'], expected is not None)
        with patch.object(bus, 'read', side_effect=TimeoutError('missing')):
            self.assertIsNone(bus.sample(81)['distance_m'])


class FeedbackTests(unittest.TestCase):
    def test_query_reservation_yields_only_to_fresh_armed_action(self):
        session = upper.control_session
        record = session.stamped(request_id='new', active=True, armed=True)
        with patch.object(session, 'read', return_value=record):
            self.assertTrue(upper.query_reserved())
            for field, value in [('active', False), ('armed', False), ('request_id', None),
                                 ('boot_id', 'old_boot'), ('monotonic_s', 0.)]:
                altered = dict(record, **{field: value})
                with patch.object(session, 'read', return_value=altered):
                    self.assertFalse(upper.query_reserved())
        with patch.object(session, 'read', side_effect=FileNotFoundError):
            self.assertFalse(upper.query_reserved())

    def test_old_boot_or_stale_joint_cannot_drive_mirror(self):
        now = 1_000_000_000
        record = {'boot_id': BOOT_ID, 'online': True, 'kind': 'upper_body', 'monotonic_ns': now,
                  'joints': {'a': {'position_rad': 0.7, 'valid': True, 'monotonic_ns': now}}}
        self.assertEqual(feedback_pose(record, ['a'], now), ({'a': 0.7}, []))
        self.assertFalse(fresh(record, now + 600_000_000))
        record['joints']['a']['monotonic_ns'] = 0
        self.assertEqual(feedback_pose(record, ['a'], now), ({}, ['a']))
        record['boot_id'] = 'previous-boot'
        self.assertFalse(fresh(record, now))

    def test_missing_scales_faults_and_stale_arm_feedback_remain_invalid(self):
        reader = upper.UpperBodyReader.__new__(upper.UpperBodyReader)
        reader.arms = {bus: {} for bus in upper.MAPPING}
        reader.hands = {bus: {} for bus in upper.MAPPING}
        reader.parameters = {bus: {} for bus in upper.MAPPING}
        raw = bytes.fromhex('037fffbff8001e1c')
        frame = struct.pack('=IBB2x64s', 0x13, 8, 0, raw)
        with patch.object(upper.time, 'monotonic_ns', return_value=1_000_000_000):
            reader.receive('can1', frame)
            self.assertFalse(reader.snapshot(0)['arms']['right']['3']['valid'])
            reader.parameters['can1'][3] = {'pmax': 12.5, 'vmax': 10, 'tmax': 28}
            state = reader.snapshot(1)['arms']['right']['3']
            self.assertTrue(state['valid'])
            self.assertAlmostEqual(state['velocity_rad_s'], 5, delta=0.01)
        with patch.object(upper.time, 'monotonic_ns', return_value=1_600_000_000):
            self.assertFalse(reader.snapshot(2)['arms']['right']['3']['valid'])
        raw = bytes((0x83,)) + raw[1:]
        with patch.object(upper.time, 'monotonic_ns', return_value=2_000_000_000):
            reader.receive('can1', struct.pack('=IBB2x64s', 0x13, 8, 0, raw))
            self.assertFalse(reader.snapshot(3)['arms']['right']['3']['valid'])


class CameraTests(unittest.TestCase):
    def test_stereo_views_preserve_sides_and_reject_unknown_formats(self):
        import numpy as np
        frame = np.zeros((376, 1344, 3), dtype=np.uint8)
        frame[:, :672] = (10, 20, 30)
        frame[:, 672:] = (40, 50, 60)
        views = split_stereo(frame)
        self.assertEqual(views['left'].shape, (376, 672, 3))
        self.assertTrue(np.all(views['left'] == [10, 20, 30]))
        self.assertTrue(np.all(views['right'] == [40, 50, 60]))
        for bad in (None, frame[:, :672], frame[:, :, 0]):
            with self.assertRaises(ValueError):
                split_stereo(bad)


if __name__ == '__main__':
    unittest.main()
