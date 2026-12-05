"""Wire-level regressions for the read-only inspection tool; no sockets opened."""
import importlib.util
from pathlib import Path
import struct
import unittest

path = Path(__file__).resolve().parents[3] / 'scripts/inspect_upper_body.py'
spec = importlib.util.spec_from_file_location('upper_body_inspection', path)
inspection = importlib.util.module_from_spec(spec)
spec.loader.exec_module(inspection)


class ReadOnlyQueryTests(unittest.TestCase):
    def test_state_read_matches_vendor_encoder(self):
        frame = inspection.query_frame(0x7ff, bytes.fromhex('0200cc0000000000'), True)
        cid, length, flags, data = struct.unpack('=IBB2x64s', frame)
        self.assertEqual((cid, length, flags), (0x7ff, 8, 1))
        self.assertEqual(data[:length], bytes.fromhex('0200cc0000000000'))

    def test_both_hand_ids_allow_single_byte_reads(self):
        for cid in (0x27, 0x28):
            frame = inspection.query_frame(cid, b'\x01', False)
            self.assertEqual(struct.unpack('=IB3x8s', frame)[:2], (cid, 1))

    def test_enable_reset_target_and_parameter_writes_are_rejected(self):
        bad = [(1, b'\xff'*7 + bytes((cmd,)), True) for cmd in (0xfc, 0xfd, 0xfe)]
        bad += [(0x7ff, bytes.fromhex('0200551500000000'), True),
                (0x27, bytes.fromhex('01ffffffffffff'), False),
                (0x28, bytes.fromhex('05ffffffffffff'), False),
                (0x28, b'\x04', False), (0x29, b'\x01', False)]
        for args in bad:
            with self.subTest(args=args), self.assertRaises(ValueError):
                inspection.query_frame(*args)

    def test_hardware_encoding_scale_is_used_in_decoding(self):
        # Velocity code 3071 is about +5 rad/s for the measured VMAX=10.
        data = bytes.fromhex('037fff bff8001e1c'.replace(' ', ''))
        decoded = inspection.decode_arm(data, (12.5, 10, 28))
        self.assertAlmostEqual(decoded['velocity_rad_s'], 5, delta=0.01)
        self.assertEqual(decoded['mos_temperature_C'], 30)


if __name__ == '__main__':
    unittest.main()
