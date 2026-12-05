"""Cold-boot checks with fake clocks, CAN sockets and sysfs; no hardware access."""
import importlib.util
from pathlib import Path
import socket
import struct
import tempfile
import unittest
from unittest.mock import patch

WORKSPACE = Path(__file__).resolve().parents[3]


def module(filename):
    spec = importlib.util.spec_from_file_location(filename, WORKSPACE / 'scripts' / filename)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


preflight = module('base_preflight.py')
configure = module('configure_base_can.py')


class Clock:
    def __init__(self):
        self.now = 0.0

    def time(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class StartupTests(unittest.TestCase):
    def test_delayed_hardware_recovers_without_operator_action(self):
        clock = Clock()
        attempts = []

        def check():
            attempts.append(clock.time())
            if clock.time() < 2:
                raise preflight.StartupNotReady('device still booting')

        preflight.wait_for_base_ready(check, clock=clock.time, sleep=clock.sleep, log=lambda _: None)
        self.assertEqual(attempts, [0, 0.5, 1, 1.5, 2])

    def test_absent_hardware_times_out_and_real_fault_does_not_retry(self):
        clock = Clock()
        with patch.object(preflight, 'check_base_ready',
                          side_effect=preflight.StartupNotReady('no hub')) as check:
            with self.assertRaisesRegex(RuntimeError, 'timed out'):
                preflight.wait_for_base_ready(check, timeout_s=1,
                                              clock=clock.time, sleep=clock.sleep, log=lambda _: None)
        self.assertEqual(clock.time(), 1)
        with patch.object(preflight, 'check_base_ready', side_effect=RuntimeError('Hub fault')) as check:
            with self.assertRaisesRegex(RuntimeError, 'Hub fault'):
                preflight.wait_for_base_ready(check, clock=clock.time, sleep=clock.sleep)
            check.assert_called_once_with()
        self.assertEqual(clock.time(), 1)

    def test_fault_upload_only_and_socket_closed_on_all_results(self):
        for response, error in ((0, None), (8, RuntimeError), ('abort', RuntimeError),
                                ('missing', preflight.StartupNotReady)):
            with self.subTest(response=response):
                clock = Clock()
                writes = []

                def send(frame):
                    writes.append(struct.unpack('=IB3x8s', frame))

                def recv(_):
                    if response == 'missing':
                        clock.sleep(0.03)
                        raise socket.timeout()
                    node = writes[-1][0] - 0x600
                    data = (bytes.fromhex('803f600000000206') if response == 'abort' else
                            bytes.fromhex('433f6000') + int(response).to_bytes(4, 'little'))
                    return struct.pack('=IB3x8s', 0x580 + node, 8, data)

                with patch.object(preflight.socket, 'socket') as factory, \
                     patch.object(preflight.time, 'monotonic', clock.time):
                    can = factory.return_value.__enter__.return_value
                    can.send.side_effect = send
                    can.recv.side_effect = recv
                    if error is None:
                        preflight.check_hubs()
                        self.assertEqual([cid for cid, _, _ in writes], [0x601, 0x602])
                    else:
                        with self.assertRaises(error):
                            preflight.check_hubs()
                    factory.return_value.__exit__.assert_called_once()
                self.assertTrue(writes)
                for cid, size, data in writes:
                    self.assertIn(cid, (0x601, 0x602))
                    self.assertEqual(size, 8)
                    self.assertEqual(data, bytes.fromhex('403f600000000000'))

    def test_wrong_usb_adapter_or_channel_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            net = root / 'class/net'
            net.mkdir(parents=True)
            for name, (_, channel) in configure.CHASSIS_CHANNELS.items():
                target = root / '1-4.4.2:1.0/net' / name
                target.mkdir(parents=True)
                (target / 'dev_id').write_text(hex(channel))
                (net / name).symlink_to(target)
            configure.check_chassis_mapping(net)
            (net / 'can3/dev_id').write_text('0x0')
            with self.assertRaisesRegex(RuntimeError, 'no CAN settings changed'):
                configure.check_chassis_mapping(net)
            (net / 'can3/dev_id').write_text('0x1')
            (net / 'can2').unlink()
            wrong = root / '1-4.4.1:1.0/net/can2'
            wrong.mkdir(parents=True)
            (wrong / 'dev_id').write_text('0x0')
            (net / 'can2').symlink_to(wrong)
            with self.assertRaisesRegex(RuntimeError, 'no CAN settings changed'):
                configure.check_chassis_mapping(net)


if __name__ == '__main__':
    unittest.main()
