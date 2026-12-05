#!/usr/bin/env python3
"""SEN0492 telemetry via RainbowLink RS485 only. No register writes are implemented."""
import argparse
import datetime
import fcntl
import json
import os
from pathlib import Path
import select
import struct
import termios
import time

DEFAULT_PORT = '/dev/serial/by-id/usb-wch.cn_USB_Quad_Serial_0123456789-if00'
ADDRESSES = {'front': 0x51, 'right': 0x52, 'rear': 0x53, 'left': 0x54}
STATUS = {0: 'valid', 1: 'sigma_fail', 2: 'signal_fail', 3: 'min_range_fail',
          4: 'phase_fail', 5: 'hardware_fail', 7: 'no_update'}


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return struct.pack('<H', crc)


def read_request(address, register):
    if not 1 <= address <= 247 or register not in (0x34, 0x35):
        raise ValueError('Only unicast distance/status reads are allowed')
    payload = struct.pack('>BBHH', address, 3, register, 1)
    return payload + crc16(payload)


def decode_reply(frame, address):
    if not frame:
        raise TimeoutError('No RS485 reply')
    if len(frame) not in (5, 7) or crc16(frame[:-2]) != frame[-2:]:
        raise ValueError(f'Invalid reply length/CRC: {frame.hex()}')
    if frame[0] != address:
        raise ValueError('Reply is from a different sensor')
    if len(frame) == 5 and frame[1] == 0x83:
        raise ValueError(f'Modbus exception {frame[2]}')
    if len(frame) != 7 or frame[1:3] != b'\x03\x02':
        raise ValueError('Unexpected function/byte count')
    return int.from_bytes(frame[3:5], 'big')


def validate_port(port, expected_interface='00'):
    if expected_interface not in ('00', '02', '04', '06'):
        raise ValueError('Unknown RainbowLink channel')
    path = Path(port).resolve(strict=True)
    if not path.is_char_device():
        raise ValueError('Expected a serial character device')
    parents = (Path('/sys/class/tty') / path.name).resolve().parents
    interface = next((p for p in parents if (p / 'bInterfaceNumber').exists()), None)
    usb = next((p for p in parents if (p / 'idVendor').exists()), None)
    if (interface is None or usb is None
            or (interface / 'bInterfaceNumber').read_text().strip() != expected_interface
            or (usb / 'idVendor').read_text().strip() != '1a86'
            or (usb / 'idProduct').read_text().strip() != '55d5'
            or (usb / 'serial').read_text().strip() != '0123456789'):
        raise ValueError('Refusing a port other than the specified RainbowLink channel')
    return path


class DistanceBus:
    def __init__(self, port=DEFAULT_PORT, expected_interface='00'):
        self.port = str(validate_port(port, expected_interface))
        self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.exclusive = False
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.exclusive = True
            attrs = termios.tcgetattr(self.fd)
            attrs[:6] = [0, 0, termios.CLOCAL | termios.CREAD | termios.CS8, 0,
                         termios.B115200, termios.B115200]
            attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            # Match normal CDC serial-open behavior (pyserial's DTR/RTS defaults).
            fcntl.ioctl(self.fd, termios.TIOCMBIS,
                        struct.pack('I', termios.TIOCM_DTR | termios.TIOCM_RTS))
        except Exception:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            if self.exclusive:
                try:
                    fcntl.ioctl(self.fd, termios.TIOCNXCL)
                except OSError:
                    pass
            os.close(self.fd)
            self.fd = None

    def read(self, address, register, timeout=0.15):
        request = read_request(address, register)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        if os.write(self.fd, request) != len(request):
            raise OSError('Incomplete serial query')
        end = time.monotonic() + timeout
        response = bytearray()
        while time.monotonic() < end:
            ready, _, _ = select.select([self.fd], [], [], max(0, end - time.monotonic()))
            if not ready:
                break
            chunk = os.read(self.fd, 256)
            if not chunk:
                raise OSError('RS485 device disconnected')
            response.extend(chunk)
            expected = 5 if len(response) >= 2 and response[1] == 0x83 else 7
            if len(response) >= expected:
                break
        time.sleep(0.004)  # Inter-transaction silence, including between sensors.
        return decode_reply(bytes(response), address)

    def sample(self, address):
        result = {'address': address, 'valid': False, 'distance_m': None,
                  'host_timestamp_ns': time.time_ns(), 'monotonic_ns': time.monotonic_ns()}
        try:
            result['distance_mm_raw'] = self.read(address, 0x34)
            result['status_code'] = self.read(address, 0x35)
            result['status'] = STATUS.get(result['status_code'], 'unknown_status')
            result['valid'] = result['status_code'] == 0 and 40 <= result['distance_mm_raw'] <= 4000
            if result['valid']:
                result['distance_m'] = result['distance_mm_raw'] / 1000.0
            elif result['status_code'] == 0:
                result['status'] = 'outside_specified_range'
        except (OSError, ValueError) as error:
            result['status'] = 'read_error'
            result['error'] = str(error)
        result['host_timestamp_ns'] = time.time_ns()
        result['monotonic_ns'] = time.monotonic_ns()
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default=DEFAULT_PORT)
    parser.add_argument('--samples', type=int, default=3)
    parser.add_argument('--include-factory-address', action='store_true')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not 1 <= args.samples <= 100:
        parser.error('samples must be 1..100')
    bus = DistanceBus(args.port)
    readings = []
    addresses = dict(ADDRESSES)
    if args.include_factory_address:
        addresses['factory_unassigned'] = 0x50
    try:
        for _ in range(args.samples):
            readings.append({name: bus.sample(addr) for name, addr in addresses.items()})
            time.sleep(0.1)
    finally:
        bus.close()
    report = {'timestamp': datetime.datetime.now().astimezone().isoformat(),
              'read_only': True, 'port': args.port, 'resolved_port': bus.port,
              'baudrate': 115200, 'format': '8N1', 'direction_mapping_source': 'legacy_repo_unverified_physically',
              'readings': readings}
    text = json.dumps(report, ensure_ascii=False, indent=2) + '\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    print(text)


if __name__ == '__main__':
    main()
