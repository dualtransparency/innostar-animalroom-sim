"""BGC protocol tests use virtual time and fake serial ports only."""

from collections import deque
import importlib.util
from pathlib import Path
import stat
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest


def forbidden(*args, **kwargs):
    raise AssertionError("Offline tests must not open hardware")


SERIAL_GUARD = SimpleNamespace(Serial=forbidden, EIGHTBITS=8, PARITY_NONE="N", STOPBITS_ONE=1)
SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "bgc_gimbal_sample.py"
SPEC = importlib.util.spec_from_file_location("bgc_gimbal_sample_under_test", SCRIPT)
bgc = importlib.util.module_from_spec(SPEC)
with patch.dict(sys.modules, {"serial": SERIAL_GUARD}), patch("socket.socket", side_effect=forbidden):
    SPEC.loader.exec_module(bgc)


@pytest.fixture(autouse=True)
def hardware_guard(monkeypatch):
    monkeypatch.setitem(sys.modules, "serial", SERIAL_GUARD)
    monkeypatch.setattr("socket.socket", forbidden)
    handlers = {bgc.signal.SIGINT: object(), bgc.signal.SIGTERM: object()}

    def set_signal(sig, handler):
        previous = handlers[sig]
        handlers[sig] = handler
        return previous

    monkeypatch.setattr(bgc.signal, "signal", set_signal)
    monkeypatch.setattr(bgc.signal, "getsignal", handlers.__getitem__)
    return handlers


@pytest.fixture
def clock(monkeypatch):
    class Clock:
        now = 100.0

        def monotonic(self):
            return self.now

        def sleep(self, seconds):
            assert seconds >= 0
            self.now += seconds

    result = Clock()
    monkeypatch.setattr(bgc.time, "monotonic", result.monotonic)
    monkeypatch.setattr(bgc.time, "sleep", result.sleep)
    return result


class FakeSerial:
    def __init__(self, clock, replies=None, write_failures=None, short_writes=()):
        self.clock = clock
        self.replies = deque(replies or [])
        self.write_failures = write_failures or {}
        self.short_writes = set(short_writes)
        self.incoming = bytearray()
        self.events = []
        self.writes = []
        self.timeout = 0.05

    def reset_input_buffer(self):
        self.events.append(("drain", bytes(self.incoming)))
        self.incoming.clear()

    def write(self, data):
        self.events.append(("write", data))
        self.writes.append(data)
        number = len(self.writes)
        if number in self.write_failures:
            raise self.write_failures[number]
        if number in self.short_writes:
            return len(data) - 1
        reply = self.replies.popleft() if self.replies else bgc.ACK
        if reply is not None:
            self.incoming.extend(reply)
        return len(data)

    def read(self, size=1):
        assert size == 1  # Force ACK fragmentation across three reads.
        if self.incoming:
            data = bytes(self.incoming[:size])
            del self.incoming[:size]
            self.clock.now += 0.001
            return data
        self.clock.now += max(0.001, self.timeout)
        return b""


@pytest.mark.parametrize("yaw, pitch, expected", [
    (0, 0, "AA 51 00 00 00 00 00 00 55"),
    (1, -0.5, "AA 51 00 64 00 00 FF CE 55"),
    (-0.1, 0.1, "AA 51 FF F6 00 00 00 0A 55"),
    (3, -3, "AA 51 01 2C 00 00 FE D4 55"),
])
def test_golden_packets_use_signed_big_endian_yaw_zero_roll_pitch(yaw, pitch, expected):
    assert bgc.encode_command(yaw, pitch) == bytes.fromhex(expected)


@pytest.mark.parametrize("invalid", [float("nan"), float("inf"), -float("inf"), 3.001, -3.001])
@pytest.mark.parametrize("axis", ["yaw", "pitch"])
def test_encode_rejects_nonfinite_or_excessive_speed(invalid, axis):
    with pytest.raises(ValueError):
        bgc.encode_command(invalid if axis == "yaw" else 0,
                           invalid if axis == "pitch" else 0)


def test_motion_validation_uses_actual_quantized_wire_speeds():
    frame, yaw, pitch = bgc.validate_motion(0.014, -0.016, 0.5)
    assert frame == bytes.fromhex("AA 51 00 01 00 00 FF FE 55")
    assert (yaw, pitch) == (0.01, -0.02)
    # Raw 1.666 rpm integrates to less than 10 degrees; wire value 1.67 does not.
    with pytest.raises(ValueError, match="10"):
        bgc.validate_motion(1.666, 0, 1)


@pytest.mark.parametrize("yaw, pitch, seconds", [
    (0, 0, 1), (0.004, -0.004, 1), (1, 0, 0.09), (1, 0, 3.01),
    (1, 0, float("nan")), (1, 0, float("inf")),
    (2, 0, 1), (0, -2, 1),
])
def test_motion_validation_rejects_zero_speed_time_and_integral_violations(yaw, pitch, seconds):
    with pytest.raises(ValueError):
        bgc.validate_motion(yaw, pitch, seconds)


def test_checked_send_drains_stale_ack_and_accepts_fragmented_new_ack(clock):
    port = FakeSerial(clock, replies=[b"noise" + bgc.ACK])
    port.incoming.extend(bgc.ACK)
    frame = bgc.encode_command(1, -0.5)
    bgc.send_checked(port, frame)
    assert port.events[:2] == [("drain", bgc.ACK), ("write", frame)]
    assert port.writes == [frame]
    assert not port.incoming


def test_old_ack_cannot_confirm_a_new_command_and_motion_is_not_retried(clock):
    port = FakeSerial(clock, replies=[None])
    port.incoming.extend(bgc.ACK)
    frame = bgc.encode_command(1, 0)
    with pytest.raises(TimeoutError, match="ACK"):
        bgc.send_checked(port, frame)
    assert port.writes == [frame]
    assert 100.4 <= clock.now <= 100.46


def test_partial_write_fails_without_retry(clock):
    port = FakeSerial(clock, short_writes=[1])
    frame = bgc.encode_command(1, 0)
    with pytest.raises(OSError, match="不完整"):
        bgc.send_checked(port, frame)
    assert port.writes == [frame]


def test_motion_sends_initial_zero_motion_once_and_final_zero(clock):
    port = FakeSerial(clock)
    frame = bgc.encode_command(1, -0.5)
    reports = []
    bgc.run_motion(port, frame, 0.5, report=reports.append)
    assert port.writes == [bgc.ZERO, frame, bgc.ZERO]
    assert 100.5 <= clock.now < 100.6
    assert len(reports) == 1 and "未测量" in reports[0]


@pytest.mark.parametrize("replies, expected_motion_count", [
    ([None, bgc.ACK], 0), ([bgc.ACK, None, bgc.ACK], 1),
])
def test_initial_or_motion_ack_timeout_still_sends_final_zero_without_retry(
        clock, replies, expected_motion_count):
    port = FakeSerial(clock, replies=replies)
    frame = bgc.encode_command(1, 0)
    with pytest.raises(TimeoutError):
        bgc.run_motion(port, frame, 0.5, report=lambda _: None)
    assert port.writes[0] == bgc.ZERO
    assert port.writes[-1] == bgc.ZERO
    assert port.writes.count(frame) == expected_motion_count
    assert len(port.writes) == expected_motion_count + 2


@pytest.mark.parametrize("write_number", [1, 2])
@pytest.mark.parametrize("error_type", [OSError, KeyboardInterrupt])
def test_write_failure_or_ctrl_c_still_attempts_final_zero(clock, write_number, error_type):
    port = FakeSerial(clock, write_failures={write_number: error_type("injected failure")})
    frame = bgc.encode_command(1, 0)
    with pytest.raises(error_type, match="injected"):
        bgc.run_motion(port, frame, 0.5, report=lambda _: None)
    assert port.writes[-1] == bgc.ZERO
    assert len(port.writes) == write_number + 1


def test_final_zero_without_ack_is_reported_as_unconfirmed_stop(clock):
    port = FakeSerial(clock, replies=[bgc.ACK, bgc.ACK, None])
    reports = []
    with pytest.raises(RuntimeError, match="最终零速命令未确认"):
        bgc.run_motion(port, bgc.encode_command(1, 0), 0.2, report=reports.append)
    assert port.writes[-1] == bgc.ZERO
    assert reports == []


def test_final_stop_temporarily_ignores_signals_and_restores_handlers(hardware_guard):
    previous = dict(hardware_guard)
    with pytest.raises(RuntimeError):
        with bgc.final_stop_signals():
            assert all(handler == bgc.signal.SIG_IGN for handler in hardware_guard.values())
            raise RuntimeError("injected")
    assert hardware_guard == previous


@pytest.mark.parametrize("path", [None, "", "/dev/ttyACM0", "/dev/ttyUSB0", "/tmp/serial"])
def test_execute_requires_explicit_by_id_port(path):
    with pytest.raises(ValueError):
        bgc.validate_port(path)


@pytest.mark.parametrize("prefix", bgc.RESERVED_IDS)
def test_reserved_device_identity_rejected_without_resolving_any_device(monkeypatch, prefix):
    with monkeypatch.context() as local:
        local.setattr(Path, "resolve", forbidden)
        with pytest.raises(ValueError, match="现有"):
            bgc.validate_port("/dev/serial/by-id/" + prefix + "if00")


@pytest.mark.parametrize("device", ["/dev/ttyACM0", "/dev/ttyACM4"])
def test_reserved_device_alias_is_rejected(monkeypatch, device):
    with monkeypatch.context() as local:
        local.setattr(Path, "resolve", lambda self, strict=False: Path(device))
        with pytest.raises(ValueError, match="保留"):
            bgc.validate_port("/dev/serial/by-id/usb-dedicated-BGC")


@pytest.mark.parametrize("mode, accepted", [(stat.S_IFCHR, True), (stat.S_IFREG, False)])
def test_port_must_resolve_to_character_device(monkeypatch, mode, accepted):
    with monkeypatch.context() as local:
        local.setattr(Path, "resolve", lambda self, strict=False: Path("/dev/ttyUSB7"))
        local.setattr(Path, "stat", lambda self: SimpleNamespace(st_mode=mode))
        if accepted:
            assert bgc.validate_port("/dev/serial/by-id/usb-dedicated-BGC") == "/dev/ttyUSB7"
        else:
            with pytest.raises(ValueError, match="字符设备"):
                bgc.validate_port("/dev/serial/by-id/usb-dedicated-BGC")


@pytest.mark.parametrize("arguments, expected", [
    (["stop"], "AA 51 00 00 00 00 00 00 55"),
    (["move", "--yaw-rpm", "1", "--pitch-rpm", "-0.5", "--seconds", "1"],
     "AA 51 00 64 00 00 FF CE 55"),
])
def test_default_cli_never_validates_or_opens_hardware(monkeypatch, capsys, arguments, expected):
    monkeypatch.setattr(bgc, "validate_port", forbidden)
    monkeypatch.setattr(bgc, "open_port", forbidden)
    assert bgc.main(arguments) == 0
    output = capsys.readouterr().out
    assert "OFFLINE" in output
    assert expected in output


def test_execute_without_explicit_port_cannot_open_serial(monkeypatch):
    monkeypatch.setattr(bgc, "open_port", forbidden)
    with pytest.raises(ValueError, match="显式"):
        bgc.main(["move", "--yaw-rpm", "1", "--execute"])


@pytest.mark.parametrize("fail_inside_context", [False, True])
def test_serial_configuration_precedes_open_and_port_closes_on_error(monkeypatch, fail_inside_context):
    kwargs_seen = []
    events = []

    class FakePort:
        def open(self):
            assert self.port == "/dev/ttyUSB7"
            assert self.dtr is False and self.rts is False
            events.append("open")

        def close(self):
            events.append("close")

    port = FakePort()

    def serial_factory(**kwargs):
        kwargs_seen.append(kwargs)
        return port

    monkeypatch.setitem(sys.modules, "serial", SimpleNamespace(
        Serial=serial_factory, EIGHTBITS=8, PARITY_NONE="N", STOPBITS_ONE=1))
    try:
        with bgc.open_port("/dev/ttyUSB7") as opened:
            assert opened is port
            if fail_inside_context:
                raise RuntimeError("injected")
    except RuntimeError:
        assert fail_inside_context
    assert events == ["open", "close"]
    assert kwargs_seen == [{
        "port": None, "baudrate": 115200, "bytesize": 8, "parity": "N", "stopbits": 1,
        "timeout": 0.05, "write_timeout": 0.2, "exclusive": True,
        "xonxoff": False, "rtscts": False, "dsrdtr": False,
    }]
