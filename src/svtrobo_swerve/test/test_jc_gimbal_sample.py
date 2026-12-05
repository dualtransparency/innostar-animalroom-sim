"""Offline JC protocol and motion safety tests; no CAN socket may be opened."""

from collections import defaultdict, deque
import copy
import importlib.util
import json
from pathlib import Path
from unittest.mock import patch

import pytest


def forbidden(*args, **kwargs):
    raise AssertionError("Offline tests must not access hardware or run external commands")


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "jc_gimbal_sample.py"
SPEC = importlib.util.spec_from_file_location("jc_gimbal_sample_under_test", SCRIPT)
gimbal = importlib.util.module_from_spec(SPEC)
# Guard the initial import too, so an import-time regression cannot reach hardware.
with patch("socket.socket", side_effect=forbidden), \
        patch("subprocess.Popen", side_effect=forbidden), \
        patch("subprocess.run", side_effect=forbidden), \
        patch("subprocess.check_output", side_effect=forbidden):
    SPEC.loader.exec_module(gimbal)


@pytest.fixture(autouse=True)
def hardware_guard(monkeypatch):
    monkeypatch.setattr(gimbal.socket, "socket", forbidden)
    monkeypatch.setattr(gimbal.subprocess, "Popen", forbidden)
    monkeypatch.setattr(gimbal.subprocess, "run", forbidden)
    monkeypatch.setattr(gimbal.subprocess, "check_output", forbidden)
    monkeypatch.setattr(gimbal, "interfaces", forbidden)


@pytest.fixture
def config():
    return {
        "version": 1,
        "bitrate": 1000000,
        "control_owner": "direct_can",
        "adapter": {"usb_device_path": "/sys/devices/usb1/1-4/1-4.1",
                    "vid": "0c72", "pid": "000c", "channel": 0},
        "axes": {
            "yaw": {"id": 1, "zero_deg": 0.0, "direction": 1,
                    "min_deg": -60.0, "max_deg": 60.0},
            "pitch": {"id": 3, "zero_deg": 0.0, "direction": 1,
                      "min_deg": -30.0, "max_deg": 30.0},
        },
        "max_step_deg": 10.0,
        "max_rpm": 10,
    }


@pytest.fixture
def clock(monkeypatch):
    class Clock:
        now = 100.0

        def monotonic(self):
            return self.now

        def sleep(self, seconds):
            self.now += seconds

    result = Clock()
    monkeypatch.setattr(gimbal.time, "monotonic", result.monotonic)
    monkeypatch.setattr(gimbal.time, "sleep", result.sleep)
    return result


class FakeBus:
    """Small deterministic motor model, retaining the order of reads and writes."""

    def __init__(self, arrive=True, overrides=None, fail_send=None):
        self.positions = {1: 10.0, 3: -5.0}
        self.targets = {1: 150.0, 3: -150.0}  # Deliberately stale setpoints.
        self.enabled = {1: False, 3: False}
        self.arrive = arrive
        self.overrides = defaultdict(deque)
        for key, values in (overrides or {}).items():
            self.overrides[key].extend(values)
        self.fail_send = fail_send
        self.events = []

    @property
    def writes(self):
        return [(node, data) for kind, node, data in self.events if kind == "send"]

    def send(self, frame):
        can_id, data = frame
        node = can_id - 0x600
        self.events.append(("send", node, data))
        if self.fail_send and self.fail_send(node, data):
            raise OSError("injected CAN write failure")
        if data[0] == 0x25:
            self.targets[node] = int.from_bytes(data[1:5], "big", signed=True) / 100
            if self.enabled[node] and self.arrive:
                self.positions[node] = self.targets[node]
        elif data[:3] == bytes.fromhex("2B 00 A0"):
            self.enabled[node] = False
        elif data[:3] == bytes.fromhex("2B 00 A2"):
            self.enabled[node] = True

    def read(self, node, name):
        self.events.append(("read", node, name))
        if self.overrides[node, name]:
            value = self.overrides[node, name].popleft()
            if isinstance(value, BaseException):
                raise value
            return value
        return {"position_deg": self.positions[node], "target_deg": self.targets[node],
                "speed_rpm": 0.0, "error_bits": 0, "voltage_v": 24.0,
                "mode": 2}[name]


def is_register(data, register):
    return data[:4] == bytes([0x2B, 0, register, 0])


@pytest.mark.parametrize("args, expected_id, expected_payload", [
    ((1, 0x04), 0x601, "4B 00 04 00 00 00 00 00"),
    ((3, 0x08, 4), 0x603, "43 00 08 00 00 00 00 00"),
    ((1, 0x60, 2, 2), 0x601, "2B 00 60 00 00 02 00 00"),
    ((3, 0xA0, 2, 1), 0x603, "2B 00 A0 00 00 01 00 00"),
    ((1, 0xA2, 2, 1), 0x601, "2B 00 A2 00 00 01 00 00"),
    ((3, 0x23, 4, -9000), 0x603, "23 00 23 00 FF FF DC D8"),
])
def test_big_endian_register_golden_packets(args, expected_id, expected_payload):
    assert gimbal.request(*args) == (expected_id, bytes.fromhex(expected_payload))


@pytest.mark.parametrize("node, degrees, rpm, torque, payload", [
    (1, 90, 10, 100, "25 00 00 23 28 00 0A 64"),
    (3, -90, 2, 30, "25 FF FF DC D8 00 02 1E"),
    (1, -0.01, 1, 1, "25 FF FF FF FF 00 01 01"),
])
def test_pvt_golden_packets_use_signed_position_and_integer_rpm(
        node, degrees, rpm, torque, payload):
    assert gimbal.pvt(node, degrees, rpm, torque) == (0x600 + node, bytes.fromhex(payload))


@pytest.mark.parametrize("rpm", [0, -1, 0.5, 1.0, True, 65536])
def test_pvt_rejects_nonpositive_or_noninteger_rpm(rpm):
    with pytest.raises(ValueError):
        gimbal.pvt(1, 0, rpm, 30)


@pytest.mark.parametrize("payload, expected", [
    ("2A FF DC D8 FF FE FF 85", (-90.0, -2, -1.23)),
    ("2A 00 23 28 00 0A 00 7B", (90.0, 10, 1.23)),
    ("2A 80 00 00 80 00 80 00", (-83886.08, -32768, -327.68)),
    ("2A 7F FF FF 7F FF 7F FF", (83886.07, 32767, 327.67)),
])
def test_special_feedback_uses_signed_24bit_position_and_integer_rpm(payload, expected):
    reply = gimbal.decode_reply(0x583, bytes.fromhex(payload))
    assert reply["node"] == 3
    assert reply["kind"] == "write_feedback"
    assert (reply["position_deg"], reply["speed_rpm"], reply["current_a"]) == expected


@pytest.mark.parametrize("can_id, data", [
    (0x580, bytes(8)), (0x600, bytes(8)), (0x80000581, bytes(8)),
    (0x581, bytes(7)), (0x581, bytes(9)), (0x581, bytes.fromhex("60 00 00 00 00 00 00 00")),
])
def test_decode_ignores_unrelated_or_malformed_frames(can_id, data):
    assert gimbal.decode_reply(can_id, data) is None


def test_adapter_follows_usb_identity_after_can_interface_renumber(config):
    wanted = dict(config["adapter"], interface="can7")
    chassis = dict(config["adapter"], interface="can0", usb_device_path="/sys/devices/usb1/1-9")
    assert gimbal.resolve_adapter(config, [chassis, wanted]) == "can7"


@pytest.mark.parametrize("key, wrong", [
    ("usb_device_path", "/sys/devices/usb1/1-9"), ("vid", "ffff"),
    ("pid", "ffff"), ("channel", 1),
])
def test_adapter_rejects_wrong_bus_even_when_named_can0(config, key, wrong):
    candidate = dict(config["adapter"], interface="can0")
    candidate[key] = wrong
    with pytest.raises(RuntimeError, match="唯一匹配"):
        gimbal.resolve_adapter(config, [candidate])


@pytest.mark.parametrize("duplicates", [False, True])
def test_adapter_requires_exactly_one_identity_match(config, duplicates):
    found = [dict(config["adapter"], interface=name) for name in ("can1", "can8")] if duplicates else []
    with pytest.raises(RuntimeError, match="唯一匹配"):
        gimbal.resolve_adapter(config, found)


def test_targets_map_offsets_directions_relative_and_absolute_without_mutation(config):
    config["axes"]["yaw"]["zero_deg"] = 100.0
    config["axes"]["pitch"].update(zero_deg=50.0, direction=-1)
    readings = {"yaw": 102.0, "pitch": 47.0}
    commands = {"yaw": 2.0, "pitch": -1.0}
    before = copy.deepcopy((config, readings, commands))
    assert gimbal.targets(config, readings, commands) == {"yaw": 104.0, "pitch": 48.0}
    assert gimbal.targets(config, readings, commands, absolute=True) == {"yaw": 102.0, "pitch": 51.0}
    assert (config, readings, commands) == before


@pytest.mark.parametrize("current, command, absolute", [
    (60.01, 0.0, False), (59.0, 2.0, False), (0.0, -31.0, True),
    (0.0, 10.01, False),
])
def test_targets_reject_current_target_and_step_limit_violations(config, current, command, absolute):
    with pytest.raises(ValueError):
        gimbal.targets(config, {"pitch": current}, {"pitch": command}, absolute)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
@pytest.mark.parametrize("field", ["current", "command"])
def test_targets_reject_nonfinite_values(config, field, value):
    readings = {"yaw": value if field == "current" else 0.0}
    commands = {"yaw": value if field == "command" else 0.0}
    with pytest.raises(ValueError, match="有限"):
        gimbal.targets(config, readings, commands)


def test_targets_recheck_limits_after_encoder_quantization(config):
    config["axes"]["yaw"]["max_deg"] = 1.006
    with pytest.raises(ValueError, match="范围"):
        gimbal.targets(config, {"yaw": 0}, {"yaw": 1.006})
    assert gimbal.targets(config, {"pitch": 20}, {"pitch": 10}) == {"pitch": 30.0}


@pytest.mark.parametrize("commands, nodes, expected", [
    ({"yaw": 2}, [1], {1: 12.0}),
    ({"pitch": 3}, [3], {3: -2.0}),
    ({"yaw": 2, "pitch": 3}, [1, 3], {1: 12.0, 3: -2.0}),
])
def test_move_only_addresses_requested_axes_and_seeds_all_before_enabling(
        config, clock, commands, nodes, expected):
    bus = FakeBus()
    initial = dict(bus.positions)
    result = gimbal.move(bus, config, commands, report=lambda _: None)
    assert set(result) == set(commands)
    assert {node for _, node, _ in bus.events} == set(nodes)
    enable_indices = [i for i, event in enumerate(bus.events)
                      if event[0] == "send" and is_register(event[2], 0xA2)]
    assert len(enable_indices) == len(nodes)
    for node in nodes:
        seed_reads = [i for i, event in enumerate(bus.events) if event == ("read", node, "target_deg")]
        assert len(seed_reads) == 1
        assert seed_reads[0] < min(enable_indices)
        pvt_values = [int.from_bytes(data[1:5], "big", signed=True) / 100
                      for written_node, data in bus.writes if written_node == node and data[0] == 0x25]
        assert pvt_values == [initial[node], expected[node]]
        assert bus.enabled[node]
    goal_events = bus.events[max(enable_indices) + 1:max(enable_indices) + 1 + len(nodes)]
    assert [(kind, node, data[0]) for kind, node, data in goal_events] == [
        ("send", node, 0x25) for node in nodes]
    assert sum(event[0] == "read" and event[2] == "error_bits" for event in bus.events) == 4 * len(nodes)


def assert_both_idle_attempted(bus):
    assert [(node, data[:3]) for node, data in bus.writes[-2:]] == [
        (1, bytes.fromhex("2B 00 A0")), (3, bytes.fromhex("2B 00 A0"))]


def test_move_fault_cleans_up_both_selected_axes(config, clock):
    bus = FakeBus(overrides={(1, "error_bits"): [0, 0x20]})
    with pytest.raises(RuntimeError, match="故障"):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert_both_idle_attempted(bus)


def test_move_timeout_cleans_up_both_selected_axes(config, clock):
    bus = FakeBus(arrive=False)
    with pytest.raises(TimeoutError):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, timeout=1, report=lambda _: None)
    assert_both_idle_attempted(bus)


def test_early_enable_write_failure_still_cleans_both_prepared_axes(config, clock):
    bus = FakeBus(fail_send=lambda node, data: node == 1 and is_register(data, 0xA2))
    with pytest.raises(OSError, match="injected"):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert_both_idle_attempted(bus)
    assert not any(is_register(data, 0xA2) for node, data in bus.writes if node == 3)


def test_idle_cleanup_continues_to_pitch_after_yaw_write_failure(config, clock):
    idle_yaw_calls = 0

    def fail_cleanup(node, data):
        nonlocal idle_yaw_calls
        if node == 1 and is_register(data, 0xA0):
            idle_yaw_calls += 1
            return idle_yaw_calls > 1
        return False

    bus = FakeBus(overrides={(1, "error_bits"): [0, 0x20]}, fail_send=fail_cleanup)
    reports = []
    with pytest.raises(RuntimeError, match="故障"):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=reports.append)
    assert_both_idle_attempted(bus)
    assert any("发送失败" in report and "yaw" in report for report in reports)


@pytest.mark.parametrize("overrides, error", [
    ({(1, "mode"): [2, 1]}, RuntimeError),
    ({(3, "mode"): [2, 1]}, RuntimeError),
    ({(1, "target_deg"): [150.0]}, RuntimeError),
    ({(3, "target_deg"): [-150.0]}, RuntimeError),
    ({(1, "target_deg"): [TimeoutError("seed read timeout")]}, TimeoutError),
    ({(1, "position_deg"): [10.0, 11.0]}, RuntimeError),
])
def test_bad_mode_seed_or_idle_drift_never_enables(config, clock, overrides, error):
    bus = FakeBus(overrides=overrides)
    with pytest.raises(error):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert not any(is_register(data, 0xA2) for _, data in bus.writes)
    assert is_register(bus.writes[-1][1], 0xA0)


@pytest.mark.parametrize("initial, fresh, command", [
    (59.8, 60.2, -1.0),  # Less than 0.5 degree of drift still crosses a bound.
    (10.0, 9.6, 10.0),  # Original goal is now farther than max_step_deg away.
])
def test_small_idle_drift_revalidates_bounds_and_distance_before_seed_or_enable(
        config, clock, initial, fresh, command):
    bus = FakeBus(overrides={(1, "position_deg"): [initial, fresh]})
    with pytest.raises(ValueError):
        gimbal.move(bus, config, {"yaw": command}, report=lambda _: None)
    assert not any(data[0] == 0x25 or is_register(data, 0xA2) for _, data in bus.writes)
    assert is_register(bus.writes[-1][1], 0xA0)


@pytest.mark.parametrize("reply_node", [1, 3])
def test_protocol_error_during_stale_reply_drain_aborts_before_sending(reply_node):
    class FakeSocket:
        def settimeout(self, timeout):
            assert timeout > 0

        def recv(self, size):
            assert size == gimbal.FRAME.size
            return gimbal.FRAME.pack(0x580 + reply_node, 8, bytes.fromhex("80 00 60 00 00 00 00 01"))

        send = forbidden

    bus = gimbal.CanBus.__new__(gimbal.CanBus)
    bus.sock = FakeSocket()
    bus.reject_other_writers = True
    with pytest.raises(RuntimeError, match="协议错误"):
        bus.read(1, "mode")


@pytest.fixture
def bus_with_timed_replies(clock):
    """Exercise real read/receive methods with no socket constructor or hardware."""
    class ReplySocket:
        def __init__(self, replies):
            self.replies = replies
            self.pending = deque()
            self.sent = []
            self.timeout = 0.0

        def settimeout(self, timeout):
            self.timeout = timeout

        def send(self, raw):
            self.sent.append(gimbal.FRAME.unpack(raw))
            self.pending.extend((clock.now + delay, can_id, bytes.fromhex(payload))
                                for delay, can_id, payload in self.replies)
            return len(raw)

        def recv(self, size):
            assert size == gimbal.FRAME.size
            deadline = clock.now + self.timeout
            if self.pending and self.pending[0][0] <= deadline:
                when, can_id, payload = self.pending.popleft()
                clock.now = max(clock.now, when)
                return gimbal.FRAME.pack(can_id, len(payload), payload)
            clock.now = deadline
            raise gimbal.socket.timeout()

    def create(replies):
        bus = gimbal.CanBus.__new__(gimbal.CanBus)
        bus.sock = ReplySocket(replies)
        bus.reject_other_writers = True
        return bus

    return create


@pytest.mark.parametrize("second_payload", [
    "43 00 08 00 00 00 23 1B",  # Captured second position: 89.87 degrees.
    "43 00 08 00 00 00 32 AE",  # Identical replies are still ambiguous.
])
@pytest.mark.parametrize("second_delay", [0.001, 0.020])
def test_duplicate_replies_to_one_query_are_rejected_even_if_identical_or_delayed(
        bus_with_timed_replies, second_payload, second_delay):
    bus = bus_with_timed_replies([
        (0.001, 0x581, "43 00 08 00 00 00 32 AE"),
        (second_delay, 0x581, second_payload),
    ])
    with pytest.raises(RuntimeError):
        bus.read(1, "position_deg")
    assert bus.sock.sent == [(0x601, 8, bytes.fromhex("43 00 08 00 00 00 00 00"))]


def test_single_matching_reply_is_accepted_after_duplicate_observation_window(
        bus_with_timed_replies, clock):
    bus = bus_with_timed_replies([
        (0.001, 0x581, "43 00 08 00 00 00 32 AE"),
        (0.005, 0x583, "43 00 08 00 00 00 23 1B"),  # Different node.
        (0.010, 0x581, "43 00 06 00 00 00 00 00"),  # Different register.
        (0.015, 0x581, "4B 00 08 00 00 00 00 00"),  # Different width.
    ])
    started = clock.now
    assert bus.read(1, "position_deg") == 129.74
    assert clock.now - started >= 0.025
    assert len(bus.sock.sent) == 1


def test_late_first_reply_still_observes_full_duplicate_window(bus_with_timed_replies):
    bus = bus_with_timed_replies([
        (0.240, 0x581, "43 00 08 00 00 00 32 AE"),
        (0.260, 0x581, "43 00 08 00 00 00 23 1B"),
    ])
    with pytest.raises(RuntimeError):
        bus.read(1, "position_deg", timeout=0.25)
    assert len(bus.sock.sent) == 1


@pytest.mark.parametrize("owner", ["bgc", None, "invalid"])
def test_direct_move_api_requires_explicit_control_ownership_before_any_io(config, owner):
    if owner is None:
        config.pop("control_owner")
    else:
        config["control_owner"] = owner
    bus = FakeBus()
    with pytest.raises(RuntimeError, match="BGC"):
        gimbal.move(bus, config, {"yaw": 1}, report=lambda _: None)
    assert bus.events == []


@pytest.mark.parametrize("field, value", [("error_bits", 0x10), ("speed_rpm", 0.31)])
@pytest.mark.parametrize("policy", ["strict", "warn"])
def test_initial_fault_or_motion_refuses_all_writes(config, clock, field, value, policy):
    config["voltage_policy"] = policy
    bus = FakeBus(overrides={(3, field): [value], (1, "voltage_v"): [5.1 if policy == "warn" else 24.0]})
    with pytest.raises(RuntimeError):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert bus.writes == []


@pytest.mark.parametrize("node", [1, 3])
@pytest.mark.parametrize("minimum, voltage", [(None, 5.1), (7.0, 5.1), (12.0, 11.9)])
def test_low_voltage_on_either_axis_refuses_all_writes(config, clock, node, minimum, voltage):
    if minimum is not None:
        config["min_voltage_v"] = minimum
    bus = FakeBus(overrides={(node, "voltage_v"): [voltage]})
    with pytest.raises(RuntimeError, match="电压"):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert bus.writes == []


@pytest.mark.parametrize("minimum", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_minimum_voltage_refuses_all_writes(config, clock, minimum):
    config["min_voltage_v"] = minimum
    bus = FakeBus()
    with pytest.raises(ValueError):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert bus.writes == []


@pytest.mark.parametrize("voltage", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_voltage_feedback_refuses_all_writes(config, clock, voltage):
    bus = FakeBus(overrides={(1, "voltage_v"): [voltage]})
    with pytest.raises(ValueError):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert bus.writes == []


def test_voltage_at_default_minimum_is_accepted(config, clock):
    bus = FakeBus(overrides={(1, "voltage_v"): [7.0]})
    result = gimbal.move(bus, config, {"yaw": 2}, report=lambda _: None)
    assert result["yaw"]["position_deg"] == 12.0


def test_warning_policy_allows_reported_low_voltage_without_altering_reading(config, clock):
    config["voltage_policy"] = "warn"
    bus = FakeBus(overrides={(1, "voltage_v"): [5.1], (3, "voltage_v"): [5.1]})
    reports = []
    result = gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=reports.append)
    assert result["yaw"]["position_deg"] == 12.0
    assert result["pitch"]["position_deg"] == -2.0
    assert sum(line.startswith("WARNING:") and "5.1 V" in line for line in reports) == 2
    initial = next(json.loads(line)["initial"] for line in reports if line.startswith('{"initial":'))
    assert initial["yaw"]["voltage_v"] == initial["pitch"]["voltage_v"] == 5.1


def test_warning_policy_still_stops_on_runtime_motor_fault(config, clock):
    config["voltage_policy"] = "warn"
    bus = FakeBus(overrides={(1, "voltage_v"): [5.1], (1, "error_bits"): [0, 0x400000]})
    with pytest.raises(RuntimeError, match="电机故障"):
        gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, report=lambda _: None)
    assert_both_idle_attempted(bus)


def test_invalid_voltage_policy_refuses_io(config, clock, tmp_path):
    config["voltage_policy"] = "ignore_everything"
    path = tmp_path / "gimbal.json"
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError, match="voltage_policy"):
        gimbal.load_config(path)
    bus = FakeBus()
    with pytest.raises(ValueError, match="voltage_policy"):
        gimbal.move(bus, config, {"yaw": 2}, report=lambda _: None)
    assert not bus.events


def test_release_idles_both_axes_after_success(config, clock):
    bus = FakeBus()
    gimbal.move(bus, config, {"yaw": 2, "pitch": 3}, release=True, report=lambda _: None)
    assert_both_idle_attempted(bus)
    assert not any(bus.enabled.values())


class RecordingBus(FakeBus):
    def __init__(self, clock, **kwargs):
        super().__init__(**kwargs)
        self.clock = clock
        self.references = []

    def send(self, frame):
        node, data = frame[0] - 0x600, frame[1]
        if data[0] == 0x25:
            self.references.append({"time": self.clock.monotonic(), "node": node,
                                    "target": int.from_bytes(data[1:5], "big", signed=True) / 100,
                                    "rpm": int.from_bytes(data[5:7], "big"),
                                    "position": self.positions[node], "enabled": self.enabled[node]})
        super().send(frame)


@pytest.mark.parametrize("commands", [{"yaw": 4}, {"pitch": -3}, {"yaw": 4, "pitch": -2}])
def test_streamed_motion_uses_configured_ids_seeds_then_advances_at_requested_rate(config, clock, commands):
    # Current hardware numbering is the reverse of the generic test fixture.
    config["axes"]["yaw"]["id"], config["axes"]["pitch"]["id"] = 3, 1
    bus = RecordingBus(clock)
    start = dict(bus.positions)
    result = gimbal.move(bus, config, commands, rpm=1, controller_rpm=60, report=lambda _: None)
    ids = {config["axes"][name]["id"] for name in commands}
    assert {node for _, node, _ in bus.events} == ids
    enables = [i for i, event in enumerate(bus.events)
               if event[0] == "send" and is_register(event[2], 0xA2)]
    for node in ids:
        assert bus.events.index(("read", node, "target_deg")) < min(enables)
        references = [r for r in bus.references if r["node"] == node]
        assert references[0]["target"] == start[node]
        active = [r for r in references if r["enabled"]]
        assert active[0]["target"] == start[node]
        assert len(active) > 3
        for previous, current in zip(active, active[1:]):
            assert abs(current["target"] - previous["target"]) <= 6 * (current["time"] - previous["time"]) + 1e-8
        assert all(r["rpm"] == 60 and abs(r["target"] - r["position"]) <= 2 + 1e-8 for r in references)
    for name, amount in commands.items():
        node = config["axes"][name]["id"]
        assert result[name]["position_deg"] == pytest.approx(start[node] + amount)


def test_streamed_axes_share_progress_and_preserve_zero_direction_mapping(config, clock):
    config["axes"]["yaw"].update(zero_deg=5, direction=-1)
    config["axes"]["pitch"].update(zero_deg=-10, direction=1)
    bus = RecordingBus(clock)
    # Absolute camera targets correspond to encoder yaw=14, pitch=-7.
    gimbal.move(bus, config, {"yaw": -9, "pitch": 3}, absolute=True,
                rpm=1, controller_rpm=300, report=lambda _: None)
    yaw = [r for r in bus.references if r["node"] == 1]
    pitch = [r for r in bus.references if r["node"] == 3]
    assert len(yaw) == len(pitch)
    assert yaw[-1]["target"] == 14
    assert pitch[-1]["target"] == -7
    for left, right in zip(yaw, pitch):
        assert (left["target"] - 10) / 4 == pytest.approx((right["target"] + 5) / -2, abs=0.005)


def test_streamed_stuck_axis_caps_lead_and_pauses_both_axes_until_timeout(config, clock):
    class StuckYawBus(RecordingBus):
        def send(self, frame):
            old_yaw = self.positions[1]
            super().send(frame)
            self.positions[1] = old_yaw

    bus = StuckYawBus(clock)
    with pytest.raises(TimeoutError):
        gimbal.move(bus, config, {"yaw": 8, "pitch": 4}, rpm=1, controller_rpm=60,
                    timeout=2, report=lambda _: None)
    yaw = [r["target"] for r in bus.references if r["node"] == 1]
    pitch = [r["target"] for r in bus.references if r["node"] == 3]
    assert max(yaw) == pytest.approx(12)
    assert max(pitch) == pytest.approx(-4)
    assert len(set(yaw[-5:])) == len(set(pitch[-5:])) == 1
    assert all(abs(r["target"] - r["position"]) <= 2 + 1e-8 for r in bus.references)
    assert_both_idle_attempted(bus)


def test_reference_ramp_discards_late_time_and_pauses_on_tracking_departure():
    ramp = gimbal.ReferenceRamp({"yaw": 0, "pitch": 0}, {"yaw": 20, "pitch": -10}, 1)
    assert ramp.advance({"yaw": 0, "pitch": 0}, 50) == {"yaw": 0.6, "pitch": -0.3}
    assert ramp.advance({"yaw": 0.6, "pitch": -0.3}, -3) == {"yaw": 0.6, "pitch": -0.3}
    # A displaced joint holds the complete shared reference, with no catch-up.
    assert ramp.advance({"yaw": -2, "pitch": -0.3}, 0.1) == {"yaw": 0.6, "pitch": -0.3}
    assert ramp.advance({"yaw": 0.6, "pitch": -0.3}, 0.1) == {"yaw": 1.2, "pitch": -0.6}


def test_streamed_small_goal_is_fully_sent_before_arrival_is_accepted(config, clock):
    bus = RecordingBus(clock)
    result = gimbal.move(bus, config, {"yaw": 0.2}, rpm=1, controller_rpm=60, report=lambda _: None)
    assert result["yaw"]["position_deg"] == pytest.approx(10.2)
    assert bus.references[-1]["target"] == pytest.approx(10.2)


@pytest.mark.parametrize("overrides, error, both_prepared", [
    ({(1, "error_bits"): [0, 0, 0x400000]}, RuntimeError, True),
    ({(3, "position_deg"): [-5, -5, TimeoutError("lost feedback")]}, TimeoutError, True),
    ({(1, "target_deg"): [150.0]}, RuntimeError, False),
])
def test_streamed_fault_or_feedback_failure_cleans_up_prepared_axes(config, clock, overrides, error, both_prepared):
    bus = RecordingBus(clock, overrides=overrides)
    with pytest.raises(error):
        gimbal.move(bus, config, {"yaw": 8, "pitch": 4}, controller_rpm=60, report=lambda _: None)
    if both_prepared:
        assert_both_idle_attempted(bus)
    else:
        assert is_register(bus.writes[-1][1], 0xA0)


@pytest.mark.parametrize("value", [0, 2, 29, 601, 60.0, True])
def test_invalid_controller_rpm_never_reads_or_writes_hardware(config, clock, value):
    bus = FakeBus()
    with pytest.raises(ValueError, match="controller_rpm"):
        gimbal.move(bus, config, {"yaw": 2}, controller_rpm=value, report=lambda _: None)
    assert not bus.events


def test_streamed_offline_cli_reports_plan_without_final_target_frames(config, tmp_path, monkeypatch, capsys):
    path = tmp_path / "config.json"
    path.write_text(json.dumps(config))
    for name in ("resolve_adapter", "verify_link", "adapter_lock", "CanBus"):
        monkeypatch.setattr(gimbal, name, forbidden)
    assert gimbal.main(["move", "--pitch-deg", "10", "--rpm", "1", "--controller-rpm", "60",
                        "--config", str(path)]) == 0
    output = capsys.readouterr().out
    assert "OFFLINE" in output and "分段轨迹概要" in output
    assert "#" not in output
    summary = json.loads(output.splitlines()[-1])
    assert summary["controller_rpm"] == 60
    assert summary["reference_speed_deg_s"] == 6
    assert summary["encoder_targets_deg"] == {"pitch": 10}


@pytest.mark.parametrize("arguments, frames", [
    (["status"], ["601#4300080000000000", "603#4300080000000000"]),
    (["stop"], ["601#2B00A00000010000", "603#2B00A00000010000"]),
    (["move", "--yaw-deg", "-2"], ["601#25FFFFFF3800021E"]),
    (["move", "--yaw-deg", "2", "--pitch-deg", "-3"],
     ["601#25000000C800021E", "603#25FFFFFED400021E"]),
])
def test_default_cli_is_offline_and_prints_expected_frames(
        config, tmp_path, monkeypatch, capsys, arguments, frames):
    config["control_owner"] = "bgc"
    config_path = tmp_path / "gimbal.json"
    config_path.write_text(json.dumps(config))
    for name in ("resolve_adapter", "verify_link", "adapter_lock", "CanBus"):
        monkeypatch.setattr(gimbal, name, forbidden)
    assert gimbal.main([*arguments, "--config", str(config_path)]) == 0
    output = capsys.readouterr().out
    assert "OFFLINE" in output
    assert [line for line in output.splitlines() if "#" in line] == frames


@pytest.mark.parametrize("arguments", [["move", "--yaw-deg", "1"], ["stop"]])
def test_bgc_owner_rejects_execute_motion_cli_before_any_hardware_io(
        config, tmp_path, monkeypatch, arguments):
    config["control_owner"] = "bgc"
    config_path = tmp_path / "gimbal.json"
    config_path.write_text(json.dumps(config))
    for name in ("resolve_adapter", "verify_link", "adapter_lock", "CanBus"):
        monkeypatch.setattr(gimbal, name, forbidden)
    with pytest.raises(RuntimeError, match="BGC"):
        gimbal.main([*arguments, "--execute", "--config", str(config_path)])


def test_execute_stop_bypasses_move_lock_and_closes_fake_bus(config, tmp_path, monkeypatch):
    config_path = tmp_path / "gimbal.json"
    config_path.write_text(json.dumps(config))
    bus = FakeBus()
    closed = []
    checked_links = []
    monkeypatch.setattr(bus, "close", lambda: closed.append(True), raising=False)
    monkeypatch.setattr(bus, "observe", forbidden, raising=False)
    monkeypatch.setattr(gimbal, "resolve_adapter", lambda _: "can7")
    monkeypatch.setattr(gimbal, "verify_link", checked_links.append)
    monkeypatch.setattr(gimbal, "adapter_lock", forbidden)

    def open_fake_bus(interface, reject_other_writers=True):
        assert interface == "can7"
        assert reject_other_writers
        return bus

    monkeypatch.setattr(gimbal, "CanBus", open_fake_bus)
    assert gimbal.main(["stop", "--execute", "--config", str(config_path)]) == 0
    assert_both_idle_attempted(bus)
    assert len(bus.events) == 2
    assert checked_links == ["can7"]
    assert closed == [True]


def test_import_has_no_socket_or_subprocess_side_effects():
    imported = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(imported)
    assert callable(imported.main)
