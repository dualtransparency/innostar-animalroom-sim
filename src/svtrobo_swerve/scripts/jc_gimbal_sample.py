#!/usr/bin/env python3
"""JC two-axis camera example. Python stdlib + Linux SocketCAN; no import side effects.

Default is offline. --execute permits bus I/O; status only reads registers.
Reference: supplied JC CAN V2.4 and BGC manuals. No ROS dependency.
"""
import argparse
from contextlib import contextmanager, nullcontext
import fcntl
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time


FRAME = struct.Struct("=IB3x8s")
REGISTERS = {
    "voltage_v": (0x04, 2, False, 10),
    "current_a": (0x05, 2, True, 100),
    "speed_rpm": (0x06, 4, True, 100),
    "position_deg": (0x08, 4, True, 100),
    "driver_temperature_c": (0x0A, 2, False, 10),
    "motor_temperature_c": (0x0B, 2, False, 10),
    "error_bits": (0x0C, 4, False, 1),
    "mode": (0x60, 2, False, 1),
    "target_deg": (0x23, 4, True, 100),
}


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("数值必须有限，不能是 NaN/Inf")
    return value


def node_id(value):
    if type(value) is not int or not 1 <= value <= 127:
        raise ValueError("JC 电机 ID 必须为 1..127 的整数")
    return value


def request(node, register, width=2, value=None):
    """JC uses BIG endian, despite CANopen-like IDs/opcodes."""
    node_id(node)
    if width not in (2, 4) or not 0 <= register <= 0xFFFF:
        raise ValueError("寄存器/长度无效")
    opcode = {2: 0x4B, 4: 0x43}[width] if value is None else {2: 0x2B, 4: 0x23}[width]
    payload = bytes(width) if value is None else int(value).to_bytes(width, "big", signed=value < 0)
    return 0x600 + node, bytes([opcode]) + register.to_bytes(2, "big") + b"\0" + payload.ljust(4, b"\0")


def pvt(node, degrees, rpm, torque_percent):
    node_id(node)
    if type(rpm) is not int or not 1 <= rpm <= 65535:
        raise ValueError("PVT 速度必须是正整数 rpm（1 rpm = 6°/s）")
    if type(torque_percent) is not int or not 1 <= torque_percent <= 100:
        raise ValueError("PVT 力矩百分比必须为 1..100")
    position = round(finite(degrees) * 100)
    return 0x600 + node, b"\x25" + position.to_bytes(4, "big", signed=True) + rpm.to_bytes(2, "big") + bytes([torque_percent])


def decode_reply(can_id, data):
    if not 0x581 <= can_id <= 0x5FF or len(data) != 8:
        return None
    result = {"node": can_id - 0x580}
    if data[0] == 0x2A:
        result.update(position_deg=int.from_bytes(data[1:4], "big", signed=True) / 100,
                      speed_rpm=int.from_bytes(data[4:6], "big", signed=True),
                      current_a=int.from_bytes(data[6:8], "big", signed=True) / 100,
                      kind="write_feedback")
    elif data[0] in (0x4B, 0x43):
        result.update(kind="register", register=int.from_bytes(data[1:3], "big"),
                      width=2 if data[0] == 0x4B else 4, data=data[4:])
    elif data[0] == 0x80:
        result.update(kind="protocol_error", raw=data.hex())
    else:
        return None
    return result


def interfaces(net_root=Path("/sys/class/net")):
    """Enumerate identity, never configure interfaces or send frames."""
    result = []
    for path in sorted(net_root.iterdir()):
        try:
            if int((path / "type").read_text()) != 280:  # ARPHRD_CAN
                continue
            device = (path / "device").resolve(strict=True)
            usb = next(p for p in (device, *device.parents) if (p / "idVendor").exists())
            result.append({"interface": path.name, "usb_device_path": str(usb),
                           "usb_interface": device.name,
                           "vid": (usb / "idVendor").read_text().strip(),
                           "pid": (usb / "idProduct").read_text().strip(),
                           "channel": int((path / "dev_id").read_text().strip(), 0),
                           "product": (usb / "product").read_text().strip()})
        except (OSError, StopIteration, ValueError):
            continue
    return result


def resolve_adapter(config, found=None):
    identity = config["adapter"]
    keys = ("usb_device_path", "vid", "pid", "channel")
    matches = [item for item in (interfaces() if found is None else found)
               if all(item.get(key) == identity.get(key) for key in keys)]
    if len(matches) != 1:
        raise RuntimeError("云台 USB 身份未唯一匹配；运行 interfaces 核对配置，不能回退到 can0")
    return matches[0]["interface"]


def verify_link(interface):
    links = json.loads(subprocess.check_output(
        ["/usr/sbin/ip", "-details", "-json", "link", "show", "dev", interface], text=True))
    info = links[0].get("linkinfo", {})
    can = info.get("info_data", {})
    if (info.get("info_kind") != "can" or "UP" not in links[0].get("flags", [])
            or can.get("bittiming", {}).get("bitrate") != 1000000
            or can.get("state") != "ERROR-ACTIVE" or links[0].get("mtu") != 16):
        raise RuntimeError(f"{interface} 尚未为 UP/ERROR-ACTIVE/经典 CAN 1 Mbps；本程序不自动改接口")


@contextmanager
def adapter_lock(interface):
    runtime = Path(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"))
    with (runtime / f"jc-gimbal-{interface}.lock").open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("另一个云台 sample 正在使用此接口") from exc
        yield


class CanBus:
    def __init__(self, interface, reject_other_writers=True):
        self.reject_other_writers = reject_other_writers
        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.settimeout(0.2)
        self.sock.bind((interface,))

    def close(self):
        self.sock.close()

    def send(self, frame):
        can_id, data = frame
        self.sock.send(FRAME.pack(can_id, len(data), data))

    def receive(self, timeout):
        self.sock.settimeout(max(timeout, 0.0001))
        try:
            raw = self.sock.recv(FRAME.size)
        except socket.timeout:
            return None
        if len(raw) != FRAME.size:
            return None
        can_id, length, data = FRAME.unpack(raw)
        # No receive-own-messages; other local processes also count as competing writers.
        if self.reject_other_writers and 0x601 <= can_id <= 0x67F:
            raise RuntimeError("检测到其他 JC 控制源（可能为 BGC）；不能同时直连控制")
        if can_id & 0xE0000000 or length != 8:  # Reject EFF/RTR/error frames.
            return None
        if 0x581 <= can_id <= 0x5FF and data[0] == 0x80:
            raise RuntimeError(f"电机 {can_id - 0x580} 协议错误：{data.hex()}")
        return can_id, data

    def observe(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.receive(deadline - time.monotonic())

    def read(self, node, name, timeout=0.25):
        register, width, signed, scale = REGISTERS[name]
        # Drain queued acknowledgements/old replies before a fresh request; bounded.
        for _ in range(256):
            if self.receive(0.0001) is None:
                break
        else:
            raise RuntimeError("总线持续繁忙，无法排除旧反馈")
        self.send(request(node, register, width))
        deadline = time.monotonic() + timeout
        answer = None
        while time.monotonic() < deadline:
            frame = self.receive(deadline - time.monotonic())
            if frame is None:
                continue
            reply = decode_reply(*frame)
            if not reply or reply["node"] != node:
                continue
            if reply["kind"] == "protocol_error":
                raise RuntimeError(f"电机 {node} 协议错误：{reply['raw']}")
            if (reply["kind"] == "register" and reply["register"] == register
                    and reply["width"] == width):
                value = int.from_bytes(reply["data"][:width], "big", signed=signed) / scale
                if answer is not None:
                    raise RuntimeError(
                        f"电机 ID {node} 同一次 {name} 查询收到多个回复 ({answer}, {value})；"
                        "疑似两台电机使用相同 ID，禁止使能，需逐台修改地址")
                answer = value
                # Two factory-default ID=1 motors were found on this host. Do not
                # return the first reply and silently drain the second next time.
                deadline = time.monotonic() + 0.025
        if answer is not None:
            return answer
        raise TimeoutError(f"电机 {node} 读取 {name} 超时；未自动重试/切换 ID")


def load_config(path):
    config = json.loads(Path(path).read_text())
    if config.get("version") != 1 or config.get("bitrate") != 1000000:
        raise ValueError("仅支持 version=1、bitrate=1000000 配置")
    ids = []
    for name in ("yaw", "pitch"):
        axis = config["axes"][name]
        ids.append(node_id(axis["id"]))
        if axis["direction"] not in (-1, 1):
            raise ValueError("direction 必须为 ±1")
        for key in ("zero_deg", "min_deg", "max_deg"):
            finite(axis[key])
        if axis["min_deg"] >= axis["max_deg"]:
            raise ValueError("角度上下限无效")
    if len(set(ids)) != 2:
        raise ValueError("两轴 ID 不能重复")
    if not 0 < finite(config["max_step_deg"]) <= 180:
        raise ValueError("max_step_deg 应在 (0,180] 内")
    if type(config["max_rpm"]) is not int or not 1 <= config["max_rpm"] <= 60:
        raise ValueError("max_rpm 应为 1..60 整数")
    if not 7 <= finite(config.get("min_voltage_v", 7)) <= 24:
        raise ValueError("min_voltage_v 不能低于资料中的最低工作电压 7 V")
    if config.get("voltage_policy", "strict") not in ("strict", "warn"):
        raise ValueError("voltage_policy 必须为 strict 或 warn")
    return config


def targets(config, readings, commands, absolute=False):
    result = {}
    for name, value in commands.items():
        axis = config["axes"][name]
        current = finite(readings[name])
        camera_current = (current - axis["zero_deg"]) * axis["direction"]
        camera_target = finite(value) if absolute else camera_current + finite(value)
        encoder_target = round((axis["zero_deg"] + axis["direction"] * camera_target) * 100) / 100
        quantized_target = (encoder_target - axis["zero_deg"]) * axis["direction"]
        if (not axis["min_deg"] <= camera_current <= axis["max_deg"]
                or not axis["min_deg"] <= quantized_target <= axis["max_deg"]):
            raise ValueError(f"{name} 当前/目标超出配置范围；先核对编码器零位和实际机械行程")
        if abs(encoder_target - current) > config["max_step_deg"] + 1e-8:
            raise ValueError(f"{name} 单次位移超过 {config['max_step_deg']}°")
        result[name] = encoder_target
    return result


def snapshot(bus, config, names):
    return {name: {field: bus.read(config["axes"][name]["id"], field)
                   for field in ("position_deg", "speed_rpm", "error_bits", "voltage_v", "mode")}
            for name in names}


def idle_best_effort(bus, config, names):
    errors = []
    for name in names:
        try:
            bus.send(request(config["axes"][name]["id"], 0xA0, value=1))
        except Exception as exc:
            errors.append(f"{name}: {exc}")
    return errors


class ReferenceRamp:
    """Common path progress, in encoder centidegrees, bounded by fresh feedback.

    This limits commanded reference progression, not the motor's physical speed.
    A host scheduling delay is discarded instead of accumulating catch-up motion.
    """

    def __init__(self, start, goal, rpm):
        self.start = {name: round(finite(value) * 100) for name, value in start.items()}
        self.delta = {name: round(finite(goal[name]) * 100) - value
                      for name, value in self.start.items()}
        self.length = max(abs(value) for value in self.delta.values())
        self.progress = 0
        self.rate = rpm * 6  # Requested reference speed, degrees/second.

    @property
    def complete(self):
        return self.progress == self.length

    @property
    def reference(self):
        return {name: (start + (1 if self.delta[name] >= 0 else -1)
                       * (self.progress * abs(self.delta[name]) // self.length
                          if self.length else 0)) / 100
                for name, start in self.start.items()}

    def advance(self, positions, elapsed):
        positions = {name: finite(positions[name]) for name in self.start}
        previous = self.reference
        # Pause the shared path if either axis has departed from its reference.
        if any(abs(previous[name] - positions[name]) > 2.0 + 1e-9 for name in previous):
            return previous
        step = math.floor(self.rate * min(max(finite(elapsed), 0.0), 0.1) * 100 + 1e-9)
        allowed = min(self.length, self.progress + step)
        for name, delta in self.delta.items():
            if delta:
                direction = 1 if delta > 0 else -1
                room = direction * (positions[name] * 100 - self.start[name]) + 200
                # Conservative bound: quantization of a smaller-axis target is
                # toward its start, so the sent point cannot exceed this room.
                allowed = min(allowed, math.floor(room * self.length / abs(delta) + 1e-9))
        self.progress = max(self.progress, allowed)
        return self.reference


def move(bus, config, commands, rpm=2, torque=30, absolute=False,
         timeout=15.0, release=False, report=print, *, controller_rpm=None):
    """Coordinated dispatch; onboard trapezoids are independent, not hardware sync."""
    if config.get("control_owner") != "direct_can":
        raise RuntimeError("当前由 BGC 增稳板控制，请使用 bgc_gimbal_sample.py；不能同时直控电机")
    minimum_voltage = finite(config.get("min_voltage_v", 7))
    if not 7 <= minimum_voltage <= 24:
        raise ValueError("min_voltage_v 必须在 7..24 V 之间")
    voltage_policy = config.get("voltage_policy", "strict")
    if voltage_policy not in ("strict", "warn"):
        raise ValueError("voltage_policy 必须为 strict 或 warn")
    if not commands or any(name not in config["axes"] for name in commands):
        raise ValueError("必须指定 yaw 和/或 pitch")
    if type(rpm) is not int or not 1 <= rpm <= config["max_rpm"]:
        raise ValueError("速度超过配置范围")
    if controller_rpm is not None and (type(controller_rpm) is not int or not 30 <= controller_rpm <= 600):
        raise ValueError("controller_rpm 必须为 30..600 整数；rpm 单独限制主机参考轨迹速度")
    wire_rpm = rpm if controller_rpm is None else controller_rpm
    if type(torque) is not int or not 1 <= torque <= 100:
        raise ValueError("力矩百分比必须为 1..100")
    if not 1 <= finite(timeout) <= 60:
        raise ValueError("超时应为 1..60 秒")
    initial = snapshot(bus, config, commands)
    for name, state in initial.items():
        if finite(state["voltage_v"]) < minimum_voltage:
            warning = (f"{name} 电压反馈 {state['voltage_v']} V，低于配置参考值 "
                       f"{minimum_voltage} V；反馈尚未与端子实测核对")
            if voltage_policy == "strict":
                raise RuntimeError(warning + "，软件检查阻断，未使能")
            report("WARNING: " + warning + "；按配置仅告警，继续检查电机故障和运动反馈")
        if state["error_bits"] or abs(state["speed_rpm"]) > 0.3:
            raise RuntimeError(f"{name} 有电机故障或仍在运动: {state}")
    goal = targets(config, {n: s["position_deg"] for n, s in initial.items()}, commands, absolute)
    report(json.dumps({"initial": initial, "encoder_targets_deg": goal}, ensure_ascii=False))
    touched = []
    success = False
    seeded = {}
    try:
        # Do not enable against an old stored setpoint. Confirm mode and seed target first.
        for name in commands:
            node = config["axes"][name]["id"]
            touched.append(name)
            bus.send(request(node, 0xA0, value=1))
            bus.send(request(node, 0x60, value=2))
            if bus.read(node, "mode") != 2:
                raise RuntimeError(f"{name}: 无法确认位置梯形模式")
            current = bus.read(node, "position_deg")
            if abs(current - initial[name]["position_deg"]) > 0.5:
                raise RuntimeError(f"{name}: 进入空闲后姿态发生变化，请支撑云台再检查")
            axis = config["axes"][name]
            camera_goal = (goal[name] - axis["zero_deg"]) * axis["direction"]
            targets(config, {name: current}, {name: camera_goal}, absolute=True)
            bus.send(pvt(node, current, wire_rpm, torque))
            if abs(bus.read(node, "target_deg") - current) > 0.02:
                raise RuntimeError(f"{name}: 空闲状态未接受当前位置目标，不能使能")
            seeded[name] = round(current * 100) / 100
        ramp = ReferenceRamp(seeded, goal, rpm) if controller_rpm is not None else None
        for name in commands:
            bus.send(request(config["axes"][name]["id"], 0xA2, value=1))
        # Streamed mode first holds the seeded pose; no final-target jump at enable.
        first_reference = ramp.reference if ramp is not None else goal
        for name in commands:
            bus.send(pvt(config["axes"][name]["id"], first_reference[name], wire_rpm, torque))
        previous_tick = time.monotonic()
        deadline = time.monotonic() + timeout
        consecutive = 0
        while time.monotonic() < deadline:
            arrived = True
            feedback = {}
            for name in commands:
                node = config["axes"][name]["id"]
                position = bus.read(node, "position_deg")
                speed = bus.read(node, "speed_rpm")
                fault = bus.read(node, "error_bits")
                feedback[name] = {"position_deg": position, "speed_rpm": speed}
                if fault:
                    raise RuntimeError(f"{name}: 电机故障 0x{int(fault):08X}")
                # Enforce sample envelope on feedback as well as commanded target.
                targets(config, {name: position}, {name: 0.0})
                arrived &= abs(position - goal[name]) <= 0.5 and abs(speed) <= 0.3
            if ramp is not None:
                arrived &= ramp.complete
                now = time.monotonic()
                reference = ramp.advance({name: state["position_deg"] for name, state in feedback.items()},
                                         now - previous_tick)
                previous_tick = now
                # Read every selected axis before advancing either. A lagging axis
                # pauses their shared progress instead of queueing distant goals.
                for name in commands:
                    bus.send(pvt(config["axes"][name]["id"], reference[name], wire_rpm, torque))
                report(json.dumps({"feedback": feedback, "reference_deg": reference,
                                   "reference_speed_deg_s": rpm * 6, "controller_rpm": controller_rpm},
                                  ensure_ascii=False))
            else:
                report(json.dumps({"feedback": feedback}, ensure_ascii=False))
            consecutive = consecutive + 1 if arrived else 0
            if consecutive >= 3:
                success = True
                return feedback
            time.sleep(0.1)
        raise TimeoutError("未在时限内获得连续三次到位反馈")
    finally:
        if touched and (not success or release):
            errors = idle_best_effort(bus, config, touched)
            report("已尝试空闲/失能；不是机械制动。" + ("发送失败: " + "; ".join(errors) if errors else ""))
        elif success:
            report("到位；所选轴继续保持目标。退出程序不会失能，释放用 stop --execute。")


def default_config():
    here = Path(__file__).resolve()
    source = here.parent.parent / "config" / "jc_gimbal.json"
    installed = here.parents[2] / "share" / "svtrobo_swerve" / "config" / "jc_gimbal.json"
    return source if source.exists() else installed


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("interfaces", "setup", "status", "move", "stop"))
    parser.add_argument("--config", type=Path, default=default_config())
    parser.add_argument("--execute", action="store_true", help="允许真实 CAN I/O；默认离线")
    parser.add_argument("--yaw-deg", type=finite, help="水平轴角度；默认相对当前姿态")
    parser.add_argument("--pitch-deg", type=finite, help="俯仰轴角度；默认相对当前姿态")
    parser.add_argument("--absolute", action="store_true", help="输入相对配置 zero_deg 的绝对角度")
    parser.add_argument("--rpm", type=int, default=2, help="目标速度；默认 2 = 12°/s，分段模式限制主机参考轨迹")
    parser.add_argument("--controller-rpm", type=int,
                        help="30..600：启用主机分段轨迹，单独设置电机内部 PVT 速度限值")
    parser.add_argument("--torque-percent", type=int, default=30)
    parser.add_argument("--timeout", type=finite, default=15)
    parser.add_argument("--release", action="store_true", help="到位后失能；俯仰可能因重力下落")
    parser.add_argument("--axis", choices=("yaw", "pitch", "both"), default="both", help="status/stop 轴")
    args = parser.parse_args(argv)
    if args.command == "interfaces":
        print(json.dumps(interfaces(), ensure_ascii=False, indent=2))
        return 0
    config = load_config(args.config)
    if args.command == "setup":
        interface = resolve_adapter(config)
        print(f"已匹配 {interface}，仅打印命令，不执行；保持 USB 插口不变。")
        print(f"sudo ip link set dev {interface} type can bitrate 1000000 restart-ms 0")
        print(f"sudo ip link set dev {interface} up")
        return 0
    commands = {name: val for name, val in (("yaw", args.yaw_deg), ("pitch", args.pitch_deg)) if val is not None}
    names = ("yaw", "pitch") if args.axis == "both" else (args.axis,)
    if args.command == "move":
        if not commands:
            parser.error("move 需要 --yaw-deg 和/或 --pitch-deg")
        if not 1 <= args.rpm <= config["max_rpm"] or not 1 <= args.torque_percent <= 100 or not 1 <= args.timeout <= 60:
            parser.error("速度、力矩百分比或超时超出范围")
        if args.controller_rpm is not None and not 30 <= args.controller_rpm <= 600:
            parser.error("controller-rpm 必须为 30..600 整数")
    if not args.execute:
        print("OFFLINE：未打开 CAN。当前位置仅以配置零位代入演示，真机执行会先读取当前位置。")
        if args.command == "move":
            simulated = {name: config["axes"][name]["zero_deg"] for name in commands}
            goal = targets(config, simulated, commands, args.absolute)
            if args.controller_rpm is not None:
                frames = []
                print("分段轨迹概要：真实参考序列依赖实时反馈；此处不输出可直接发送的终点帧。")
                print(json.dumps({"encoder_targets_deg": goal, "controller_rpm": args.controller_rpm,
                                  "reference_speed_deg_s": args.rpm * 6, "max_reference_lead_deg": 2.0,
                                  "axes": {name: config["axes"][name]["id"] for name in commands}},
                                 ensure_ascii=False))
            else:
                frames = [pvt(config["axes"][name]["id"], target, args.rpm, args.torque_percent)
                          for name, target in goal.items()]
                print("仅显示最终 PVT 帧；真实执行还会检查反馈、设置模式、预装当前位置并使能：")
        else:
            frames = [request(config["axes"][name]["id"], 0x08, 4) if args.command == "status"
                      else request(config["axes"][name]["id"], 0xA0, value=1) for name in names]
        for can_id, data in frames:
            print(f"{can_id:03X}#{data.hex().upper()}")
        return 0
    if args.command in ("move", "stop") and config.get("control_owner") != "direct_can":
        raise RuntimeError("BGC 已连接并供电：禁止直连 CAN 运动/失能；请使用 BGC 串口 sample")
    interface = resolve_adapter(config)
    verify_link(interface)
    # An explicit release must remain usable from a second terminal during move.
    # The running mover observes these foreign commands and aborts its trajectory.
    with (nullcontext() if args.command == "stop" else adapter_lock(interface)):
        bus = CanBus(interface, reject_other_writers=args.command != "status")
        try:
            if args.command == "stop":
                errors = idle_best_effort(bus, config, names)
                if errors:
                    raise RuntimeError("; ".join(errors))
                print("空闲/失能帧已发送，未确认物理停稳；俯仰可能下落。")
            else:
                bus.observe(0.25)
                if args.command == "status":
                    print(json.dumps(snapshot(bus, config, names), ensure_ascii=False, indent=2))
                else:
                    move(bus, config, commands, args.rpm, args.torque_percent,
                         args.absolute, args.timeout, args.release, controller_rpm=args.controller_rpm)
        finally:
            bus.close()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as error:
        print(f"云台 sample 结束：{error or '用户中断'}", file=sys.stderr)
        sys.exit(1)
