#!/usr/bin/env python3
"""BGC 云台串口短时速度示例；默认离线，--execute 才打开显式指定的串口。

依据 BGC 主控使用说明第 9 页。ACK 仅表示命令接收，不是角度或停稳反馈。
Ctrl+C/SIGTERM 会尝试零速并等待 ACK；通信中断时软件无法保证停机。
"""
import argparse
from contextlib import contextmanager
import math
from pathlib import Path
import signal
import stat
import struct
import sys
import time


ACK = bytes.fromhex("AA5155")
ACK_TIMEOUT = 0.4
RESERVED_DEVICES = {f"/dev/ttyACM{i}" for i in range(5)}
RESERVED_IDS = ("usb-1a86_USB_Single_Serial_5A99022501-",
                "usb-wch.cn_USB_Quad_Serial_0123456789-")


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("数值不能是 NaN/Inf")
    return value


def encode_command(yaw_rpm, pitch_rpm):
    values = [finite(yaw_rpm), finite(pitch_rpm)]
    if any(abs(value) > 3 for value in values):
        raise ValueError("本短时样例每轴速度限制为 ±3 rpm")
    yaw, pitch = (round(value * 100) for value in values)
    return b"\xaa\x51" + struct.pack(">hhh", yaw, 0, pitch) + b"\x55"


ZERO = encode_command(0, 0)


def validate_motion(yaw_rpm, pitch_rpm, seconds):
    frame = encode_command(yaw_rpm, pitch_rpm)
    seconds = finite(seconds)
    if not 0.1 <= seconds <= 3:
        raise ValueError("短时运行 seconds 必须为 0.1..3 秒")
    yaw, _, pitch = struct.unpack(">hhh", frame[2:8])
    yaw, pitch = yaw / 100, pitch / 100
    if yaw == 0 and pitch == 0:
        raise ValueError("速度量化为 0.01 rpm 后均为零；请使用 stop")
    if any(abs(rpm) * 6 * seconds > 10 + 1e-9 for rpm in (yaw, pitch)):
        raise ValueError("每轴速度×时间的指令角度积分不能超过 10°")
    return frame, yaw, pitch


def validate_port(port):
    if not port:
        raise ValueError("执行必须显式提供 --port /dev/serial/by-id/<BGC适配器>")
    path = Path(port)
    if path.parent != Path("/dev/serial/by-id"):
        raise ValueError("仅接受显式 /dev/serial/by-id/ 路径，不接受 ttyACM* 或自动选择")
    if any(path.name.startswith(prefix) for prefix in RESERVED_IDS):
        raise ValueError("该 USB 串口属于现有升降/底盘设备，不能用于 BGC")
    resolved = path.resolve(strict=True)
    if str(resolved) in RESERVED_DEVICES:
        raise ValueError("ttyACM0..4 及其别名保留给现有升降/底盘设备")
    if not stat.S_ISCHR(resolved.stat().st_mode):
        raise ValueError("指定路径不是串口字符设备")
    return str(resolved)


def send_checked(port, frame, timeout=ACK_TIMEOUT):
    """一次发送，无运动重试；清理旧 ACK，容许本次 ACK 分片到达。"""
    port.reset_input_buffer()
    deadline = time.monotonic() + timeout
    if port.write(frame) != len(frame):
        raise IOError("串口写入不完整；不会重试运动指令")
    received = bytearray()
    while time.monotonic() < deadline:
        port.timeout = min(0.05, max(0, deadline - time.monotonic()))
        received.extend(port.read(1))
        if ACK in received:
            return
        if len(received) > 128:
            del received[:-2]
    raise TimeoutError("未收到 BGC ACK AA 51 55；不代表实际角度或停稳状态")


@contextmanager
def final_stop_signals():
    """最终零速的有限等待期间避免第二次中断截断停止尝试。"""
    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        for sig in previous:
            signal.signal(sig, signal.SIG_IGN)
        yield
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def run_motion(port, frame, seconds, report=print):
    try:
        send_checked(port, ZERO)
        deadline = time.monotonic() + seconds
        send_checked(port, frame, timeout=min(ACK_TIMEOUT, seconds))
        while time.monotonic() < deadline:
            time.sleep(min(0.02, max(0, deadline - time.monotonic())))
    finally:
        try:
            with final_stop_signals():
                send_checked(port, ZERO)
        except BaseException as error:
            raise RuntimeError(
                "最终零速命令未确认！云台可能继续运动，请使用现场断电/硬件处置；"
                "不要把脚本退出视为已停机。") from error
        report("最终零速已获 ACK；这是命令确认，未测量实际角度或物理停稳。")


@contextmanager
def open_port(path):
    try:
        import serial
    except ImportError as error:
        raise RuntimeError("缺少 pyserial；板端安装：sudo apt install python3-serial") from error
    # port=None 保证配置完成前不打开设备；不使用编程/复位脉冲。
    port = serial.Serial(port=None, baudrate=115200, bytesize=serial.EIGHTBITS,
                         parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                         timeout=0.05, write_timeout=0.2, exclusive=True,
                         xonxoff=False, rtscts=False, dsrdtr=False)
    port.dtr = False
    port.rts = False
    port.port = path
    try:
        port.open()
        yield port
    finally:
        port.close()


def terminate(signum, frame):
    raise KeyboardInterrupt(f"收到信号 {signum}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("move", "stop"))
    parser.add_argument("--yaw-rpm", type=finite, default=0)
    parser.add_argument("--pitch-rpm", type=finite, default=0)
    parser.add_argument("--seconds", type=finite, default=1)
    parser.add_argument("--port", help="专用 BGC USB 串口的 /dev/serial/by-id/ 路径")
    parser.add_argument("--execute", action="store_true", help="允许真实串口 I/O；默认只打印帧")
    args = parser.parse_args(argv)
    if args.command == "move":
        frame, yaw, pitch = validate_motion(args.yaw_rpm, args.pitch_rpm, args.seconds)
        print(f"指令速度 yaw={yaw:g} rpm，pitch={pitch:g} rpm，时长={args.seconds:g} s；"
              f"估算积分 yaw={yaw * 6 * args.seconds:g}°，pitch={pitch * 6 * args.seconds:g}°。")
        print("上述值不是实测角度，不包含惯性、增稳或通信延迟；需留足机械行程。")
    else:
        frame = ZERO
    if not args.execute:
        print("OFFLINE：未打开任何串口。")
        if args.command == "move":
            print(f"开始零速/ACK → {ZERO.hex(' ').upper()}")
            print(f"短时运动/ACK → {frame.hex(' ').upper()}")
        print(f"结束零速/ACK → {ZERO.hex(' ').upper()}")
        return 0
    path = validate_port(args.port)
    print(f"仅使用已指定串口 {args.port} → {path}；Ctrl+C 为运行中停止入口。")
    previous = signal.signal(signal.SIGTERM, terminate)
    try:
        with open_port(path) as port:
            if args.command == "move":
                run_motion(port, frame, args.seconds)
            else:
                # 独占打开可能被正在运行的样例拒绝；本入口不是紧急制动。
                with final_stop_signals():
                    send_checked(port, ZERO)
                print("零速命令已获 ACK；未确认物理停稳。")
    finally:
        signal.signal(signal.SIGTERM, previous)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as error:
        print(f"BGC sample 结束：{error or '用户中断'}", file=sys.stderr)
        sys.exit(1)
