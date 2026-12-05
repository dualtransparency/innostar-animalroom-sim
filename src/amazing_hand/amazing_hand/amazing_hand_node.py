#!/usr/bin/env python3
"""AmazingHand dual-hand ROS2 node (SCS0009 via rustypot).

Serial I/O runs on a dedicated thread so high-rate /amazing_hand/cmd
callbacks are never blocked by feedback reads.

Topics
------
/amazing_hand/cmd            std_msgs/Float64MultiArray  subscribe  absolute joint angles [deg], len=16
/amazing_hand/speed          std_msgs/Float64MultiArray  subscribe  optional per-joint speed, len=16 or 1
/amazing_hand/enable         std_msgs/Bool               subscribe  torque enable
/amazing_hand/gesture        std_msgs/String             subscribe  named gesture (open/close/...)
/amazing_hand/joint_states   std_msgs/Float64MultiArray  publish    present positions [deg], len=16
/amazing_hand/rate           std_msgs/Float64MultiArray  publish    [cmd_rx_hz, cmd_write_hz, feedback_hz, cmd_ms]
/amazing_hand/cmd_hz         std_msgs/Float32            publish    incoming cmd rate (rx)
/amazing_hand/feedback_hz    std_msgs/Float32            publish    joint_states publish rate

Joint order (index 0..15): see amazing_hand.joint_map.JOINT_IDS
  Right: Index(1,2) Middle(3,4) Ring(5,6) Thumb(7,8)
  Left:  Index(15,16) Middle(13,14) Ring(11,12) Thumb(17,18)
"""

from __future__ import annotations

import threading
import time
from typing import List, Optional, Sequence

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64MultiArray, String

try:
    from rustypot import Scs0009PyController
except ImportError:  # pragma: no cover
    Scs0009PyController = None

from amazing_hand.joint_map import JOINT_IDS, MIDDLE_POS_LEFT, MIDDLE_POS_RIGHT, mirror_left

NUM_JOINTS = len(JOINT_IDS)


class AmazingHandNode(Node):
    def __init__(self) -> None:
        super().__init__("amazing_hand_node")

        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 1000000)
        # 读失败时尽快超时，避免拖死总线线程
        self.declare_parameter("timeout", 0.05)
        self.declare_parameter("default_speed", 7.0)
        self.declare_parameter("feedback_rate", 5.0)
        self.declare_parameter("auto_enable", True)
        self.declare_parameter("startup_home", True)
        self.declare_parameter("stats_period", 1.0)
        self.declare_parameter("cmd_flush_rate", 100.0)
        # 有 cmd 后暂停总线读反馈的时间（秒），把带宽让给控制
        self.declare_parameter("feedback_pause_after_cmd", 0.12)
        self.declare_parameter("middle_pos_right", list(MIDDLE_POS_RIGHT))
        self.declare_parameter("middle_pos_left", list(MIDDLE_POS_LEFT))

        port = self.get_parameter("serial_port").get_parameter_value().string_value
        baudrate = int(self.get_parameter("baudrate").value)
        timeout = float(self.get_parameter("timeout").value)
        self.default_speed = float(self.get_parameter("default_speed").value)
        feedback_rate = float(self.get_parameter("feedback_rate").value)
        auto_enable = bool(self.get_parameter("auto_enable").value)
        startup_home = bool(self.get_parameter("startup_home").value)
        stats_period = float(self.get_parameter("stats_period").value)
        self._cmd_period = 1.0 / max(float(self.get_parameter("cmd_flush_rate").value), 1.0)
        self._fb_period = 1.0 / max(feedback_rate, 0.5)
        self._fb_pause = float(self.get_parameter("feedback_pause_after_cmd").value)

        mid_r = list(self.get_parameter("middle_pos_right").value)
        mid_l = list(self.get_parameter("middle_pos_left").value)
        if len(mid_r) != 8 or len(mid_l) != 8:
            raise ValueError("middle_pos_right/left must each have 8 floats")
        self.middle_pos = [float(x) for x in mid_r] + [float(x) for x in mid_l]

        self._lock = threading.Lock()
        self._speeds = [self.default_speed] * NUM_JOINTS
        self._speeds_dirty = True
        self._last_cmd_deg = [0.0] * NUM_JOINTS
        self._fb_deg = [0.0] * NUM_JOINTS
        self._pending_cmd: Optional[List[float]] = None
        self._enable_req: Optional[bool] = None
        self._gesture_req: Optional[str] = None
        self._controller = None
        self._io_stop = threading.Event()
        self._io_thread: Optional[threading.Thread] = None

        self._cmd_count = 0
        self._cmd_write_count = 0
        self._fb_count = 0
        self._cmd_write_ms_sum = 0.0
        self._stats_t0 = time.monotonic()
        self._last_cmd_mono = 0.0
        self._cmd_event = threading.Event()

        if Scs0009PyController is None:
            self.get_logger().error(
                "未安装 rustypot。板端执行: pip3 install rustypot"
            )
        else:
            try:
                self._controller = Scs0009PyController(
                    serial_port=port,
                    baudrate=baudrate,
                    timeout=timeout,
                )
                self.get_logger().info(
                    f"AmazingHand 串口已打开: {port} @ {baudrate}, timeout={timeout}"
                )
                present = self._read_positions_deg(strict=True)
                if present is not None:
                    with self._lock:
                        self._last_cmd_deg = list(present)
                        self._fb_deg = list(present)
                if auto_enable:
                    self._set_torque_all(True)
                if startup_home:
                    home_spd = max(1.0, self.default_speed - 2.0)
                    self._speeds = [home_spd] * NUM_JOINTS
                    self._speeds_dirty = True
                    self._gesture_home()
                    self._speeds = [self.default_speed] * NUM_JOINTS
                    self._speeds_dirty = True
                    self.get_logger().info("启动已回到 0 位（middle_pos / home）")
                self._io_thread = threading.Thread(
                    target=self._io_loop, name="amazing_hand_io", daemon=True
                )
                self._io_thread.start()
                self.get_logger().info("串口 I/O 线程已启动（控制与反馈分离）")
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"打开串口失败 ({port}): {exc}")
                self._controller = None

        self.create_subscription(Float64MultiArray, "/amazing_hand/cmd", self._on_cmd, 10)
        self.create_subscription(Float64MultiArray, "/amazing_hand/speed", self._on_speed, 10)
        self.create_subscription(Bool, "/amazing_hand/enable", self._on_enable, 10)
        self.create_subscription(String, "/amazing_hand/gesture", self._on_gesture, 10)
        self.joint_pub = self.create_publisher(
            Float64MultiArray, "/amazing_hand/joint_states", 10
        )
        self.rate_pub = self.create_publisher(
            Float64MultiArray, "/amazing_hand/rate", 10
        )
        self.cmd_hz_pub = self.create_publisher(Float32, "/amazing_hand/cmd_hz", 10)
        self.feedback_hz_pub = self.create_publisher(
            Float32, "/amazing_hand/feedback_hz", 10
        )

        # 定时器只做“轻活”：发缓存反馈 / 打频率，绝不碰串口
        self.create_timer(self._fb_period, self._on_feedback_timer)
        self.create_timer(max(stats_period, 0.2), self._on_stats_timer)

        self.get_logger().info(
            "AmazingHand 节点就绪: cmd=/amazing_hand/cmd, "
            "feedback=/amazing_hand/joint_states, gesture=/amazing_hand/gesture, "
            "rate=/amazing_hand/rate [cmd_rx_hz, cmd_write_hz, feedback_hz, cmd_ms]"
        )

    # ----------------------------------------------------------- I/O thread
    def _io_loop(self) -> None:
        next_fb = time.monotonic()
        while not self._io_stop.is_set():
            enable_req = None
            gesture_req = None
            cmd = None
            with self._lock:
                if self._enable_req is not None:
                    enable_req = self._enable_req
                    self._enable_req = None
                elif self._gesture_req is not None:
                    gesture_req = self._gesture_req
                    self._gesture_req = None
                elif self._pending_cmd is not None:
                    cmd = self._pending_cmd
                    self._pending_cmd = None
                    self._cmd_event.clear()

            if enable_req is not None:
                self._set_torque_all(bool(enable_req))
                continue
            if gesture_req is not None:
                self._run_gesture(gesture_req)
                continue
            if cmd is not None:
                self._apply_positions(cmd)
                # 若写的过程中又来了新 cmd，立刻再取，不插反馈
                continue

            now = time.monotonic()
            # 控制活跃时暂停总线读，反馈用最近目标角（开环）顶住 UI
            if now - self._last_cmd_mono < self._fb_pause:
                self._cmd_event.wait(timeout=0.001)
                continue

            if now >= next_fb:
                next_fb = now + self._fb_period
                pos = self._read_positions_deg(strict=False)
                if pos is not None:
                    with self._lock:
                        self._fb_deg = list(pos)
                continue

            self._cmd_event.wait(timeout=0.002)

    # ------------------------------------------------------------------ I/O
    @staticmethod
    def _as_float(val) -> float:
        if isinstance(val, (list, tuple)):
            if not val:
                raise ValueError("empty position value")
            val = val[0]
        else:
            arr = np.asarray(val)
            if arr.shape != ():
                flat = arr.reshape(-1)
                if flat.size == 0:
                    raise ValueError("empty position value")
                val = flat[0]
        return float(val)

    _BUS_FAIL = object()

    def _bus_call(self, fn, *args, retries: int = 1, delay: float = 0.0):
        if self._controller is None:
            return self._BUS_FAIL
        last = None
        for attempt in range(retries):
            try:
                result = fn(*args)
                if delay > 0:
                    time.sleep(delay)
                return result
            except Exception as exc:  # noqa: BLE001
                last = exc
                time.sleep(0.001 * (attempt + 1))
        self.get_logger().warn(f"总线调用失败: {last}", throttle_duration_sec=1.0)
        return self._BUS_FAIL

    def _set_torque_all(self, enable: bool) -> None:
        if self._controller is None:
            return
        if enable:
            present = self._read_positions_deg(strict=True)
            if present is None:
                self.get_logger().error(
                    "使能前读位置失败，已取消使能，避免冲向错误目标角"
                )
                return
            rads = [float(np.deg2rad(a)) for a in present]
            if not self._sync_write_goal_chunked(rads):
                self.get_logger().error("写入当前角为 goal 失败，已取消使能")
                return
            with self._lock:
                self._last_cmd_deg = list(present)
                self._fb_deg = list(present)
            self.get_logger().info(
                f"已锁定当前位置再使能: {[round(a, 1) for a in present[:4]]}..."
            )
        for i in range(0, NUM_JOINTS, 4):
            ids = list(JOINT_IDS[i : i + 4])
            vals = [bool(enable)] * len(ids)
            if (
                self._bus_call(
                    self._controller.sync_write_torque_enable, ids, vals
                )
                is self._BUS_FAIL
            ):
                self.get_logger().warn(f"torque_enable 批次失败 ids={ids}")

    def _sync_write_goal_chunked(self, rads: Sequence[float]) -> bool:
        """优先一次 sync 写满 16 路；失败再退回 8/4/2。"""
        sync_pos = getattr(self._controller, "sync_write_goal_position", None)
        values = [float(r) for r in rads]
        if callable(sync_pos):
            if (
                self._bus_call(sync_pos, list(JOINT_IDS), values, retries=1)
                is not self._BUS_FAIL
            ):
                return True
            for chunk in (8, 4, 2):
                ok = True
                for i in range(0, NUM_JOINTS, chunk):
                    ids = list(JOINT_IDS[i : i + chunk])
                    part = values[i : i + chunk]
                    if self._bus_call(sync_pos, ids, part, retries=1) is self._BUS_FAIL:
                        ok = False
                        break
                if ok:
                    return True
            return False
        for i, rad in enumerate(values):
            if (
                self._bus_call(
                    self._controller.write_goal_position,
                    JOINT_IDS[i],
                    rad,
                    retries=1,
                )
                is self._BUS_FAIL
            ):
                return False
        return True

    def _sync_write_speeds_if_needed(self) -> None:
        if not self._speeds_dirty or self._controller is None:
            return
        sync_spd = getattr(self._controller, "sync_write_goal_speed", None)
        speeds = [float(s) for s in self._speeds]
        if callable(sync_spd):
            if (
                self._bus_call(sync_spd, list(JOINT_IDS), speeds, retries=1)
                is not self._BUS_FAIL
            ):
                self._speeds_dirty = False
                return
            for i in range(0, NUM_JOINTS, 4):
                ids = list(JOINT_IDS[i : i + 4])
                chunk = speeds[i : i + 4]
                if self._bus_call(sync_spd, ids, chunk, retries=1) is self._BUS_FAIL:
                    return
            self._speeds_dirty = False
            return
        write_spd = getattr(self._controller, "write_goal_speed", None)
        if not callable(write_spd):
            self._speeds_dirty = False
            return
        for i, jid in enumerate(JOINT_IDS):
            if self._bus_call(write_spd, jid, speeds[i], retries=1) is self._BUS_FAIL:
                return
        self._speeds_dirty = False

    def _write_joint(self, index: int, angle_deg: float, speed: float) -> None:
        if self._controller is None:
            return
        jid = JOINT_IDS[index]
        self._bus_call(self._controller.write_goal_speed, jid, float(speed))
        self._bus_call(
            self._controller.write_goal_position,
            jid,
            float(np.deg2rad(angle_deg)),
        )

    def _apply_positions(self, angles_deg: Sequence[float]) -> None:
        if len(angles_deg) != NUM_JOINTS:
            self.get_logger().warn(
                f"/amazing_hand/cmd 需要 {NUM_JOINTS} 个角度，收到 {len(angles_deg)}"
            )
            return
        t0 = time.monotonic()
        self._sync_write_speeds_if_needed()
        rads = [float(np.deg2rad(float(a))) for a in angles_deg]
        if not self._sync_write_goal_chunked(rads):
            self.get_logger().warn("cmd sync 写入失败", throttle_duration_sec=1.0)
            return
        now = time.monotonic()
        with self._lock:
            self._last_cmd_deg = [float(a) for a in angles_deg]
            # 跟手时反馈显示目标角，避免为读位置抢总线
            self._fb_deg = list(self._last_cmd_deg)
        self._last_cmd_mono = now
        self._cmd_write_count += 1
        self._cmd_write_ms_sum += (now - t0) * 1000.0

    def _read_positions_deg(self, *, strict: bool = False) -> Optional[List[float]]:
        if self._controller is None:
            with self._lock:
                return None if strict else list(self._fb_deg)

        sync = getattr(self._controller, "sync_read_present_position", None)
        if callable(sync):
            out: List[float] = []
            ok = True
            for i in range(0, NUM_JOINTS, 2):
                ids = list(JOINT_IDS[i : i + 2])
                try:
                    rads = sync(ids)
                    if rads is None or len(rads) != len(ids):
                        ok = False
                        break
                    for r in rads:
                        out.append(float(np.rad2deg(self._as_float(r))))
                except Exception:  # noqa: BLE001
                    ok = False
                    break
            if ok and len(out) == NUM_JOINTS:
                return out

        read_one = getattr(self._controller, "read_present_position", None)
        if callable(read_one):
            out = []
            with self._lock:
                fallback = list(self._fb_deg)
            for i, jid in enumerate(JOINT_IDS):
                try:
                    rad = read_one(jid)
                    out.append(float(np.rad2deg(self._as_float(rad))))
                except Exception as exc:  # noqa: BLE001
                    if strict:
                        self.get_logger().warn(f"读 id={jid} 失败: {exc}")
                        return None
                    out.append(fallback[i])
            return out if len(out) == NUM_JOINTS else (None if strict else out)

        with self._lock:
            return None if strict else list(self._fb_deg)

    # -------------------------------------------------------------- callbacks
    def _on_cmd(self, msg: Float64MultiArray) -> None:
        # 仅入队，绝不阻塞
        with self._lock:
            self._pending_cmd = list(msg.data)
        self._cmd_count += 1
        self._cmd_event.set()

    def _on_speed(self, msg: Float64MultiArray) -> None:
        data = list(msg.data)
        with self._lock:
            if len(data) == 1:
                self._speeds = [float(data[0])] * NUM_JOINTS
                self._speeds_dirty = True
            elif len(data) == NUM_JOINTS:
                self._speeds = [float(x) for x in data]
                self._speeds_dirty = True
            else:
                self.get_logger().warn(
                    f"/amazing_hand/speed 需要 1 或 {NUM_JOINTS} 个数，收到 {len(data)}"
                )

    def _on_enable(self, msg: Bool) -> None:
        with self._lock:
            self._enable_req = bool(msg.data)
        self.get_logger().info(f"力矩使能请求: {bool(msg.data)}")

    def _on_gesture(self, msg: String) -> None:
        name = msg.data.strip().lower()
        if name not in {
            "open",
            "close",
            "spread",
            "clench",
            "point",
            "perfect",
            "victory",
            "pinched",
            "scissors",
            "middle_finger",
            "home",
        }:
            self.get_logger().warn(f"未知手势: {msg.data}")
            return
        with self._lock:
            self._pending_cmd = None
            self._gesture_req = name
        self.get_logger().info(f"手势请求: {name}")

    def _run_gesture(self, name: str) -> None:
        handler = {
            "open": self._gesture_open,
            "close": self._gesture_close,
            "spread": self._gesture_spread,
            "clench": self._gesture_clench,
            "point": self._gesture_point,
            "perfect": self._gesture_perfect,
            "victory": self._gesture_victory,
            "pinched": self._gesture_pinched,
            "scissors": self._gesture_scissors,
            "middle_finger": self._gesture_middle_finger,
            "home": self._gesture_home,
        }.get(name)
        if handler is None:
            return
        self.get_logger().info(f"执行手势: {name}")
        handler()

    def _on_feedback_timer(self) -> None:
        # 只发布 I/O 线程缓存，不读串口
        with self._lock:
            pos = list(self._fb_deg)
        msg = Float64MultiArray()
        msg.data = pos
        self.joint_pub.publish(msg)
        self._fb_count += 1

    def _on_stats_timer(self) -> None:
        now = time.monotonic()
        dt = max(now - self._stats_t0, 1e-3)
        rx_n = self._cmd_count
        write_n = self._cmd_write_count
        fb_n = self._fb_count
        write_ms = self._cmd_write_ms_sum
        self._cmd_count = 0
        self._cmd_write_count = 0
        self._fb_count = 0
        self._cmd_write_ms_sum = 0.0
        self._stats_t0 = now

        rx_hz = rx_n / dt
        write_hz = write_n / dt
        fb_hz = fb_n / dt
        cmd_ms = (write_ms / write_n) if write_n > 0 else 0.0

        rate = Float64MultiArray()
        rate.data = [rx_hz, write_hz, fb_hz, cmd_ms]
        self.rate_pub.publish(rate)
        self.cmd_hz_pub.publish(Float32(data=float(rx_hz)))
        self.feedback_hz_pub.publish(Float32(data=float(fb_hz)))
        self.get_logger().info(
            f"频率: cmd收={rx_hz:.1f}Hz cmd写={write_hz:.1f}Hz "
            f"feedback={fb_hz:.1f}Hz 写耗时={cmd_ms:.1f}ms"
        )

    # --------------------------------------------------------------- gestures
    def _move_finger_pair(
        self,
        hand: int,
        finger: str,
        a1: float,
        a2: float,
        speed: Optional[float] = None,
    ) -> None:
        base = {
            "index": 0,
            "middle": 2,
            "ring": 4,
            "thumb": 6,
        }[finger]
        hand_off = 0 if hand == 1 else 8
        i0 = hand_off + base
        spd = self.default_speed if speed is None else float(speed)
        self._speeds[i0] = spd
        self._speeds[i0 + 1] = spd
        self._speeds_dirty = True
        if hand == 2:
            a1, a2 = mirror_left(a1, a2)
        ang0 = self.middle_pos[i0] + a1
        ang1 = self.middle_pos[i0 + 1] + a2
        self._write_joint(i0, ang0, spd)
        self._write_joint(i0 + 1, ang1, spd)
        with self._lock:
            self._last_cmd_deg[i0] = ang0
            self._last_cmd_deg[i0 + 1] = ang1

    def _both(self, finger: str, a1: float, a2: float, speed: Optional[float] = None) -> None:
        self._move_finger_pair(1, finger, a1, a2, speed)
        self._move_finger_pair(2, finger, a1, a2, speed)

    def _gesture_home(self) -> None:
        self._apply_positions(list(self.middle_pos))

    def _gesture_open(self) -> None:
        for f in ("index", "middle", "ring", "thumb"):
            self._both(f, -35, 35, self.default_speed)

    def _gesture_close(self) -> None:
        close_spd = max(1.0, self.default_speed - 4.0)
        for f in ("index", "middle", "ring"):
            self._both(f, 90, -90, close_spd)
        self._both("thumb", 90, -90, close_spd + 4.0)

    def _gesture_spread(self) -> None:
        self._both("index", 4, 90)
        self._both("middle", -32, 32)
        self._both("ring", -90, -4)
        self._both("thumb", -90, -4)

    def _gesture_clench(self) -> None:
        self._both("index", -60, 0)
        self._both("middle", -35, 35)
        self._both("ring", 0, 70)
        self._both("thumb", -4, 90)

    def _gesture_point(self) -> None:
        self._both("index", -40, 40)
        self._both("middle", 90, -90)
        self._both("ring", 90, -90)
        self._both("thumb", 90, -90)

    def _gesture_perfect(self) -> None:
        spd = max(1.0, self.default_speed - 3.0)
        self._both("index", 55, -55, spd)
        self._both("middle", 0, 0)
        self._both("ring", -20, 20)
        self._both("thumb", 85, 10)

    def _gesture_victory(self) -> None:
        self._both("index", -15, 65)
        self._both("middle", -65, 15)
        self._both("ring", 90, -90)
        self._both("thumb", 90, -90)

    def _gesture_pinched(self) -> None:
        self._both("index", 90, -90)
        self._both("middle", 90, -90)
        self._both("ring", 90, -90)
        self._both("thumb", 5, -75)

    def _gesture_scissors(self) -> None:
        self._gesture_victory()

    def _gesture_middle_finger(self) -> None:
        self._both("index", 90, -90)
        self._both("middle", -35, 35)
        self._both("ring", 90, -90)
        self._both("thumb", 5, -75)

    def destroy_node(self) -> bool:
        self._io_stop.set()
        if self._io_thread is not None and self._io_thread.is_alive():
            self._io_thread.join(timeout=2.0)
        try:
            self._set_torque_all(False)
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmazingHandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
