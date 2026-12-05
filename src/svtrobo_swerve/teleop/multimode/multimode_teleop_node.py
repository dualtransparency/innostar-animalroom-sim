#!/usr/bin/env python3
"""
多模智控手柄（Wheeltec）USB / 2.4G 接收器遥控。

板端一般为 /dev/input/js*（by-id 常见 USB_WirelessGamepad）。
手册：左摇杆平移/进退，右摇杆转向；菜单键解锁；⑨减速 ⑩加速。
"""

import struct
import threading
import time
from typing import List

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Int32MultiArray


JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80


class LinuxJoystickReader(threading.Thread):
    """Linux /dev/input/jsX joystick reader thread."""

    def __init__(self, device_path: str, axes_count: int = 16, buttons_count: int = 24):
        super().__init__(daemon=True)
        self.device_path = device_path
        self._lock = threading.Lock()
        self.axes: List[float] = [0.0] * axes_count
        self.buttons: List[int] = [0] * buttons_count
        self._stop_event = threading.Event()
        self._device_fd = None
        self._last_event_mono = 0.0

    def run(self) -> None:
        while not self._stop_event.is_set():
            if self._device_fd is None:
                try:
                    self._device_fd = open(self.device_path, "rb", buffering=0)
                except OSError:
                    time.sleep(1.0)
                    continue

            try:
                data = self._device_fd.read(8)
                if not data or len(data) < 8:
                    self._device_fd.close()
                    self._device_fd = None
                    time.sleep(0.5)
                    continue

                _, value, etype, number = struct.unpack("IhBB", data)
                self._last_event_mono = time.monotonic()

                if etype & JS_EVENT_INIT:
                    etype &= ~JS_EVENT_INIT

                with self._lock:
                    if etype == JS_EVENT_AXIS:
                        if number >= len(self.axes):
                            self.axes.extend([0.0] * (number - len(self.axes) + 1))
                        self.axes[number] = float(value) / 32767.0
                    elif etype == JS_EVENT_BUTTON:
                        if number >= len(self.buttons):
                            self.buttons.extend([0] * (number - len(self.buttons) + 1))
                        self.buttons[number] = 1 if value else 0
            except OSError:
                if self._device_fd is not None:
                    try:
                        self._device_fd.close()
                    except OSError:
                        pass
                    self._device_fd = None
                time.sleep(0.5)

    def stop(self) -> None:
        self._stop_event.set()
        if self._device_fd is not None:
            try:
                self._device_fd.close()
            except OSError:
                pass
            self._device_fd = None

    def snapshot_axes(self) -> List[float]:
        with self._lock:
            return list(self.axes)

    def get_axis(self, index: int) -> float:
        with self._lock:
            if 0 <= index < len(self.axes):
                return self.axes[index]
            return 0.0

    def get_button(self, index: int) -> int:
        with self._lock:
            if 0 <= index < len(self.buttons):
                return self.buttons[index]
            return 0

    def has_fresh_input(self, timeout_sec: float) -> bool:
        if timeout_sec <= 0.0:
            return True
        if self._last_event_mono <= 0.0:
            return False
        return (time.monotonic() - self._last_event_mono) <= timeout_sec


class MultimodeTeleopNode(Node):
    """多模智控手柄 teleop: /svtrobot_cmd + /lift_control_cmd。"""

    def __init__(self) -> None:
        super().__init__("multimode_teleop_node")

        self.declare_parameter("device_path", "/dev/input/js0")
        self.declare_parameter("deadzone", 0.1)
        self.declare_parameter("deadzone.remap", True)
        self.declare_parameter("publish_rate", 25.0)

        self.declare_parameter("velocity.max_linear", 1.0)
        self.declare_parameter("velocity.max_angular", 1.0)

        self.declare_parameter("speed_scale.min", 0.25)
        self.declare_parameter("speed_scale.max", 1.0)
        self.declare_parameter("speed_scale.hard_max", 1.5)
        self.declare_parameter("speed_scale.initial", 0.25)
        self.declare_parameter("speed_scale.step", 0.05)
        self.declare_parameter("speed_scale_topic", "/teleop_speed_scale")
        # true：用 LT/RT 模拟轴（上升沿）加减 speed_scale；false：用 button.lt/rt
        self.declare_parameter("speed_scale.use_axes", True)
        self.declare_parameter("axis.trigger_threshold", 0.0)

        self.declare_parameter("lift.speed", 500)

        self.declare_parameter("axis.left_x", 0)
        self.declare_parameter("axis.left_y", 1)
        # 多模常见：Axes2=LT、3=右摇杆X、5=RT
        self.declare_parameter("axis.right_x", 3)
        self.declare_parameter("invert.left_x", False)
        # true：前推为负时取反，使前进 → +linear.x
        self.declare_parameter("invert.left_y", True)
        self.declare_parameter("invert.right_x", False)
        self.declare_parameter("disable_left_x_when_right_active", False)
        self.declare_parameter("velocity.angular_scale", 1.0)
        self.declare_parameter("cmd_vel.publish_always", False)
        self.declare_parameter("startup.zero_cmd_sec", 0.0)
        self.declare_parameter("axis.smoothing_alpha", 0.0)
        self.declare_parameter("ramp.norm_accel", 0.5)
        self.declare_parameter("ramp.norm_decel", 0.8)
        self.declare_parameter("ramp.norm_angular_accel", 0.8)
        self.declare_parameter("ramp.norm_angular_decel", 4.0)
        self.declare_parameter("axis.lt", 2)
        self.declare_parameter("axis.rt", 5)

        self.declare_parameter("safety.gate_until_first_a", True)
        self.declare_parameter("safety.require_deadman", False)
        self.declare_parameter("safety.estop_latch", True)
        self.declare_parameter("safety.input_timeout_sec", 1.0)
        self.declare_parameter("debug.log_axes", True)

        self.declare_parameter("button.a", 0)
        self.declare_parameter("button.b", 1)
        self.declare_parameter("button.lb", 4)
        self.declare_parameter("button.rb", 5)
        self.declare_parameter("button.lt", 6)
        self.declare_parameter("button.rt", 7)

        device_path = self.get_parameter("device_path").get_parameter_value().string_value
        self.deadzone = float(self.get_parameter("deadzone").value)
        self.deadzone_remap = bool(self.get_parameter("deadzone.remap").value)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self.startup_zero_cmd_sec = float(self.get_parameter("startup.zero_cmd_sec").value)
        self.axis_smoothing_alpha = float(self.get_parameter("axis.smoothing_alpha").value)
        self.ramp_norm_accel = float(self.get_parameter("ramp.norm_accel").value)
        self.ramp_norm_decel = float(self.get_parameter("ramp.norm_decel").value)
        self.ramp_norm_angular_accel = float(
            self.get_parameter("ramp.norm_angular_accel").value
        )
        self.ramp_norm_angular_decel = float(
            self.get_parameter("ramp.norm_angular_decel").value
        )
        self.gate_until_first_a = bool(self.get_parameter("safety.gate_until_first_a").value)
        self.require_deadman = bool(self.get_parameter("safety.require_deadman").value)
        self.estop_latch = bool(self.get_parameter("safety.estop_latch").value)
        self.input_timeout_sec = float(self.get_parameter("safety.input_timeout_sec").value)
        self.debug_log_axes = bool(self.get_parameter("debug.log_axes").value)

        self.max_linear = float(self.get_parameter("velocity.max_linear").value)
        self.max_angular = float(self.get_parameter("velocity.max_angular").value)

        self.speed_min = float(self.get_parameter("speed_scale.min").value)
        self.speed_max = float(self.get_parameter("speed_scale.max").value)
        self.speed_hard_max = float(self.get_parameter("speed_scale.hard_max").value)
        self.speed_scale = float(self.get_parameter("speed_scale.initial").value)
        self.speed_step = float(self.get_parameter("speed_scale.step").value)
        if self.speed_hard_max < self.speed_max:
            self.get_logger().warn(
                "speed_scale.hard_max < speed_scale.max, 已自动使用 speed_scale.max 作为 hard_max"
            )
            self.speed_hard_max = self.speed_max
        self._speed_scale_upper = min(self.speed_max, self.speed_hard_max)
        initial_raw = self.speed_scale
        self.speed_scale = max(
            self.speed_min, min(self._speed_scale_upper, self.speed_scale)
        )
        if abs(initial_raw - self.speed_scale) > 1e-6:
            self.get_logger().info(
                f"speed_scale.initial ({initial_raw:.3f}) 已夹紧到 [min, max∩hard_max] -> {self.speed_scale:.3f}"
            )

        self.lift_speed = int(self.get_parameter("lift.speed").value)

        self.axis_left_x = int(self.get_parameter("axis.left_x").value)
        self.axis_left_y = int(self.get_parameter("axis.left_y").value)
        self.axis_right_x = int(self.get_parameter("axis.right_x").value)
        self.invert_left_x = bool(self.get_parameter("invert.left_x").value)
        self.invert_left_y = bool(self.get_parameter("invert.left_y").value)
        self.invert_right_x = bool(self.get_parameter("invert.right_x").value)
        self.disable_left_x_when_right_active = bool(
            self.get_parameter("disable_left_x_when_right_active").value
        )
        self.angular_scale = float(self.get_parameter("velocity.angular_scale").value)
        self.cmd_vel_publish_always = bool(
            self.get_parameter("cmd_vel.publish_always").value
        )
        self.axis_lt = int(self.get_parameter("axis.lt").value)
        self.axis_rt = int(self.get_parameter("axis.rt").value)
        self.speed_scale_use_axes = bool(self.get_parameter("speed_scale.use_axes").value)
        self.trigger_threshold = float(self.get_parameter("axis.trigger_threshold").value)

        self.btn_a = int(self.get_parameter("button.a").value)
        self.btn_b = int(self.get_parameter("button.b").value)
        self.btn_lb = int(self.get_parameter("button.lb").value)
        self.btn_rb = int(self.get_parameter("button.rb").value)
        self.btn_lt = int(self.get_parameter("button.lt").value)
        self.btn_rt = int(self.get_parameter("button.rt").value)

        self.joy = LinuxJoystickReader(device_path=device_path)
        self.joy.start()

        self.cmd_vel_pub = self.create_publisher(Twist, "/svtrobot_cmd", 10)
        self.lift_pub = self.create_publisher(Int32MultiArray, "/lift_control_cmd", 10)
        speed_scale_topic = (
            self.get_parameter("speed_scale_topic").get_parameter_value().string_value
        )
        speed_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.speed_scale_pub = self.create_publisher(Float32, speed_scale_topic, speed_qos)
        self._last_published_speed_scale = None
        self._last_speed_scale_heartbeat = 0.0
        self._publish_speed_scale(force=True)

        self.timer = self.create_timer(1.0 / publish_rate, self._on_timer)
        self._t_mono_start = time.monotonic()

        self._last_lift_direction = 0
        self._last_lift_speed = 0

        self._prev_lt_pressed = 0
        self._prev_rt_pressed = 0
        self._prev_cmd_vel_active = False
        self._filt_axis = {"lx": 0.0, "ly": 0.0, "rx": 0.0}
        self._prev_a = 0
        self._prev_b = 0
        self._estop_latched = False
        self._armed = False
        self._input_timed_out = False
        self._force_zero_targets = False
        self._ramp_nx = 0.0
        self._ramp_ny = 0.0
        self._ramp_nw = 0.0
        self._last_ramp_mono = time.monotonic()

        self.get_logger().info(
            f"MultimodeTeleopNode 已启动，设备: {device_path}, 频率: {publish_rate} Hz, "
            f"gate_until_first_a={self.gate_until_first_a}, require_deadman={self.require_deadman}, "
            f"estop_latch={self.estop_latch}, "
            f"buttons unlock/A={self.btn_a} estop/B={self.btn_b} "
            f"lb={self.btn_lb} rb={self.btn_rb} lt={self.btn_lt} rt={self.btn_rt}, "
            f"axes left_x={self.axis_left_x}, left_y={self.axis_left_y}, "
            f"right_x={self.axis_right_x}, deadzone={self.deadzone}"
        )

    def _apply_deadzone(self, value: float) -> float:
        a = abs(value)
        if a < self.deadzone:
            return 0.0
        if not self.deadzone_remap or self.deadzone >= 1.0 - 1e-9:
            return value
        sign = 1.0 if value > 0 else -1.0
        return sign * (a - self.deadzone) / (1.0 - self.deadzone)

    def _twist_is_idle(self, twist: Twist) -> bool:
        eps = 1e-9
        return (
            abs(twist.linear.x) < eps
            and abs(twist.linear.y) < eps
            and abs(twist.linear.z) < eps
            and abs(twist.angular.x) < eps
            and abs(twist.angular.y) < eps
            and abs(twist.angular.z) < eps
        )

    def _sanitize_twist(self, twist: Twist) -> None:
        eps = 1e-9
        for attr in ("x", "y", "z"):
            v = getattr(twist.linear, attr)
            setattr(twist.linear, attr, 0.0 if abs(v) < eps else float(v))
            v = getattr(twist.angular, attr)
            setattr(twist.angular, attr, 0.0 if abs(v) < eps else float(v))

    def _get_axis(self, index: int) -> float:
        return self.joy.get_axis(index)

    def _smooth_axis(self, key: str, raw: float) -> float:
        a = min(max(self.axis_smoothing_alpha, 0.0), 1.0)
        if a <= 1e-9:
            return raw
        prev = self._filt_axis[key]
        out = prev + a * (raw - prev)
        self._filt_axis[key] = out
        return out

    def _get_button(self, index: int) -> int:
        return self.joy.get_button(index)

    def _maybe_log_axes(self, twist: Twist) -> None:
        if not self.debug_log_axes:
            return
        raw_lx = self._get_axis(self.axis_left_x)
        raw_ly = self._get_axis(self.axis_left_y)
        raw_rx = self._get_axis(self.axis_right_x)
        all_axes = self.joy.snapshot_axes()
        preview = ", ".join(f"{i}:{v:.2f}" for i, v in enumerate(all_axes[:8]))
        self.get_logger().info(
            f"axes[{preview}] | map lx[{self.axis_left_x}]={raw_lx:.3f} "
            f"ly[{self.axis_left_y}]={raw_ly:.3f} rx[{self.axis_right_x}]={raw_rx:.3f} | "
            f"cmd linear.x={twist.linear.x:.3f} linear.y={twist.linear.y:.3f} "
            f"angular.z={twist.angular.z:.3f}",
            throttle_duration_sec=1.0,
        )
        if abs(raw_ly) > 0.05 and abs(twist.linear.x) < 1e-6 and abs(raw_ly) < self.deadzone:
            self.get_logger().warn(
                f"左摇杆前后 raw={raw_ly:.3f} 落在死区 deadzone={self.deadzone} 内，"
                f"linear.x 被清零。请减小 deadzone 或推杆更到底。",
                throttle_duration_sec=2.0,
            )
        if abs(raw_lx) > 0.05 and abs(twist.linear.y) < 1e-6 and abs(raw_lx) < self.deadzone:
            self.get_logger().warn(
                f"左摇杆左右 raw={raw_lx:.3f} 落在死区 deadzone={self.deadzone} 内，"
                f"linear.y 被清零。请减小 deadzone 或推杆更到底。",
                throttle_duration_sec=2.0,
            )
        if (
            abs(raw_lx) < 0.05
            and abs(raw_ly) < 0.05
            and any(abs(v) > 0.3 for v in all_axes)
            and abs(twist.linear.x) < 1e-6
            and abs(twist.linear.y) < 1e-6
        ):
            self.get_logger().warn(
                "检测到其他轴有偏转，但 left_x/left_y 映射轴仍接近 0；"
                "请用 jstest 核对前后/左右实际轴号，并改 yaml 中 axis.left_x / axis.left_y。",
                throttle_duration_sec=2.0,
            )

    def _trigger_axis_pressed(self, axis_index: int) -> int:
        """LT/RT 模拟轴：松开常为 -1、按下到 +1；超过阈值视为按下。"""
        return 1 if self._get_axis(axis_index) > self.trigger_threshold else 0

    def _handle_speed_scale_change(self) -> None:
        if self.speed_scale_use_axes:
            lt_pressed = self._trigger_axis_pressed(self.axis_lt)
            rt_pressed = self._trigger_axis_pressed(self.axis_rt)
        else:
            lt_pressed = self._get_button(self.btn_lt)
            rt_pressed = self._get_button(self.btn_rt)

        if rt_pressed and not self._prev_rt_pressed:
            old = self.speed_scale
            self.speed_scale = min(
                self._speed_scale_upper, self.speed_scale + self.speed_step
            )
            self.get_logger().info(f"加速: {old:.2f} -> {self.speed_scale:.2f}")
            self._publish_speed_scale()

        if lt_pressed and not self._prev_lt_pressed:
            old = self.speed_scale
            self.speed_scale = max(self.speed_min, self.speed_scale - self.speed_step)
            self.get_logger().info(f"减速: {old:.2f} -> {self.speed_scale:.2f}")
            self._publish_speed_scale()

        self._prev_lt_pressed = lt_pressed
        self._prev_rt_pressed = rt_pressed

    def _publish_speed_scale(self, force: bool = False) -> None:
        """发布当前速度缩放（f710/ps2 共用话题）。"""
        if (
            not force
            and self._last_published_speed_scale is not None
            and abs(self.speed_scale - self._last_published_speed_scale) < 1e-9
        ):
            return
        msg = Float32()
        msg.data = float(self.speed_scale)
        self.speed_scale_pub.publish(msg)
        self._last_published_speed_scale = float(self.speed_scale)

    @staticmethod
    def _slew_to_target(
        current: float, target: float, dt: float, accel: float, decel: float
    ) -> float:
        if dt <= 0.0:
            return current
        diff = target - current
        if abs(diff) < 1e-9:
            return target
        if abs(target) > abs(current) and current * target >= 0.0:
            rate = max(0.0, accel)
        else:
            rate = max(0.0, decel)
        max_step = rate * dt
        if max_step <= 0.0:
            return target
        if diff > max_step:
            return current + max_step
        if diff < -max_step:
            return current - max_step
        return target

    def _has_nonzero_stick_input(self) -> bool:
        threshold = max(0.05, self.deadzone * 0.5)
        for idx in (self.axis_left_x, self.axis_left_y, self.axis_right_x):
            if abs(self._get_axis(idx)) > threshold:
                return True
        return False

    def _control_input_available(self) -> bool:
        if self.joy.has_fresh_input(self.input_timeout_sec):
            return True
        if self._has_nonzero_stick_input():
            return True
        return self._ramp_is_active()

    def _ramp_is_active(self) -> bool:
        eps = 1e-4
        return (
            abs(self._ramp_nx) > eps
            or abs(self._ramp_ny) > eps
            or abs(self._ramp_nw) > eps
        )

    def _read_stick_axis(self, key: str, index: int) -> float:
        raw = self._get_axis(index)
        if self.axis_smoothing_alpha > 1e-9:
            raw = self._smooth_axis(key, raw)
        return self._apply_deadzone(raw)

    def _compute_stick_targets(self) -> tuple:
        left_y = self._read_stick_axis("ly", self.axis_left_y)
        left_x = self._read_stick_axis("lx", self.axis_left_x)
        right_x = self._read_stick_axis("rx", self.axis_right_x)

        # 与前后一致：invert.*=true 时对原始轴取反（多模常见：推某一侧为负）
        target_nx = -left_y if self.invert_left_y else left_y
        target_ny = -left_x if self.invert_left_x else left_x
        target_nw = -right_x if self.invert_right_x else right_x

        if self.disable_left_x_when_right_active and abs(right_x) > 0:
            target_ny = 0.0

        return target_nx, target_ny, target_nw

    def _stick_targets_to_twist(self, nx: float, ny: float, nw: float) -> Twist:
        msg = Twist()
        msg.linear.x = nx * self.max_linear * self.speed_scale
        msg.linear.y = ny * self.max_linear * self.speed_scale
        msg.angular.z = nw * self.max_angular * self.speed_scale * self.angular_scale
        return msg

    def _reset_ramp_state(self) -> None:
        self._ramp_nx = 0.0
        self._ramp_ny = 0.0
        self._ramp_nw = 0.0
        self._last_ramp_mono = time.monotonic()
        self._force_zero_targets = False

    def _update_norm_ramp(self, target_nx: float, target_ny: float, target_nw: float) -> None:
        now = time.monotonic()
        dt = max(0.0, min(now - self._last_ramp_mono, 0.2))
        self._last_ramp_mono = now

        self._ramp_nx = self._slew_to_target(
            self._ramp_nx, target_nx, dt, self.ramp_norm_accel, self.ramp_norm_decel
        )
        self._ramp_ny = self._slew_to_target(
            self._ramp_ny, target_ny, dt, self.ramp_norm_accel, self.ramp_norm_decel
        )
        self._ramp_nw = self._slew_to_target(
            self._ramp_nw,
            target_nw,
            dt,
            self.ramp_norm_angular_accel,
            self.ramp_norm_angular_decel,
        )

    def _compute_cmd_vel(self) -> Twist:
        if self._force_zero_targets:
            target_nx, target_ny, target_nw = 0.0, 0.0, 0.0
        else:
            target_nx, target_ny, target_nw = self._compute_stick_targets()

        self._update_norm_ramp(target_nx, target_ny, target_nw)
        return self._stick_targets_to_twist(self._ramp_nx, self._ramp_ny, self._ramp_nw)

    def _publish_cmd_vel(self, twist: Twist) -> None:
        """无速度时默认不刷屏；从运动到静止只补发一次全 0。"""
        self._sanitize_twist(twist)
        idle = self._twist_is_idle(twist)
        if self.cmd_vel_publish_always or not idle or self._prev_cmd_vel_active:
            self.cmd_vel_pub.publish(twist)
        self._prev_cmd_vel_active = not idle

    def _compute_lift_command(self):
        lb = self._get_button(self.btn_lb)
        rb = self._get_button(self.btn_rb)

        if rb and not lb:
            direction = 1
        elif lb and not rb:
            direction = -1
        else:
            direction = 0

        speed = self.lift_speed if direction != 0 else 0
        return direction, speed

    def _publish_all_stop(self) -> None:
        """急停：发一次速度/升降清零（不重复刷 0）。"""
        self._reset_ramp_state()
        twist = Twist()
        self.cmd_vel_pub.publish(twist)
        if self._last_lift_direction != 0 or self._last_lift_speed != 0:
            lift_msg = Int32MultiArray()
            lift_msg.data = [0, 0]
            self.lift_pub.publish(lift_msg)
            self._last_lift_direction = 0
            self._last_lift_speed = 0
        self._prev_cmd_vel_active = False

    def _on_timer(self) -> None:
        now_mono = time.monotonic()
        if now_mono - self._last_speed_scale_heartbeat >= 1.0:
            self._publish_speed_scale(force=True)
            self._last_speed_scale_heartbeat = now_mono

        if not self._control_input_available():
            if not self._input_timed_out:
                self.get_logger().warn(
                    f"手柄输入超时（>{self.input_timeout_sec:.2f}s），暂停发布控制话题"
                )
                self._input_timed_out = True
            self._prev_lt_pressed = 0
            self._prev_rt_pressed = 0
            self._prev_a = 0
            self._prev_b = 0
            self._force_zero_targets = True
            if self._ramp_is_active():
                twist = self._compute_cmd_vel()
                self._publish_cmd_vel(twist)
            elif self._prev_cmd_vel_active:
                # 松杆/超时后补发一次停车，之后不再发 0
                self._publish_cmd_vel(Twist())
                self._reset_ramp_state()
            else:
                self._reset_ramp_state()
            return
        elif self._input_timed_out:
            self.get_logger().info("手柄输入恢复，继续发布控制话题")
            self._input_timed_out = False
            self._force_zero_targets = False

        a_now = self._get_button(self.btn_a)
        b_now = self._get_button(self.btn_b)
        try:
            if b_now and not self._prev_b:
                if self.estop_latch:
                    self._estop_latched = True
                self._publish_all_stop()
                self.get_logger().warn(
                    "急停(B)：已清零"
                    + ("并锁存，请再按一次 A 解除" if self.estop_latch else "")
                )
                return

            if self._estop_latched and a_now and not self._prev_a:
                self._estop_latched = False
                self.get_logger().info("急停已解除（A）")

            if self._estop_latched:
                # 已在 B 上升沿清零，锁存期间不再重复发 0
                return

            in_startup = (
                self.startup_zero_cmd_sec > 0.0
                and (time.monotonic() - self._t_mono_start) < self.startup_zero_cmd_sec
            )
            if in_startup:
                self._reset_ramp_state()
                # 启动静默期：不刷零速话题
                self._prev_cmd_vel_active = False
                return

            if self.gate_until_first_a and not self._armed:
                if a_now and not self._prev_a:
                    self._armed = True
                    self.get_logger().info("已使能：检测到解锁键，开始允许发速度/升降指令")
                if not self._armed:
                    return

            if self.require_deadman and not a_now:
                self._force_zero_targets = True
                self._handle_speed_scale_change()
                twist = self._compute_cmd_vel()
                self._publish_cmd_vel(twist)
                if self._last_lift_direction != 0 or self._last_lift_speed != 0:
                    lift_msg = Int32MultiArray()
                    lift_msg.data = [0, 0]
                    self.lift_pub.publish(lift_msg)
                    self._last_lift_direction = 0
                    self._last_lift_speed = 0
                if not self._ramp_is_active():
                    self._force_zero_targets = False
                return

            self._force_zero_targets = False

            self._handle_speed_scale_change()

            twist = self._compute_cmd_vel()
            self._maybe_log_axes(twist)
            self._publish_cmd_vel(twist)

            direction, speed = self._compute_lift_command()
            if direction != self._last_lift_direction or speed != self._last_lift_speed:
                lift_msg = Int32MultiArray()
                lift_msg.data = [direction, speed]
                self.lift_pub.publish(lift_msg)
                self._last_lift_direction = direction
                self._last_lift_speed = speed
        finally:
            self._prev_a = a_now
            self._prev_b = b_now

    def destroy_node(self) -> bool:
        self.joy.stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MultimodeTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
