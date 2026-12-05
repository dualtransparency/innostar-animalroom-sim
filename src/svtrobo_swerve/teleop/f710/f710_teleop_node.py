#!/usr/bin/env python3
"""Logitech F710 (or compatible) teleop for svtrobo_swerve chassis + lift."""

import math
from collections.abc import Sequence
import os
import select
import struct
import threading
import time
from pathlib import Path
from typing import List

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Float64MultiArray, Int32MultiArray
from f710_safety import ArmingGate
from f710_social import SocialArbiter, atomic_write_json, read_json
from f710_gui_trial import GuiTrialGate
from f710_motion_plan import MotionPlanGate


JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80


class LinuxJoystickReader(threading.Thread):
    """Linux /dev/input/jsX joystick reader thread."""

    def __init__(self, device_path: str, axes_count: int = 16, buttons_count: int = 24,
                 press_button_indices=(1, 2)):
        super().__init__(daemon=True)
        self.device_path = device_path
        self._lock = threading.Lock()
        self.axes: List[float] = [0.0] * axes_count
        self.buttons: List[int] = [0] * buttons_count
        self._stop_event = threading.Event()
        self._device_fd = None
        self._last_event_mono = 0.0
        self._connected = False
        self._generation = 0
        self._axes_seen = set()
        self._buttons_seen = set()
        self._press_button_indices = frozenset(press_button_indices)
        self._pending_button_presses = set()

    def _clear_input(self):
        with self._lock:
            self._connected = False
            self.axes = [0.0] * len(self.axes)
            self.buttons = [0] * len(self.buttons)
            self._axes_seen.clear()
            self._buttons_seen.clear()
            self._pending_button_presses.clear()
            self._last_event_mono = 0.0

    def _ingest_event(self, data: bytes) -> None:
        """Preserve real A/B press edges between slower ROS timer callbacks."""
        _, value, etype, number = struct.unpack("IhBB", data)
        initial = bool(etype & JS_EVENT_INIT)
        etype &= ~JS_EVENT_INIT
        with self._lock:
            self._last_event_mono = time.monotonic()
            if etype == JS_EVENT_AXIS:
                if number >= len(self.axes):
                    self.axes.extend([0.0] * (number - len(self.axes) + 1))
                self.axes[number] = max(-1.0, min(1.0, float(value) / 32767.0))
                self._axes_seen.add(number)
            elif etype == JS_EVENT_BUTTON:
                if number >= len(self.buttons):
                    self.buttons.extend([0] * (number - len(self.buttons) + 1))
                pressed = 1 if value else 0
                if (not initial and pressed and not self.buttons[number]
                        and number in self._press_button_indices):
                    self._pending_button_presses.add(number)
                self.buttons[number] = pressed
                self._buttons_seen.add(number)

    def ready_and_generation(self, axis_indices, button_indices):
        with self._lock:
            ready = (self._connected and set(axis_indices) <= self._axes_seen
                     and set(button_indices) <= self._buttons_seen)
            return ready, self._generation

    def run(self) -> None:
        while not self._stop_event.is_set():
            fd = None
            try:
                fd = os.open(self.device_path, os.O_RDONLY | os.O_NONBLOCK)
                with self._lock:
                    self._connected = True
                    self._generation += 1
                while not self._stop_event.is_set():
                    if not select.select([fd], [], [], 0.1)[0]:
                        continue
                    data = os.read(fd, 8)
                    if len(data) != 8:
                        break
                    self._ingest_event(data)
            except OSError:
                pass
            finally:
                self._clear_input()
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
            self._stop_event.wait(0.5)

    def stop(self) -> None:
        self._stop_event.set()
        if self.is_alive():
            self.join(timeout=1.0)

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

    def button_level_or_press(self, index: int) -> int:
        """Atomically read the level and consume one remembered physical press.

        INIT state never creates a pending press. Clearing disconnected input
        also discards pending presses, so they cannot replay after reconnect.
        """
        with self._lock:
            pressed = index in self._pending_button_presses
            self._pending_button_presses.discard(index)
            level = self.buttons[index] if 0 <= index < len(self.buttons) else 0
            return int(bool(level or pressed))

    def has_fresh_input(self, timeout_sec: float) -> bool:
        if timeout_sec <= 0.0:
            return True
        if self._last_event_mono <= 0.0:
            return False
        return (time.monotonic() - self._last_event_mono) <= timeout_sec


class F710TeleopNode(Node):
    """F710 teleop: /svtrobot_cmd + /lift_control_cmd."""

    def __init__(self) -> None:
        super().__init__("f710_teleop_node")

        self.declare_parameter("device_path", "/dev/input/js0")
        self.declare_parameter("deadzone", 0.1)
        self.declare_parameter("deadzone.remap", True)
        self.declare_parameter("publish_rate", 25.0)

        self.declare_parameter("velocity.max_linear", 1.0)
        self.declare_parameter("velocity.max_angular", 1.0)
        self.declare_parameter("velocity.limit_linear_norm", True)

        self.declare_parameter("speed_scale.min", 0.25)
        self.declare_parameter("speed_scale.max", 1.0)
        self.declare_parameter("speed_scale.hard_max", 1.5)
        self.declare_parameter("speed_scale.initial", 1.0)
        self.declare_parameter("speed_scale.step", 0.05)
        # f710 / ps2 共用：当前速度缩放反馈
        self.declare_parameter("speed_scale_topic", "/teleop_speed_scale")

        self.declare_parameter("lift.speed", 500)

        self.declare_parameter("axis.left_x", 0)
        self.declare_parameter("axis.left_y", 1)
        self.declare_parameter("axis.right_x", 2)
        self.declare_parameter("invert.left_x", False)
        self.declare_parameter("invert.right_x", False)
        self.declare_parameter("disable_left_x_when_right_active", False)
        self.declare_parameter("velocity.angular_scale", 1.0)
        self.declare_parameter("cmd_vel.publish_always", True)
        self.declare_parameter("startup.zero_cmd_sec", 0.0)
        self.declare_parameter("axis.smoothing_alpha", 0.0)
        self.declare_parameter("ramp.norm_accel", 0.5)
        self.declare_parameter("ramp.norm_decel", 0.8)
        self.declare_parameter("ramp.norm_angular_accel", 0.8)
        self.declare_parameter("ramp.norm_angular_decel", 4.0)
        self.declare_parameter("axis.lt", 2)
        self.declare_parameter("axis.rt", 5)
        self.declare_parameter("social.enabled", False)
        self.declare_parameter("axis.dpad_x", 4)
        self.declare_parameter("axis.dpad_y", 5)
        self.declare_parameter("social.input_path", "/run/user/1000/svtrobo-social-input.json")
        self.declare_parameter("social.state_path", "/run/user/1000/svtrobo-social-state.json")

        self.declare_parameter("safety.gate_until_first_a", True)
        self.declare_parameter("safety.require_deadman", False)
        self.declare_parameter("safety.estop_latch", True)
        self.declare_parameter("safety.input_timeout_sec", 1.0)
        self.declare_parameter("debug.log_axes", True)

        self.declare_parameter("button.a", 1)
        self.declare_parameter("button.b", 2)
        self.declare_parameter("button.lb", 4)
        self.declare_parameter("button.rb", 5)
        self.declare_parameter("button.lt", 8)
        self.declare_parameter("button.rt", 9)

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
        self.limit_linear_norm = bool(self.get_parameter("velocity.limit_linear_norm").value)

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
        self.social_enabled = bool(self.get_parameter("social.enabled").value)
        self.axis_dpad_x = int(self.get_parameter("axis.dpad_x").value)
        self.axis_dpad_y = int(self.get_parameter("axis.dpad_y").value)
        self.social_input_path = Path(str(self.get_parameter("social.input_path").value))
        self.social_state_path = Path(str(self.get_parameter("social.state_path").value))
        self._social = None
        self._steering_feedback = None
        self._last_sent_twist = [0., 0., 0.]
        self._social_neutral = False
        self._social_armed = False
        self._gui_trial = None
        self._motion_plan = None
        self._gui_ready = self._gui_neutral = False
        if self.social_enabled:
            boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            self._social = SocialArbiter(boot_id)
            self._social.restore_pending(read_json(self.social_input_path), time.monotonic())
            self._gui_paths = {name: Path('/run/svtrobo-control')/f'svtrobo-ui-trial-{name}.json'
                               for name in ('request', 'heartbeat', 'input', 'state')}
            self._gui_trial = GuiTrialGate(boot_id, time.monotonic())
            self._gui_trial.restore_pending(read_json(self._gui_paths['input']))
            self._plan_paths = {name: Path('/run/svtrobo-control')/f'svtrobo-motion-plan-{name}.json'
                                for name in ('request', 'heartbeat', 'input', 'state')}
            self._motion_plan = MotionPlanGate(boot_id, time.monotonic())
            self._motion_plan.restore_pending(read_json(self._plan_paths['input']))

        self.btn_a = int(self.get_parameter("button.a").value)
        self.btn_b = int(self.get_parameter("button.b").value)
        self.btn_lb = int(self.get_parameter("button.lb").value)
        self.btn_rb = int(self.get_parameter("button.rb").value)
        self.btn_lt = int(self.get_parameter("button.lt").value)
        self.btn_rt = int(self.get_parameter("button.rt").value)

        self.joy = LinuxJoystickReader(device_path=device_path,
                                       press_button_indices=(self.btn_a, self.btn_b))
        self.joy.start()

        self.cmd_vel_pub = self.create_publisher(Twist, "/svtrobot_cmd", 10)
        self.lift_pub = self.create_publisher(Int32MultiArray, "/lift_control_cmd", 10)
        self.steering_prepare_pub = self.create_publisher(
            Float64MultiArray, "/svtrobot_steering_prepare", 10)
        self._steering_prepare_sub = self.create_subscription(
            Float64MultiArray, "/svtrobot_steering_prepare_status",
            self._on_steering_prepare_status, 10)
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
        self._arming_gate = ArmingGate(self.require_deadman, self.gate_until_first_a)

        self.get_logger().info(
            f"F710TeleopNode 已启动，设备: {device_path}, 频率: {publish_rate} Hz, "
            f"gate_until_first_a={self.gate_until_first_a}, require_deadman={self.require_deadman}, "
            f"estop_latch={self.estop_latch}, "
            f"ramp.norm_accel={self.ramp_norm_accel}, ramp.norm_decel={self.ramp_norm_decel}, "
            f"ramp.norm_angular_accel={self.ramp_norm_angular_accel}, "
            f"ramp.norm_angular_decel={self.ramp_norm_angular_decel}, "
            f"axes mapping: left_x={self.axis_left_x}, left_y={self.axis_left_y}, "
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

    def _handle_speed_scale_change(self) -> None:
        lt_pressed = self._get_button(self.btn_lt)
        rt_pressed = self._get_button(self.btn_rt)

        if rt_pressed and not self._prev_rt_pressed:
            old = self.speed_scale
            self.speed_scale = min(
                self._speed_scale_upper, self.speed_scale + self.speed_step
            )
            self.get_logger().info(f"RT 加速: {old:.2f} -> {self.speed_scale:.2f}")
            self._publish_speed_scale()

        if lt_pressed and not self._prev_lt_pressed:
            old = self.speed_scale
            self.speed_scale = max(self.speed_min, self.speed_scale - self.speed_step)
            self.get_logger().info(f"LT 减速: {old:.2f} -> {self.speed_scale:.2f}")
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

    def _read_stick_axis(self, key: str, index: int) -> float:
        raw = self._get_axis(index)
        if self.axis_smoothing_alpha > 1e-9:
            raw = self._smooth_axis(key, raw)
        return self._apply_deadzone(raw)

    def _compute_stick_targets(self) -> tuple:
        left_y = self._read_stick_axis("ly", self.axis_left_y)
        left_x = self._read_stick_axis("lx", self.axis_left_x)
        right_x = self._read_stick_axis("rx", self.axis_right_x)

        target_nx = -left_y
        target_ny = left_x
        target_nw = right_x

        if self.disable_left_x_when_right_active and abs(right_x) > 0:
            target_ny = 0.0

        return target_nx, target_ny, target_nw

    def _stick_targets_to_twist(self, nx: float, ny: float, nw: float) -> Twist:
        vx = nx * self.max_linear * self.speed_scale
        vy = ny * self.max_linear * self.speed_scale
        wz = nw * self.max_angular * self.speed_scale * self.angular_scale
        norm = math.hypot(vx, vy)
        linear_limit = self.max_linear * self.speed_scale
        if self.limit_linear_norm and norm > linear_limit and norm > 0.0:
            vx *= linear_limit / norm
            vy *= linear_limit / norm

        apply_right_invert = self.invert_right_x and nx >= 0.0

        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = -vy if self.invert_left_x else vy
        msg.angular.z = -wz if apply_right_invert else wz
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
        self._sanitize_twist(twist)
        idle = self._twist_is_idle(twist)
        if self.cmd_vel_publish_always or not idle or self._prev_cmd_vel_active:
            self.cmd_vel_pub.publish(twist)
            self._last_sent_twist = [twist.linear.x, twist.linear.y, twist.angular.z]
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
        self._publish_steering_prepare()
        self._reset_ramp_state()
        twist = Twist()
        self.cmd_vel_pub.publish(twist)
        self._last_sent_twist = [0., 0., 0.]
        self._publish_lift_stop()
        self._prev_cmd_vel_active = False

    def _publish_lift_stop(self) -> None:
        lift_msg = Int32MultiArray()
        lift_msg.data = [0, 0]
        self.lift_pub.publish(lift_msg)
        self._last_lift_direction = 0
        self._last_lift_speed = 0

    def _on_timer(self) -> None:
        try:
            self._on_timer_checked()
        except Exception:
            if self._social:
                self._social.cancel('teleop_exception')
            if getattr(self, '_gui_trial', None):
                self._gui_trial.cancel('teleop_exception')
            if getattr(self, '_motion_plan', None):
                self._motion_plan.cancel('teleop_exception')
            self._publish_all_stop()
            self._write_social_input(armed=False, neutral=False)
            self._write_gui_input()
            self._write_plan_input()
            raise

    def _publish_steering_prepare(self, heading=None, *, headings=None) -> None:
        def valid_angle(value):
            return (isinstance(value, (int, float)) and not isinstance(value, bool)
                    and math.isfinite(value) and -math.pi <= value <= math.pi)
        message = Float64MultiArray()
        if headings is not None:
            valid = (heading is None and isinstance(headings, Sequence) and len(headings) == 4
                     and all(valid_angle(value) for value in headings))
            message.data = [2.]+[float(value) for value in headings] if valid else [0., 0.]
        else:
            message.data = [1., float(heading)] if valid_angle(heading) else [0., 0.]
        self.steering_prepare_pub.publish(message)

    def _on_steering_prepare_status(self, message) -> None:
        self._steering_feedback = None
        values = getattr(message, 'data', None)
        if (not isinstance(values, Sequence) or len(values) not in (6, 11)
                or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                           and math.isfinite(v) for v in values)):
            return
        active, ready, heading, max_error, feedback_age, source_monotonic_s = values[:6]
        if (active not in (0., 1.) or ready not in (0., 1.)
                or (ready and not active) or not -math.pi <= heading <= math.pi
                or max_error < 0. or feedback_age < 0.):
            return
        metadata = {}
        if len(values) == 11:
            mode, headings = values[6], values[7:]
            if (mode not in (1., 2.) or any(abs(value) > math.pi for value in headings)
                    or mode == 1. and any(abs(math.remainder(value-heading, 2.*math.pi)) > 1e-9
                                         for value in headings)
                    or mode == 2. and heading != 0.):
                return
            metadata = dict(mode=int(mode), target_headings=[float(value) for value in headings])
        self._steering_feedback = {
            'active': bool(active), 'ready': bool(ready), 'heading': float(heading),
            'max_error': float(max_error), 'feedback_age': float(feedback_age),
            # Preserve driver publication time so DDS delay cannot renew age.
            'source_monotonic_s': float(source_monotonic_s),
            'received_monotonic_s': time.monotonic(),
            **metadata,
        }

    def _write_social_input(self, *, armed, neutral):
        if self._social:
            atomic_write_json(self.social_input_path, self._social.input_record(
                time.monotonic(), armed=armed, neutral=neutral, sent_twist=self._last_sent_twist,
                steering_feedback=self._steering_feedback))

    def _write_gui_input(self):
        gate = getattr(self, '_gui_trial', None)
        if gate is not None:
            atomic_write_json(self._gui_paths['input'], gate.input_record(time.monotonic(),
                manual_armed=self._arming_gate.armed, neutral=self._gui_neutral,
                ready=self._gui_ready, sent_twist=self._last_sent_twist,
                steering_feedback=self._steering_feedback,
                arm_resident_owner=self._social.resident_owner if self._social else None))

    def _write_plan_input(self):
        gate = getattr(self, '_motion_plan', None)
        if gate is not None:
            trial = getattr(self, '_gui_trial', None)
            atomic_write_json(self._plan_paths['input'], gate.input_record(time.monotonic(),
                manual_armed=self._arming_gate.armed, neutral=self._gui_neutral,
                ready=self._gui_ready, sent_twist=self._last_sent_twist,
                steering_feedback=self._steering_feedback,
                arm_resident_owner=self._social.resident_owner if self._social else None,
                other_control_busy=bool((trial and trial.busy) or (self._social and self._social.busy))))

    def _on_timer_checked(self) -> None:
        now = time.monotonic()
        if now - self._last_speed_scale_heartbeat >= 1.0:
            self._publish_speed_scale(force=True)
            self._last_speed_scale_heartbeat = now

        axis_indices = (self.axis_left_x, self.axis_left_y, self.axis_right_x)
        if self._social:
            axis_indices += (3, self.axis_dpad_x, self.axis_dpad_y)
        ready, generation = self.joy.ready_and_generation(
            axis_indices,
            (self.btn_a, self.btn_b, self.btn_lb, self.btn_rb, self.btn_lt, self.btn_rt),
        )
        # Do not extend A's held level in deadman mode. In latched mode, real
        # presses shorter than the 40 ms timer interval must still reach the gate.
        a = (self._get_button(self.btn_a) if self.require_deadman
             else self.joy.button_level_or_press(self.btn_a))
        b = self.joy.button_level_or_press(self.btn_b)
        neutral = all(abs(self._get_axis(i)) < self.deadzone for i in
                      (self.axis_left_x, self.axis_left_y, self.axis_right_x))
        neutral = neutral and not self._get_button(self.btn_lb) and not self._get_button(self.btn_rb)
        social_neutral = neutral
        if self._social:
            social_neutral = (neutral and abs(self._get_axis(3)) < self.deadzone
                              and not self._get_button(self.btn_lt) and not self._get_button(self.btn_rt))
            # A may arm only when the D-pad is centered. Once armed the hat is
            # an action trigger; it is deliberately excluded from override checks.
            neutral = (neutral and abs(self._get_axis(3)) < self.deadzone
                       and abs(self._get_axis(self.axis_dpad_x)) < self.deadzone
                       and abs(self._get_axis(self.axis_dpad_y)) < self.deadzone)
        in_startup = now - self._t_mono_start < self.startup_zero_cmd_sec
        previous = (self._arming_gate.armed, self._arming_gate.estop)
        allowed = self._arming_gate.update(ready and not in_startup, generation, a, b, neutral)
        current = (self._arming_gate.armed, self._arming_gate.estop)
        if current != previous:
            self.get_logger().info(
                "手柄已解锁：A 单次解锁模式" if current[0] and not self.require_deadman
                else "手柄已解锁：需按住 A" if current[0]
                else "手柄已锁定停车：回中、释放按键后重新按 A"
            )
        if not ready:
            if not self._input_timed_out:
                self.get_logger().warn("手柄设备未就绪或已断开：清零并锁定，重连后需回中再按 A")
            self._input_timed_out = True
            self._prev_lt_pressed = self._prev_rt_pressed = 0
        else:
            self._input_timed_out = False
            if (not b and not (self._social and self._social.busy)
                    and not (getattr(self, '_gui_trial', None) and self._gui_trial.busy)
                    and not (getattr(self, '_motion_plan', None) and self._motion_plan.busy)):
                self._handle_speed_scale_change()
        # Linux js only emits changed values. An unchanged stick is not a
        # disconnect; USB read errors clear all cached input and lock the gate.
        # The receiver remaining connected does not prove the radio link is alive.
        gui_gate = getattr(self, '_gui_trial', None)
        plan_gate = getattr(self, '_motion_plan', None)
        plan_exclusive = gui_exclusive = False
        plan_velocity = gui_velocity = [0., 0., 0.]
        if gui_gate is not None or plan_gate is not None:
            self._gui_ready = bool(ready and not in_startup)
            self._gui_neutral = bool(social_neutral and not a and not b
                and abs(self._get_axis(self.axis_dpad_x)) < self.deadzone
                and abs(self._get_axis(self.axis_dpad_y)) < self.deadzone)
        if plan_gate is not None:
            plan_state = read_json(self._plan_paths['state'])
            plan_request = read_json(self._plan_paths['request'])
            plan_heartbeat = read_json(self._plan_paths['heartbeat'])
            plan_exclusive, plan_velocity = plan_gate.step(now=time.monotonic(),
                ready=self._gui_ready, generation=generation,
                manual_armed=self._arming_gate.armed, neutral=self._gui_neutral,
                a=bool(a), b=bool(b), trial_busy=bool(gui_gate and gui_gate.busy),
                social_busy=self._social.busy if self._social else False,
                resident_owner=self._social.resident_owner if self._social else None,
                request=plan_request, heartbeat=plan_heartbeat, state=plan_state)
        if gui_gate is not None:
            # Only the explicit GUI gate may authorize this fixed trial while
            # the real manual A gate remains disarmed. No input is fabricated.
            gui_state = read_json(self._gui_paths['state'])
            gui_request = read_json(self._gui_paths['request'])
            gui_heartbeat = read_json(self._gui_paths['heartbeat'])
            gui_exclusive, gui_velocity = gui_gate.step(now=time.monotonic(),
                ready=self._gui_ready, generation=generation,
                manual_armed=self._arming_gate.armed, neutral=self._gui_neutral,
                a=bool(a), b=bool(b), social_busy=bool(plan_exclusive or (plan_gate and plan_gate.busy)
                    or (self._social and self._social.busy)),
                resident_owner=self._social.resident_owner if self._social else None,
                request=gui_request, heartbeat=gui_heartbeat, state=gui_state)
        exclusive = plan_exclusive or gui_exclusive
        if exclusive:
            # GUI A overrides are consumed, never queued for manual replay.
            self._arming_gate.armed = False
            self._arming_gate.estop = True
            self._arming_gate.neutral_seen = False
            allowed = False
        manual_allowed, macro_velocity = allowed, [0., 0., 0.]
        if self._social:
            # Read first: the coordinator may publish during this timer tick.
            # Comparing its new stamp with the tick's earlier `now` would make
            # a fresh state appear to come from the future and latch a stop.
            social_state = read_json(self.social_state_path)
            social_now = time.monotonic()
            manual_allowed, macro_velocity = self._social.step(
                now=social_now, ready=ready, generation=generation, armed=allowed,
                neutral=social_neutral, hat=(self._get_axis(self.axis_dpad_x),
                                             self._get_axis(self.axis_dpad_y)),
                b=bool(b), state=social_state)
        self._social_armed, self._social_neutral = allowed, social_neutral
        if exclusive:
            # Both GUI gates and the old arbiter have observed this tick before
            # selecting exactly one existing publisher. Pending cancellations
            # can therefore receive their ACK even when another gate owns zero.
            selected = plan_gate if plan_exclusive else gui_gate
            velocity = plan_velocity if plan_exclusive else gui_velocity
            other = gui_gate if plan_exclusive else plan_gate
            if ((other and other.busy) or (self._social and
                    (self._social.busy or self._social.resident_owner))):
                # A newly received resident/owner state may have appeared after
                # the selected gate ran earlier in this same timer tick.
                selected.cancel('other_control_owner_after_refresh')
                velocity = [0., 0., 0.]
            self._reset_ramp_state()
            self._publish_lift_stop()
            self._publish_steering_prepare(selected.prepare_heading,
                headings=getattr(selected, 'prepare_headings', None))
            twist = Twist()
            twist.linear.x, twist.linear.y, twist.angular.z = velocity
            self.cmd_vel_pub.publish(twist)
            self._last_sent_twist = list(velocity)
            self._prev_cmd_vel_active = not self._twist_is_idle(twist)
            self._write_social_input(armed=False, neutral=social_neutral)
            self._write_gui_input()
            self._write_plan_input()
            return
        self._publish_steering_prepare(self._social.prepare_heading if self._social else None)
        if not allowed or not manual_allowed:
            self._reset_ramp_state()
            self._publish_lift_stop()
            twist = Twist()
            if allowed:
                twist.linear.x, twist.linear.y, twist.angular.z = macro_velocity
            # Exactly one selected chassis command per tick, including zero.
            self.cmd_vel_pub.publish(twist)
            self._last_sent_twist = [twist.linear.x, twist.linear.y, twist.angular.z]
            self._prev_cmd_vel_active = not self._twist_is_idle(twist)
            self._write_social_input(armed=allowed, neutral=social_neutral)
            self._write_gui_input()
            self._write_plan_input()
            return
        self._force_zero_targets = False
        twist = self._compute_cmd_vel()
        self._maybe_log_axes(twist)
        self._publish_cmd_vel(twist)
        direction, speed = self._compute_lift_command()
        if direction != self._last_lift_direction or speed != self._last_lift_speed:
            msg = Int32MultiArray()
            msg.data = [direction, speed]
            self.lift_pub.publish(msg)
            self._last_lift_direction = direction
            self._last_lift_speed = speed
        self._write_social_input(armed=allowed, neutral=social_neutral)
        self._write_gui_input()
        self._write_plan_input()

    def destroy_node(self) -> bool:
        if self._social:
            self._social.cancel('teleop_shutdown')
        if getattr(self, '_gui_trial', None):
            self._gui_trial.cancel('teleop_shutdown')
        if getattr(self, '_motion_plan', None):
            self._motion_plan.cancel('teleop_shutdown')
        if rclpy.ok():
            self._publish_all_stop()
        try:
            self._write_social_input(armed=False, neutral=False)
            self._write_gui_input()
            self._write_plan_input()
        except OSError as error:
            self.get_logger().error(f'Social cancellation IPC failed: {error}')
        self.joy.stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = F710TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
