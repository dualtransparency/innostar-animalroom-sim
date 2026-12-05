#!/usr/bin/env python3
import threading
import time

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


CMD_SERVO_MOVE = 0x03
CMD_MULT_SERVO_UNLOAD = 0x14
CMD_MULT_SERVO_POS_READ = 0x15


class ServoSerialClient:
    def __init__(self, port: str, baudrate: int, timeout: float) -> None:
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
        )
        self._lock = threading.Lock()

        time.sleep(0.2)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    @staticmethod
    def angle_to_position(angle_deg: float) -> int:
        angle_deg = max(0.0, min(240.0, angle_deg))
        return int(round(angle_deg * 1000.0 / 240.0))

    @staticmethod
    def position_to_angle(position: int) -> float:
        angle_deg = position * 240.0 / 1000.0
        return round(max(0.0, min(240.0, angle_deg)), 3)

    def close(self) -> None:
        if self.ser.is_open:
            self.ser.close()

    def move_servos_by_angle(self, servo_angles, move_time_ms: int) -> None:
        servo_positions = {
            int(servo_id): self.angle_to_position(float(angle_deg))
            for servo_id, angle_deg in servo_angles.items()
        }
        self.move_servos(servo_positions, move_time_ms)

    def move_servos(self, servos, move_time_ms: int) -> None:
        if not servos:
            return

        if not 0 <= move_time_ms <= 65535:
            raise ValueError("运动时间必须在 0~65535ms 之间")

        count = len(servos)
        length = count * 3 + 5
        time_low = move_time_ms & 0xFF
        time_high = (move_time_ms >> 8) & 0xFF

        packet = [0x55, 0x55, length, CMD_SERVO_MOVE, count, time_low, time_high]
        for servo_id, position in servos.items():
            if not 0 <= int(servo_id) <= 253:
                raise ValueError(f"舵机ID超出范围: {servo_id}")
            if not 0 <= int(position) <= 1000:
                raise ValueError(f"舵机位置超出范围: {position}")

            packet.extend(
                [
                    int(servo_id),
                    int(position) & 0xFF,
                    (int(position) >> 8) & 0xFF,
                ]
            )

        with self._lock:
            self._send_packet(packet)

    def read_positions(self, servo_ids, timeout: float = 1.0):
        if not servo_ids:
            return {}

        count = len(servo_ids)
        packet = [0x55, 0x55, count + 3, CMD_MULT_SERVO_POS_READ, count]
        packet.extend(int(servo_id) for servo_id in servo_ids)

        with self._lock:
            self.ser.reset_input_buffer()
            self._send_packet(packet)
            response = self._read_packet(timeout=timeout)

        if response is None or len(response) < 5:
            return None

        if response[3] != CMD_MULT_SERVO_POS_READ:
            return None

        servo_count = response[4]
        positions = {}
        index = 5
        for _ in range(servo_count):
            if index + 2 >= len(response):
                break
            servo_id = response[index]
            position = response[index + 1] | (response[index + 2] << 8)
            positions[servo_id] = position
            index += 3

        return positions

    def read_angles(self, servo_ids, timeout: float = 1.0):
        positions = self.read_positions(servo_ids, timeout=timeout)
        if positions is None:
            return None

        return {
            str(servo_id): self.position_to_angle(position)
            for servo_id, position in positions.items()
        }

    def unload_servos(self, servo_ids) -> None:
        if not servo_ids:
            return

        count = len(servo_ids)
        packet = [0x55, 0x55, count + 3, CMD_MULT_SERVO_UNLOAD, count]
        packet.extend(int(servo_id) for servo_id in servo_ids)

        with self._lock:
            self._send_packet(packet)

    def _send_packet(self, packet) -> None:
        self.ser.write(bytes(packet))
        self.ser.flush()

    def _read_packet(self, timeout: float):
        start_time = time.monotonic()
        state = 0

        while time.monotonic() - start_time < timeout:
            data = self.ser.read(1)
            if not data:
                continue

            value = data[0]
            if state == 0:
                if value == 0x55:
                    state = 1
            else:
                if value == 0x55:
                    break
                state = 0
        else:
            return None

        length_byte = self._read_exact(1, timeout, start_time)
        if not length_byte:
            return None

        length = length_byte[0]
        remaining = self._read_exact(length - 1, timeout, start_time)
        if remaining is None or len(remaining) != length - 1:
            return None

        return bytes([0x55, 0x55, length]) + remaining

    def _read_exact(self, size: int, timeout: float, start_time: float):
        buffer = bytearray()
        while len(buffer) < size and time.monotonic() - start_time < timeout:
            chunk = self.ser.read(size - len(buffer))
            if chunk:
                buffer.extend(chunk)

        if len(buffer) != size:
            return None

        return bytes(buffer)


class VinciServoFeedbackNode(Node):
    def __init__(self) -> None:
        super().__init__("vinci_servo_feedback_node")

        self.declare_parameter("serial_port", "/dev/ttyACM1")
        self.declare_parameter("baudrate", 9600)
        self.declare_parameter("serial_timeout_sec", 0.1)
        self.declare_parameter("move_time_ms", 500)
        self.declare_parameter("poll_interval_sec", 0.05)
        self.declare_parameter("command_topic", "/vinci_servo_control")
        self.declare_parameter("position_topic", "/vinci_servo_position")
        self.declare_parameter("servo_ids", [1, 2])
        self.declare_parameter("min_angle_deg", 0.0)
        self.declare_parameter("max_angle_deg", 240.0)

        serial_port = self.get_parameter("serial_port").value
        baudrate = int(self.get_parameter("baudrate").value)
        serial_timeout_sec = float(self.get_parameter("serial_timeout_sec").value)
        self.move_time_ms = int(self.get_parameter("move_time_ms").value)
        poll_interval_sec = float(self.get_parameter("poll_interval_sec").value)
        command_topic = self.get_parameter("command_topic").value
        position_topic = self.get_parameter("position_topic").value
        self.servo_ids = [int(servo_id) for servo_id in self.get_parameter("servo_ids").value]
        self.min_angle_deg = float(self.get_parameter("min_angle_deg").value)
        self.max_angle_deg = float(self.get_parameter("max_angle_deg").value)

        self.servo_client = ServoSerialClient(
            port=serial_port,
            baudrate=baudrate,
            timeout=serial_timeout_sec,
        )

        self.command_sub = self.create_subscription(
            Float64MultiArray,
            command_topic,
            self.command_callback,
            10,
        )
        self.position_pub = self.create_publisher(Float64MultiArray, position_topic, 10)
        self.timer = self.create_timer(poll_interval_sec, self.publish_positions)

        self.get_logger().info(
            f"舵机反馈节点已启动: serial={serial_port}, command={command_topic}, "
            f"position={position_topic}"
        )

    def command_callback(self, msg: Float64MultiArray) -> None:
        angles = list(msg.data)
        if len(angles) != len(self.servo_ids):
            self.get_logger().warning(
                f"控制数组长度应为 {len(self.servo_ids)}，当前收到 {len(angles)}"
            )
            return

        servo_angles = {}
        for servo_id, angle_deg in zip(self.servo_ids, angles):
            try:
                angle_deg = float(angle_deg)
            except (TypeError, ValueError):
                self.get_logger().warning(f"舵机 {servo_id} 的角度不是数字: {angle_deg}")
                return

            if not self.min_angle_deg <= angle_deg <= self.max_angle_deg:
                self.get_logger().warning(
                    f"舵机 {servo_id} 的角度 {angle_deg} 超出范围，允许范围为 "
                    f"{self.min_angle_deg}~{self.max_angle_deg}°"
                )
                return

            servo_angles[servo_id] = angle_deg

        try:
            self.servo_client.move_servos_by_angle(servo_angles, self.move_time_ms)
        except (ValueError, serial.SerialException) as exc:
            self.get_logger().error(f"发送舵机控制命令失败: {exc}")

    def publish_positions(self) -> None:
        try:
            positions = self.servo_client.read_angles(self.servo_ids, timeout=1.0)
        except serial.SerialException as exc:
            self.get_logger().error(f"读取舵机角度失败: {exc}")
            return

        if positions is None:
            self.get_logger().warning("未收到舵机位置反馈")
            return

        msg = Float64MultiArray()
        msg.data = [positions.get(str(servo_id), 0.0) for servo_id in self.servo_ids]
        self.position_pub.publish(msg)

    def destroy_node(self):
        try:
            if hasattr(self, "servo_client"):
                self.servo_client.close()
        finally:
            super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = VinciServoFeedbackNode()
    except serial.SerialException as exc:
        temp_node = Node("vinci_servo_feedback_node_init")
        temp_node.get_logger().fatal(f"舵机串口打开失败: {exc}")
        temp_node.destroy_node()
        rclpy.shutdown()
        return

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
