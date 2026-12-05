#!/usr/bin/env python3
"""Monitor manual control, with an optional deadline; never generate motion."""
import json
import logging
from logging.handlers import RotatingFileHandler
import math
import socket
import struct
import time
from pathlib import Path


class SessionState:
    def __init__(self, start, duration_s=0.0):
        self.start = start
        self.duration_s = duration_s
        self.ready = False
        self.faults = {}
        self.currents = {}
        self.last_hub = {}
        self.last_current = {}
        self.last_steer = {}
        self.steer_fault = {}
        self.high_current_since = None
        self.command = [0.0, 0.0, 0.0]
        self.last_command = None
        self.last_teleop = None
        self.input_lost = False

    def reason(self, now):
        if self.input_lost:
            return 'JOYSTICK_DEVICE_LOST'
        if any(self.faults.values()):
            return 'HUB_FAULT'
        if any(self.steer_fault.values()):
            return 'STEERING_FAULT'
        peak = max((abs(v) for pair in self.currents.values() for v in pair), default=0)
        if peak >= 12.0:
            return 'CURRENT_AT_LEAST_12A'
        if peak >= 6.0:
            if self.high_current_since is None:
                self.high_current_since = now
            if now - self.high_current_since >= 0.5:
                return 'CURRENT_AT_LEAST_6A_FOR_0.5S'
        else:
            self.high_current_since = None
        complete = all(n in self.last_hub and n in self.last_current for n in (1, 2))
        complete = complete and all(n in self.last_steer for n in (101, 102, 103, 104))
        if complete:
            self.ready = True
        if self.ready:
            if any(now - self.last_hub[n] > 1.0 or now - self.last_current[n] > 1.0 for n in (1, 2)):
                return 'HUB_FEEDBACK_TIMEOUT'
            if any(now - self.last_steer[n] > 1.0 for n in (101, 102, 103, 104)):
                return 'STEERING_FEEDBACK_TIMEOUT'
        elif now - self.start > 8.0:
            return 'STARTUP_FEEDBACK_MISSING'
        if self.last_teleop is not None:
            if now - self.last_teleop > 2.5:
                return 'TELEOP_HEARTBEAT_TIMEOUT'
        elif now - self.start > 60.0:
            return 'TELEOP_NOT_STARTED'
        if any(abs(x) > 1e-4 for x in self.command):
            if self.last_command is None or now - self.last_command > 0.5:
                return 'COMMAND_STREAM_TIMEOUT'
        if self.duration_s > 0 and now - self.start >= self.duration_s:
            return 'SESSION_TIME_COMPLETE'
        return None


def main():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float32, Float64MultiArray

    rclpy.init()
    node = Node('manual_session_guard')
    node.declare_parameter('session_duration_s', 0.0)
    duration = float(node.get_parameter('session_duration_s').value)
    state = SessionState(time.monotonic(), duration)
    latest = {'steering': None, 'rpm': None, 'hub_status': None, 'speed_scale': None}
    folder = Path.home() / '.local/state/svtrobo'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / 'base_guard.jsonl'
    log = logging.getLogger('svtrobo_guard')
    log.setLevel(logging.INFO)
    handler = RotatingFileHandler(path, maxBytes=5 * 1024 * 1024, backupCount=3)
    log.addHandler(handler)
    sockets = []
    for iface in ('can3', 'can2'):
        can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        if iface == 'can3':
            filters = [(0x581, 0x800007FF), (0x582, 0x800007FF)]
        else:
            filters = [(0x80000000 | (2 << 24) | (n << 8), 0x9F00FF00) for n in (101, 102, 103, 104)]
        can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                       b''.join(struct.pack('=II', cid, mask) for cid, mask in filters))
        can.bind((iface,))
        can.setblocking(False)
        sockets.append(can)

    def command(msg):
        state.command = [msg.linear.x, msg.linear.y, msg.angular.z]
        state.last_command = time.monotonic()
        if not all(math.isfinite(v) for v in state.command):
            raise ValueError('nonfinite command')

    def heartbeat(msg):
        latest['speed_scale'] = float(msg.data)
        state.last_teleop = time.monotonic()

    subs = [node.create_subscription(Twist, '/svtrobot_cmd', command, 10),
            node.create_subscription(Float32, '/teleop_speed_scale', heartbeat, 10),
            node.create_subscription(Float64MultiArray, '/all_steering_angles',
                                     lambda m: latest.update(steering=list(m.data)), 10),
            node.create_subscription(Float64MultiArray, '/all_wheel_rpm',
                                     lambda m: latest.update(rpm=list(m.data)), 10),
            node.create_subscription(Float64MultiArray, '/all_hub_status',
                                     lambda m: latest.update(hub_status=list(m.data)), 10)]
    print('SESSION_LOG ' + str(path), flush=True)
    print('SESSION_DURATION_SECONDS ' + str(duration), flush=True)
    last_poll = last_log = 0.0
    announced = False
    reason = 'INTERRUPTED'
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            if now - last_poll >= 0.2:
                for n in (1, 2):
                    for index, sub in ((0x603F, 0), (0x6077, 3)):
                        data = bytes((0x40, index & 255, index >> 8, sub, 0, 0, 0, 0))
                        sockets[0].send(struct.pack('=IB3x8s', 0x600 + n, 8, data))
                last_poll = now
            for which, can in enumerate(sockets):
                for _ in range(1000):
                    try:
                        cid, size, data = struct.unpack('=IB3x8s', can.recv(16))
                    except BlockingIOError:
                        break
                    if size != 8:
                        continue
                    if which == 0 and cid in (0x581, 0x582):
                        n = cid - 0x580
                        if data[:4] == bytes.fromhex('433f6000'):
                            state.faults[n] = int.from_bytes(data[4:], 'little')
                            state.last_hub[n] = now
                        elif data[:4] == bytes.fromhex('43776003'):
                            state.currents[n] = [v / 10.0 for v in struct.unpack('<hh', data[4:])]
                            state.last_current[n] = now
                    elif which == 1 and (cid & 0x80000000) and ((cid >> 24) & 31) == 2:
                        n = (cid >> 8) & 255
                        if n in (101, 102, 103, 104):
                            state.last_steer[n] = now
                            state.steer_fault[n] = (cid >> 16) & 63
            reason = state.reason(now)
            if state.ready and not announced:
                print('SESSION_GUARD_READY: CAN faults/current/feedback monitored', flush=True)
                announced = True
            if now - last_log >= 0.2 or reason:
                log.info(json.dumps({'elapsed': now - state.start, 'faults': state.faults,
                                      'currents_A': state.currents, 'command': state.command,
                                      'steer_faults': state.steer_fault, **latest}))
                last_log = now
            if reason:
                break
    except KeyboardInterrupt:
        reason = 'INTERRUPTED'
    except Exception as error:
        reason = 'GUARD_ERROR: ' + repr(error)
    finally:
        print('SESSION_GUARD_EXIT ' + str(reason), flush=True)
        log.info(json.dumps({'exit_reason': reason, 'faults': state.faults,
                              'currents_A': state.currents, **latest}))
        handler.close()
        for can in sockets:
            can.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if reason in ('SESSION_TIME_COMPLETE', 'INTERRUPTED') else 2


if __name__ == '__main__':
    raise SystemExit(main())
