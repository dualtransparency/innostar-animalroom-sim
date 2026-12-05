#!/usr/bin/env python3
"""Receive-only ZLAC8015D feedback guard for short social-navigation actions.

No CAN transmit or ROS command API exists here. The running base feedback node
must supply SDO requests. Constructing the monitor does not open a device; call
``open()``, then ``poll()`` and ``health()`` from the command owner's loop.

RPM scale follows wheel_motor.cpp::read_actual_speed_lr_0p1rpm and
zlac8015d_rpm_node.cpp (606C:03 / 10). The 0.647 m circumference is the vendor
params.yaml value, not a ground calibration. Each wheel accumulates the larger
endpoint speed plus 0.1 RPM quantisation allowance. This is a conservative
sample-based estimate, NOT measured world displacement or a guaranteed bound:
unobserved speed spikes, slip, wheel radius error and external pushing remain.
Position 6064 counts are logged without inventing a metres/count conversion.
Separately, observed_wheel_travel_m integrates the absolute RPM samples with a
trapezoid and no artificial margin. It tests whether wheels actually rolled;
it is still an uncalibrated wheel-distance estimate, not world displacement.
"""
import argparse
import json
import math
import socket
import struct
import time


SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
FRAME = struct.Struct("=IB3x8s")
STAMP = struct.Struct("@ll")
NODES = {0x581: "front", 0x582: "rear"}
ESSENTIAL = ((0x606C, 3), (0x6077, 3), (0x603F, 0))


class BaseMonitorError(RuntimeError):
    """Caller must stop the action; this monitor itself cannot stop a motor."""


class BaseMotionMonitor:
    def __init__(self, interface="can3", *, wheel_perimeter=0.647,
                 freshness_s=0.25, max_speed_m_s=0.20, distance_limit_m=0.55,
                 stationary_rpm=0.3, stationary_s=0.5,
                 clock=time.monotonic, wall_clock_ns=time.time_ns):
        for name, value in (("wheel_perimeter", wheel_perimeter),
                            ("freshness_s", freshness_s),
                            ("max_speed_m_s", max_speed_m_s),
                            ("distance_limit_m", distance_limit_m),
                            ("stationary_s", stationary_s)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"Invalid {name}")
        if not math.isfinite(stationary_rpm) or stationary_rpm < 0:
            raise ValueError("Invalid stationary_rpm")
        self.interface = interface
        self.wheel_perimeter = wheel_perimeter
        self.freshness_s = freshness_s
        self.max_speed_m_s = max_speed_m_s
        self.distance_limit_m = distance_limit_m
        self.stationary_rpm = stationary_rpm
        self.stationary_s = stationary_s
        self.clock, self.wall_clock_ns = clock, wall_clock_ns
        self.sock = None
        self.samples = {}
        self.distance = {node: [0.0, 0.0] for node in NODES}
        self.observed_distance = {node: [0.0, 0.0] for node in NODES}
        self.stationary_since = {node: None for node in NODES}
        self.high_current_since = {node: None for node in NODES}
        self.error = None
        self.clock_offset = None
        self.distance_epoch = None
        self.accepted_frames = 0
        self.stationary_pause_since = None
        self.stationary_pause_until = 0.

    def set_stationary_pause(self, paused):
        """Renew a short zero-RPM allowance exemption, never waive actual travel.

        The command owner calls this only while holding zero for an obstacle
        and after checking stationary odometry. This receiver additionally
        requires healthy, stationary feedback and exactly zero on all wheels.
        A missed renewal, nonzero RPM or stale sample restores the full margin.
        """
        if type(paused) is not bool:
            raise ValueError('Pause must be boolean')
        now = self.clock()
        proven = False
        if paused:
            try:
                self.health(stationary=True)
                proven = all(self.samples[(node, 0x606C, 3)]['value'] == [0, 0]
                             for node in NODES)
            except BaseMonitorError:
                if self.error:
                    raise
        if not proven:
            self.stationary_pause_since = None
            self.stationary_pause_until = 0.
        else:
            if self.stationary_pause_since is None or now > self.stationary_pause_until:
                self.stationary_pause_since = now
            self.stationary_pause_until = now + self.freshness_s

    def open(self):
        if self.sock is not None:
            raise RuntimeError("Monitor already open")
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            # CAN_ERR_FLAG in a filter *mask* selects the error-frame list;
            # it must not be used as a normal exclusion bit (linux/can.h).
            # Error reception is off by default; ingest also requires exact IDs.
            filters = b"".join(struct.pack("=II", cid, 0xC00007FF) for cid in NODES)
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
            sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            sock.bind((self.interface,))
            sock.setblocking(False)
        except BaseException:
            sock.close()
            raise
        self.sock = sock
        return self

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *_):
        self.close()

    def _fail(self, reason):
        if self.error is None:
            self.error = reason

    def ingest(self, frame, ancillary, flags=0):
        """Ingest one recvmsg result. Faults latch; health() raises them."""
        if flags & socket.MSG_DONTROUTE:
            return False  # A locally transmitted frame is not device feedback.
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            self._fail("TRUNCATED_CAN_MESSAGE")
            return False
        if len(frame) != FRAME.size:
            return False
        node, length, data = FRAME.unpack(frame)
        if node not in NODES or length != 8:
            return False
        command, index, sub = data[0], int.from_bytes(data[1:3], "little"), data[3]
        known = ((index, sub) in ESSENTIAL or
                 (index == 0x6064 and sub in (1, 2)) or
                 (index == 0x2032 and sub in (1, 2, 3)) or
                 (index == 0x2035 and sub == 0) or
                 (index == 0x6041 and sub == 0))
        if not known:
            return False
        if command == 0x80:
            self._fail(f"SDO_ABORT_{node:03x}_{index:04x}_{sub:02x}")
            return False
        if command != 0x43 and not (command == 0x4B and index in (0x2032, 0x2035)):
            return False
        stamps = [value for level, kind, value in ancillary
                  if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS]
        if len(stamps) != 1 or len(stamps[0]) < STAMP.size:
            self._fail("MISSING_KERNEL_TIMESTAMP")
            return False
        sec, ns = STAMP.unpack_from(stamps[0])
        if sec < 0 or not 0 <= ns < 1_000_000_000:
            self._fail("INVALID_KERNEL_TIMESTAMP")
            return False
        stamp_ns = sec * 1_000_000_000 + ns
        now, wall_ns = self.clock(), self.wall_clock_ns()
        offset = wall_ns / 1e9 - now
        if self.clock_offset is None:
            self.clock_offset = offset
        elif abs(offset - self.clock_offset) > 0.05:
            self._fail("RECEIVE_CLOCK_DISCONTINUITY")
            return False
        age = (wall_ns - stamp_ns) / 1e9
        if age < -0.001:
            self._fail("FUTURE_KERNEL_TIMESTAMP")
            return False
        received = now - max(age, 0.0)
        key = (node, index, sub)
        previous = self.samples.get(key)
        if previous is not None and stamp_ns <= previous["kernel_ns"]:
            return False  # Reprocessing cached/out-of-order feedback adds no life.
        if (index, sub) in ESSENTIAL and age > self.freshness_s:
            self._fail(f"QUEUED_FEEDBACK_TOO_OLD_{node:03x}_{index:04x}")
        value = self._decode(index, data)
        self.samples[key] = {"value": value, "received": received, "kernel_ns": stamp_ns}
        self.accepted_frames += 1
        if (index, sub) == (0x606C, 3):
            self._speed(node, value, received, previous)
        elif (index, sub) == (0x6077, 3):
            peak = max(abs(raw) / 10.0 for raw in value)
            if peak >= 12:
                self._fail(f"CURRENT_AT_LEAST_12A_{node:03x}")
            if peak >= 6:
                if self.high_current_since[node] is None:
                    self.high_current_since[node] = received
                elif received - self.high_current_since[node] >= 0.5:
                    self._fail(f"CURRENT_AT_LEAST_6A_FOR_0.5S_{node:03x}")
            else:
                self.high_current_since[node] = None
        elif (index, sub) == (0x603F, 0) and value:
            self._fail(f"HUB_FAULT_{node:03x}_{value:08x}")
        elif (index, sub) == (0x6041, 0) and any(word & 8 for word in value):
            self._fail(f"HUB_STATUSWORD_FAULT_{node:03x}")
        return True

    @staticmethod
    def _decode(index, data):
        if index in (0x606C, 0x6077):
            return list(struct.unpack("<hh", data[4:]))
        if index == 0x6041:
            return list(struct.unpack("<HH", data[4:]))
        if index == 0x6064:
            return struct.unpack("<i", data[4:])[0]
        if index == 0x2032:
            return struct.unpack("<h", data[4:6])[0] / 10.0
        if index == 0x2035:
            return struct.unpack("<H", data[4:6])[0] / 100.0
        return int.from_bytes(data[4:], "little")

    def _speed(self, node, raw, received, previous):
        rpm = [abs(v) / 10.0 for v in raw]
        if max(rpm) * self.wheel_perimeter / 60.0 > self.max_speed_m_s:
            self._fail(f"WHEEL_SPEED_LIMIT_{node:03x}")
        if max(rpm) <= self.stationary_rpm:
            if self.stationary_since[node] is None:
                self.stationary_since[node] = received
        else:
            self.stationary_since[node] = None
        if previous is None:
            return
        full_dt = received - previous["received"]
        if full_dt > self.freshness_s:
            self._fail(f"RPM_SAMPLE_GAP_{node:03x}")
        if full_dt <= 0:
            self._fail("NONMONOTONIC_RPM_TIMESTAMP")
            return
        dt = full_dt
        if self.distance_epoch is not None:
            dt = max(0.0, received - max(previous["received"], self.distance_epoch))
        paused_zero = (self.stationary_pause_since is not None
            and previous['received'] >= self.stationary_pause_since
            and self.clock() <= self.stationary_pause_until
            and raw == [0, 0] and previous['value'] == [0, 0]
            and all(self.samples.get((n, 0x606C, 3), {}).get('value') == [0, 0]
                    for n in NODES)
            and all(0 <= self.clock()-self.samples.get((n, i, s), {}).get('received', -1e9)
                    <= self.freshness_s for n in NODES for i, s in ESSENTIAL))
        for side in (0, 1):
            # Absolute wheel travel cannot cancel when direction changes.
            previous_rpm = abs(previous["value"][side]) / 10.0
            envelope = max(previous_rpm, rpm[side]) + (0. if paused_zero else 0.1)
            self.distance[node][side] += envelope * self.wheel_perimeter * dt / 60.0
            # Interpolate at a reset boundary inside the sample interval. The
            # observed integral deliberately excludes quantisation allowance;
            # stationary zero reports must never count as successful travel.
            start_rpm = previous_rpm + (rpm[side]-previous_rpm)*(1.0-dt/full_dt)
            mean_rpm = (start_rpm+rpm[side])/2.0
            self.observed_distance[node][side] += mean_rpm * self.wheel_perimeter * dt / 60.0
        if max(max(pair) for pair in self.distance.values()) >= self.distance_limit_m:
            self._fail("WHEEL_TRAVEL_ESTIMATE_LIMIT")

    def poll(self, max_frames=2048):
        if self.sock is None:
            raise RuntimeError("Monitor not open")
        for count in range(max_frames):
            try:
                frame, ancillary, flags, _ = self.sock.recvmsg(FRAME.size, 128)
            except BlockingIOError:
                return count
            except OSError as exc:
                self._fail(f"CAN_RECEIVE_ERROR_{exc.errno}")
                raise BaseMonitorError(self.error) from exc
            self.ingest(frame, ancillary, flags)
        self._fail("CAN_RECEIVE_BACKLOG")
        raise BaseMonitorError(self.error)

    def health(self, stationary=False):
        now = self.clock()
        if self.error:
            raise BaseMonitorError(self.error)
        for node in NODES:
            for index, sub in ESSENTIAL:
                sample = self.samples.get((node, index, sub))
                if sample is None:
                    raise BaseMonitorError(f"MISSING_FEEDBACK_{node:03x}_{index:04x}")
                if now - sample["received"] > self.freshness_s:
                    self._fail(f"STALE_FEEDBACK_{node:03x}_{index:04x}")
                    raise BaseMonitorError(self.error)
            since = self.high_current_since[node]
            if since is not None and now - since >= 0.5:
                self._fail(f"CURRENT_AT_LEAST_6A_FOR_0.5S_{node:03x}")
                raise BaseMonitorError(self.error)
            since = self.stationary_since[node]
            if stationary and (since is None or now - since < self.stationary_s):
                raise BaseMonitorError(f"NOT_STATIONARY_{node:03x}")
        return self.snapshot()

    def reset_distance(self):
        """Start a new action only after observed stationary, healthy feedback."""
        self.health(stationary=True)
        self.distance = {node: [0.0, 0.0] for node in NODES}
        self.observed_distance = {node: [0.0, 0.0] for node in NODES}
        self.distance_epoch = self.clock()
        self.set_stationary_pause(False)

    def snapshot(self):
        now = self.clock()
        hubs = {}
        for node, name in NODES.items():
            samples = {f"{i:04x}:{s:02x}": {"value": v["value"],
                       "age_s": max(0.0, now-v["received"]), "kernel_ns": v["kernel_ns"]}
                       for (n, i, s), v in self.samples.items() if n == node}
            raw = self.samples.get((node, 0x606C, 3), {}).get("value")
            current = self.samples.get((node, 0x6077, 3), {}).get("value")
            hubs[name] = {"raw_speed_0p1rpm": raw,
                          "wheel_rpm_vendor_sign": None if raw is None else [-v/10.0 for v in raw],
                          "current_A": None if current is None else [v/10.0 for v in current],
                          "wheel_travel_estimate_m": list(self.distance[node]),
                          "observed_wheel_travel_m": list(self.observed_distance[node]), "samples": samples}
        return {"interface": self.interface, "fault": self.error, "hubs": hubs,
                "distance_estimate_m": max(max(v) for v in self.distance.values()),
                "observed_wheel_travel_m": max(max(v) for v in self.observed_distance.values()),
                "observed_wheel_travel_min_m": min(min(v) for v in self.observed_distance.values()),
                "distance_estimate_method": "maximum_endpoint_absolute_rpm_plus_0p1rpm_allowance",
                "stationary_pause_zero_allowance_exempt": self.stationary_pause_since is not None
                    and now <= self.stationary_pause_until,
                "observed_wheel_travel_method": "trapezoidal_absolute_rpm_without_allowance",
                "distance_limit_m": self.distance_limit_m,
                "wheel_perimeter_m": self.wheel_perimeter,
                "max_wheel_speed_m_s": self.max_speed_m_s,
                "distance_calibrated": False, "world_pose_available": False,
                "freshness_s": self.freshness_s, "accepted_frames": self.accepted_frames}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="can3")
    parser.add_argument("--duration", type=float, default=2.0)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 0 < args.duration <= 5:
        parser.error("--duration must be greater than zero and at most five seconds")
    with BaseMotionMonitor(args.interface) as monitor:
        deadline = time.monotonic() + args.duration
        while time.monotonic() < deadline:
            monitor.poll()
            time.sleep(0.005)
        try:
            monitor.health(stationary=True)
        except BaseMonitorError as exc:
            print(json.dumps({"healthy_stationary": False, "reason": str(exc), **monitor.snapshot()}))
            return 1
        print(json.dumps({"healthy_stationary": True, **monitor.snapshot()}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
