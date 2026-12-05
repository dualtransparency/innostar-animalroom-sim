#!/usr/bin/env python3
"""Passive, timestamped wheel feedback. No CAN transmission API or ROS I/O.

Physical array order is FL, FR, RL, RR. The front hub's channel order is
FR, FL, unlike its legacy ROS topic labels. Hub RPM units are 0.1 RPM;
encoder counts retain their raw sign and have no assumed metres/count scale.
"""
import errno
import math
import socket
import struct
import time


FRAME = struct.Struct('=IB3x8s')
STAMP = struct.Struct('@ll')
SO_TIMESTAMPNS = getattr(socket, 'SO_TIMESTAMPNS', 35)
EFF, RTR, ERR = 0x80000000, 0x40000000, 0x20000000
DRIVE_IDS = (0x581, 0x582)
STEER_IDS = (0x65, 0x66, 0x67, 0x68)
FRESHNESS_S, MAX_SKEW_S = .25, .10
PHYSICAL_CHANNELS = (1, 0, 2, 3)
PHYSICAL_SIGNS = (1., -1., -1., -1.)


def wrap_to_pi(value):
    return (value+math.pi) % (2.*math.pi)-math.pi


class PassiveWheelFeedback:
    """Receive existing device replies only; construction never opens devices.

RPM, all four steering status frames and both hub fault registers must be
fresh for ``valid``. Encoder counts are optional observations, with independent
timestamps/validity; absent counts never become fabricated zero counts.
Errors and device fault bits invalidate the current snapshot, not a permanent
latch: a complete, fresh, fault-free set of replies can restore validity.
"""
    def __init__(self, steering_zeros_rad, can_steer='can2', can_drive='can3',
                 clock=time.monotonic, wall_clock_ns=time.time_ns):
        zeros = list(steering_zeros_rad)
        if len(zeros) != 4 or not all(isinstance(v, (int, float)) and
                not isinstance(v, bool) and math.isfinite(v) for v in zeros):
            raise ValueError('Four finite physical-order steering zeros required')
        if not all(isinstance(v, str) and v for v in (can_steer, can_drive)) or can_steer == can_drive:
            raise ValueError('Distinct steering and drive CAN interfaces required')
        self.steering_zeros_rad = tuple(float(v) for v in zeros)
        self.can_steer, self.can_drive = can_steer, can_drive
        self.clock, self.wall_clock_ns = clock, wall_clock_ns
        self.sockets = {}
        self.samples = {}
        self.clock_offset_s = None
        self.accepted_frames = self.rejected_frames = 0
        self.last_rejection = None

    def open(self):
        if self.sockets:
            raise RuntimeError('Passive wheel feedback already open')
        try:
            for interface, ids, mask in (
                (self.can_steer, [EFF | (2 << 24) | (m << 8) for m in STEER_IDS],
                 EFF | RTR | 0x1F00FF00),
                (self.can_drive, list(DRIVE_IDS), EFF | RTR | 0x7FF),
            ):
                sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.sockets[interface] = sock
                # ERR must not be placed in a normal filter mask: Linux uses
                # that bit to select the error-frame filter list instead.
                filters = b''.join(struct.pack('=II', cid, mask) for cid in ids)
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
                sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
                sock.bind((interface,))
                sock.setblocking(False)
        except BaseException:
            self.close()
            raise
        # Reopening must not inherit a previous connection's cached validity.
        self.samples.clear()
        self.clock_offset_s = None
        return self

    def close(self):
        sockets, self.sockets = self.sockets, {}
        self.samples.clear()
        for sock in sockets.values():
            sock.close()

    def _reject(self, reason):
        self.rejected_frames += 1
        self.last_rejection = reason
        return False

    def ingest(self, interface, frame, ancillary, flags=0):
        """Decode one recvmsg result, exposed for hardware-isolated testing."""
        if flags & socket.MSG_DONTROUTE:
            return self._reject('LOCAL_ECHO')
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            return self._reject('TRUNCATED_FRAME_OR_TIMESTAMP')
        if len(frame) != FRAME.size:
            return self._reject('NOT_CLASSIC_CAN_FRAME')
        cid, length, data = FRAME.unpack(frame)
        if length != 8 or cid & (RTR | ERR):
            return self._reject('INVALID_CAN_FLAGS_OR_LENGTH')
        if interface == self.can_steer:
            if not cid & EFF or (cid >> 24) & 31 != 2 or (cid >> 8) & 255 not in STEER_IDS:
                return self._reject('NOT_STEERING_STATUS_TYPE2')
            motor = (cid >> 8) & 255
            raw = struct.unpack_from('>H', data)[0]
            key = ('steer', motor)
            value = dict(angle=(raw/32767.-1.)*4.*math.pi,
                         fault=(cid >> 16) & 63, mode=(cid >> 22) & 3)
        elif interface == self.can_drive:
            if cid not in DRIVE_IDS:  # Also rejects extended-ID aliases.
                return self._reject('NOT_DRIVE_REPLY')
            index, sub = int.from_bytes(data[1:3], 'little'), data[3]
            if data[0] != 0x43:
                return self._reject('NOT_EXPEDITED_FOUR_BYTE_REPLY')
            if (index, sub) == (0x606C, 3):
                key, value = ('rpm', cid), list(struct.unpack('<hh', data[4:]))
            elif (index, sub) == (0x603F, 0):
                key, value = ('fault', cid), int.from_bytes(data[4:], 'little')
            elif index == 0x6064 and sub in (1, 2):
                key, value = ('encoder', cid, sub), struct.unpack('<i', data[4:])[0]
            else:
                return self._reject('UNUSED_DRIVE_REGISTER')
        else:
            return self._reject('UNKNOWN_INTERFACE')

        stamps = [v for level, kind, v in ancillary
                  if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS]
        if len(stamps) != 1 or len(stamps[0]) < STAMP.size:
            return self._reject('MISSING_KERNEL_TIMESTAMP')
        seconds, nanos = STAMP.unpack_from(stamps[0])
        if seconds < 0 or not 0 <= nanos < 1_000_000_000:
            return self._reject('INVALID_KERNEL_TIMESTAMP')
        kernel_ns = seconds*1_000_000_000+nanos
        now, wall = self.clock(), self.wall_clock_ns()
        age = (wall-kernel_ns)/1e9
        offset = wall/1e9-now
        if self.clock_offset_s is None:
            self.clock_offset_s = offset
        elif abs(offset-self.clock_offset_s) > .05:
            self.samples.clear()
            self.clock_offset_s = offset
            return self._reject('RECEIVE_CLOCK_DISCONTINUITY')
        if age < -.001:
            return self._reject('FUTURE_KERNEL_TIMESTAMP')
        if age > FRESHNESS_S:
            return self._reject('QUEUED_FEEDBACK_TOO_OLD')
        previous = self.samples.get(key)
        if previous is not None and kernel_ns <= previous['kernel_ns']:
            return self._reject('DUPLICATE_OR_REGRESSED_TIMESTAMP')
        self.samples[key] = dict(value=value, source_s=now-max(age, 0.), kernel_ns=kernel_ns)
        self.accepted_frames += 1
        return True

    def poll(self):
        if set(self.sockets) != {self.can_steer, self.can_drive}:
            raise RuntimeError('Passive wheel feedback is not open')
        accepted = 0
        try:
            for interface, sock in self.sockets.items():
                for _ in range(256):
                    try:
                        frame, ancillary, flags, _ = sock.recvmsg(
                            FRAME.size, socket.CMSG_SPACE(STAMP.size), socket.MSG_DONTWAIT)
                    except OSError as exc:
                        if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                            break
                        if exc.errno == errno.EINTR:
                            continue
                        raise
                    accepted += int(self.ingest(interface, frame, ancillary, flags))
        except BaseException:
            self.close()
            raise
        return accepted

    def snapshot(self, now_s=None):
        now = self.clock() if now_s is None else now_s
        if not isinstance(now, (int, float)) or isinstance(now, bool) or not math.isfinite(now):
            raise ValueError('Finite monotonic snapshot time required')
        rpm_samples = [self.samples.get(('rpm', node)) for node in DRIVE_IDS]
        steer_samples = [self.samples.get(('steer', motor)) for motor in STEER_IDS]
        faults = [self.samples.get(('fault', node)) for node in DRIVE_IDS]
        raw_rpm = [v for s in rpm_samples for v in (s['value'] if s else [None, None])]
        raw_times = [s['source_s'] if s else None for s in rpm_samples for _ in range(2)]
        wheel_rpm = [None if raw_rpm[i] is None else sign*raw_rpm[i]/10.
                     for i, sign in zip(PHYSICAL_CHANNELS, PHYSICAL_SIGNS)]
        rpm_times = [raw_times[i] for i in PHYSICAL_CHANNELS]
        steer_times = [s['source_s'] if s else None for s in steer_samples]
        raw_angles = [s['value']['angle'] if s else None for s in steer_samples]
        angles = [None if raw is None else wrap_to_pi(raw-zero)
                  for raw, zero in zip(raw_angles, self.steering_zeros_rad)]
        source_times = rpm_times+steer_times
        ages = [None if t is None else now-t for t in source_times]
        present_times = [t for t in source_times if t is not None]
        skew = max(present_times)-min(present_times) if len(present_times) == 8 else None
        fault_ages = [None if s is None else now-s['source_s'] for s in faults]
        encoders = [self.samples.get(('encoder', node, sub))
                    for node, sub in ((0x581, 2), (0x581, 1), (0x582, 1), (0x582, 2))]
        encoder_times = [None if s is None else s['source_s'] for s in encoders]
        reasons = []
        if any(s is None for s in rpm_samples):
            reasons.append('MISSING_RPM')
        if any(s is None for s in steer_samples):
            reasons.append('MISSING_STEERING')
        if any(s is None for s in faults):
            reasons.append('MISSING_DRIVE_FAULT_STATUS')
        if any(a is not None and not 0 <= a <= FRESHNESS_S for a in ages):
            reasons.append('STALE_OR_FUTURE_WHEEL_FEEDBACK')
        if any(a is not None and not 0 <= a <= FRESHNESS_S for a in fault_ages):
            reasons.append('STALE_OR_FUTURE_DRIVE_FAULT_STATUS')
        if skew is not None and skew > MAX_SKEW_S:
            reasons.append('WHEEL_FEEDBACK_SKEW')
        if any(s is not None and s['value'] != 0 for s in faults):
            reasons.append('DRIVE_FAULT')
        if any(s is not None and s['value']['fault'] != 0 for s in steer_samples):
            reasons.append('STEERING_FAULT')
        return dict(valid=not reasons, reason=';'.join(reasons) if reasons else 'OK',
                    raw_rpm_0p1=raw_rpm, wheel_rpm=wheel_rpm, steering_rad=angles,
                    raw_steering_rad=raw_angles, source_times_s=source_times,
                    sample_time_s=min(rpm_times) if all(t is not None for t in rpm_times) else None,
                    source_age_s=ages, max_age_s=max((a for a in ages if a is not None), default=None),
                    skew_s=skew, freshness_s=FRESHNESS_S, max_skew_s=MAX_SKEW_S,
                    encoder_counts=[None if s is None else s['value'] for s in encoders],
                    encoder_source_times_s=encoder_times,
                    encoder_valid=all(t is not None and 0 <= now-t <= FRESHNESS_S for t in encoder_times),
                    fault_codes=dict(front=None if faults[0] is None else faults[0]['value'],
                                     rear=None if faults[1] is None else faults[1]['value'],
                                     steering=[None if s is None else s['value']['fault'] for s in steer_samples]),
                    fault_age_s=fault_ages,
                    accepted_frames=self.accepted_frames, rejected_frames=self.rejected_frames,
                    last_rejection=self.last_rejection)
