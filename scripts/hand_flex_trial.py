#!/usr/bin/env python3
"""Attended O6 four-finger flex/return twice; default is an offline plan.

No arm writes, CAN configuration, speed/torque settings, homing or disable.
Stopping freezes fresh measured finger positions; this is not hardware disable.
"""
import argparse
from dataclasses import dataclass
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import struct
import time

import arm_microtrial as common

HANDS = {'can0': 0x28, 'can1': 0x27}
CODES = (0x01, 0x33, 0x35)
POLL_CODES = (0x01, 0x33, 0x01, 0x35)
ARM_STATE = Path(f'/run/user/{os.getuid()}/svtrobo-arm-hold.json')
MAX_DELTA, RATE, PERIOD, DURATION = 32, 6., .05, 28.
BUS_SEND_GAP, POLL_TIMEOUT = .008, .020


@dataclass(frozen=True)
class HandMotionLimits:
    """Per-instance position bounds; timing, range and health guards stay fixed.

    The attended social controller may request up to three codes per 50 ms and
    six codes ahead of measured feedback. These are bounds, not a speed setting.
    Standalone trials keep the original one-code/two-code defaults.
    """
    max_step: int = 1
    max_lead: int = 2

    def __post_init__(self):
        common.require(type(self.max_step) is int and 1 <= self.max_step <= 3,
                       'Hand position step must be an integer from one to three codes')
        common.require(type(self.max_lead) is int and self.max_step <= self.max_lead <= 6,
                       'Hand measured lead must cover the step and be at most six codes')


DEFAULT_MOTION_LIMITS = HandMotionLimits()


def arm_ready(record, now_ns=None):
    now_ns = time.time_ns() if now_ns is None else now_ns
    expected = {f'{b}:{m}' for b in HANDS for m in range(1, 8)}
    common.require(record.get('online') is True and record.get('phase') == 'hold_after_gesture',
                   'Arm controller must be holding after its gesture')
    common.require(0 <= now_ns-record.get('host_timestamp_ns', 0) <= 500_000_000,
                   'Arm live state stale')
    states = record.get('states', {})
    common.require(set(states) == expected and all(s.get('status_nibble') == 1 for s in states.values()),
                   'All fourteen arms must remain enabled')


def offset(t):
    if t >= DURATION:
        return 0
    phase = max(t, 0.) % 14.
    if phase <= 6.:
        return min(MAX_DELTA, int(RATE*phase))
    if phase <= 8.:
        return MAX_DELTA
    return max(0, MAX_DELTA-int(RATE*(phase-8.)))


def planned(t, origin):
    return list(origin[:2])+[v-offset(t) for v in origin[2:]]


def limited_target(desired, previous, actual, motion_limits=DEFAULT_MOTION_LIMITS):
    """Bound the next position using the selected immutable instance policy."""
    common.require(isinstance(motion_limits, HandMotionLimits), 'Invalid hand motion limits')
    step, lead = motion_limits.max_step, motion_limits.max_lead
    return [max(max(p-step, a-lead), min(min(p+step, a+lead), d))
            for d, p, a in zip(desired, previous, actual)]


def record_range(ranges, bus, values):
    item = ranges.setdefault(bus, {'min': list(values), 'max': list(values)})
    item['min'] = [min(a, b) for a, b in zip(item['min'], values)]
    item['max'] = [max(a, b) for a, b in zip(item['max'], values)]


class HandWire:
    def __init__(self, *, motion_limits=DEFAULT_MOTION_LIMITS):
        common.require(isinstance(motion_limits, HandMotionLimits), 'Invalid hand motion limits')
        self._motion_limits = motion_limits
        self.sockets, self.samples, self.origins, self.previous, self.last_write = {}, {}, {}, {}, {}
        self.poll_index = 0
        self.last_tx = {}
        try:
            for bus in HANDS:
                path = Path('/sys/class/net', bus)
                common.require(path.resolve().parent.parent.name == '1-4.4.1:1.0'
                               and int((path/'dev_id').read_text(), 0) == int(bus[-1]),
                               f'Arm/hand CAN identity mismatch: {bus}')
                s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.sockets[bus] = s
                s.setsockopt(socket.SOL_SOCKET, 35, 1)
                s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
                s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                             struct.pack('=II', HANDS[bus], 0xc00007ff))
                s.bind((bus,))
                s.setblocking(False)
        except BaseException:
            self.close()
            raise

    @property
    def motion_limits(self):
        # Legacy offline fake transports that bypass __init__ retain defaults.
        return getattr(self, '_motion_limits', DEFAULT_MOTION_LIMITS)

    def close(self):
        for s in self.sockets.values():
            s.close()
        self.sockets.clear()

    def query(self, bus, code):
        self.send(bus, bytes((code,)))

    def health(self, bus, now=None):
        now = time.monotonic() if now is None else now
        for code in CODES:
            sample = self.samples.get((bus, code))
            common.require(sample is not None and len(sample[0]) == 6,
                           f'Missing hand field {bus}/{code:x}')
            common.require(0 <= now-sample[1] <= (.2 if code == 1 else .5),
                           f'Stale hand field {bus}/{code:x}')
        common.require(not any(self.samples[(bus, 0x35)][0]), f'Hand fault: {bus}')
        common.require(max(self.samples[(bus, 0x33)][0]) < 45, f'Hand temperature: {bus}')
        return list(self.samples[(bus, 1)][0])

    def send(self, bus, payload):
        common.require(bus in HANDS and bus in self.sockets, 'Unknown hand bus')
        common.require((len(payload) == 1 and payload[0] in CODES)
                       or (len(payload) == 7 and payload[0] == 1),
                       'Only O6 reads and six-byte positions allowed')
        delay = self.last_tx.get(bus, -math.inf)+BUS_SEND_GAP-time.monotonic()
        if delay > 0:
            time.sleep(delay)
        if len(payload) == 7:
            common.require(bus in self.origins and bus in self.previous, 'Missing measured hand origin')
            actual = self.health(bus)
            target, origin, previous = list(payload[1:]), self.origins[bus], self.previous[bus]
            common.require(target[:2] == origin[:2], 'Thumb targets must stay fixed')
            common.require(all(origin[i]-MAX_DELTA <= target[i] <= origin[i] for i in range(2, 6)),
                           'Finger target outside measured envelope')
            common.require(all(abs(v-p) <= self.motion_limits.max_step for v, p in zip(target, previous)),
                           'Position step exceeds configured code limit')
            common.require(all(abs(v-a) <= self.motion_limits.max_lead for v, a in zip(target, actual)),
                           'Target ahead of measured fingers')
            now = time.monotonic()
            common.require(now-self.last_write.get(bus, -math.inf) >= PERIOD-1e-6,
                           'Position updates faster than 50 ms')
        frame = struct.pack('=IB3x8s', HANDS[bus], len(payload), payload)
        common.require(self.sockets[bus].send(frame) == 16, 'Short hand CAN write')
        self.last_tx[bus] = time.monotonic()
        if len(payload) == 7:
            self.previous[bus], self.last_write[bus] = target, self.last_tx[bus]

    def ingest(self, bus, frame, ancillary, flags):
        if flags & socket.MSG_DONTROUTE:
            if len(frame) == 16:
                cid, length = struct.unpack_from('=IB', frame)
                common.require(not (cid == HANDS[bus] and length == 7 and frame[8] == 1),
                               f'Competing local O6 position writer: {bus}')
            return  # A local command echo is not measured hardware feedback.
        common.require(not flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC), 'Truncated hand frame')
        if len(frame) != 16:
            return
        cid, length = struct.unpack_from('=IB', frame)
        data = frame[8:8+length]
        if cid != HANDS[bus] or length != 7 or data[0] not in CODES:
            return
        stamps = [struct.unpack('ll', v[:16]) for level, kind, v in ancillary
                  if level == socket.SOL_SOCKET and kind == 35]
        common.require(len(stamps) == 1, 'Missing kernel hand timestamp')
        sec, ns = stamps[0]
        age = (time.time_ns()-(sec*1_000_000_000+ns))/1e9
        common.require(age >= -.001, 'Hand receive clock discontinuity')
        self.samples[(bus, data[0])] = (list(data[1:]), time.monotonic()-max(age, 0.))

    def poll(self):
        # This firmware dropped replies to back-to-back 01/33/35 requests.
        # One request per hand per loop keeps position at ~10 Hz, health at ~5 Hz.
        code = POLL_CODES[self.poll_index % len(POLL_CODES)]
        self.poll_index += 1
        requested = {}
        for bus in HANDS:
            self.query(bus, code)
            requested[bus] = self.last_tx[bus]
        deadline, retried = time.monotonic()+POLL_TIMEOUT, set()
        while True:
            # Read each socket, including the hand that was not ready when the
            # first reply arrived. A cached reply cannot satisfy this request.
            for bus, s in self.sockets.items():
                for _ in range(64):
                    try:
                        frame, anc, flags, _ = s.recvmsg(16, 128)
                    except BlockingIOError:
                        break
                    self.ingest(bus, frame, anc, flags)
            pending = {b for b in HANDS if self.samples.get((b, code), (None, -math.inf))[1] < requested[b]}
            now = time.monotonic()
            if not pending or now >= deadline:
                return pending
            for bus in pending-retried:
                if now-self.last_tx[bus] >= BUS_SEND_GAP:
                    self.query(bus, code)
                    retried.add(bus)
            now = time.monotonic()
            next_retry = min((self.last_tx[b]+BUS_SEND_GAP for b in pending-retried), default=deadline)
            timeout = max(0., min(deadline, next_retry)-now)
            select.select([self.sockets[b] for b in pending], [], [], timeout)

    def freeze(self):
        """Bounded steps toward fresh measured fingers, never a home/open command."""
        result = {'hardware_disabled': False, 'confirmed': False}
        try:
            for _ in range(8):
                self.poll()
                now = time.monotonic()
                if any(now-self.last_write.get(b, -math.inf) < PERIOD for b in self.origins):
                    time.sleep(PERIOD)
                    continue
                exact = True
                sent = {}
                for bus, origin in self.origins.items():
                    actual = self.health(bus)
                    common.require(all(origin[i]-MAX_DELTA <= actual[i] <= origin[i] for i in range(2, 6)),
                                   f'Cannot freeze out-of-envelope measurement: {bus}')
                    goal = origin[:2]+actual[2:]
                    target = limited_target(goal, self.previous[bus], actual, self.motion_limits)
                    target[:2] = origin[:2]
                    exact = exact and target[2:] == actual[2:]
                    self.send(bus, bytes([1]+target))
                    sent[bus] = self.last_write[bus]
                time.sleep(PERIOD)
                self.poll()
                if exact and len(sent) == 2 and all(
                        self.samples[(b, 1)][1] >= sent[b] and
                        max(abs(a-t) for a, t in zip(self.health(b)[2:], self.previous[b][2:])) <= 1
                        for b in sent):
                    result.update(confirmed=True, targets=dict(self.previous),
                                  measured={b: self.health(b) for b in sent})
                    return result
            result['error'] = 'Fresh measured position freeze not confirmed'
        except BaseException as e:
            result['error'] = str(e)
        return result


def execute(folder):
    folder.mkdir(parents=True, exist_ok=False)
    lock = open('/tmp/svtrobo-hand-flex.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    result = {'completed': False, 'stop_reason': None, 'hardware_disabled': False,
              'actual_raw_range': {}, 'commanded_raw_range': {}, 'motion_observed': False}
    wire = joystick = None
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    handlers = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        arm_ready(json.loads(ARM_STATE.read_text()))
        joystick = common.StopInput()
        wire = HandWire()
        end = time.monotonic()+1.
        while time.monotonic() < end:
            joystick.poll()
            common.require(not stopped, 'Operator stop')
            arm_ready(json.loads(ARM_STATE.read_text()))
            wire.poll()
            if all((b, c) in wire.samples for b in HANDS for c in CODES):
                break
            time.sleep(PERIOD)
        for bus in HANDS:
            actual = wire.health(bus)
            common.require(all(MAX_DELTA <= v <= 255 for v in actual[2:]), 'Insufficient measured finger range')
            wire.origins[bus], wire.previous[bus] = list(actual), list(actual)
            record_range(result['actual_raw_range'], bus, actual)
            record_range(result['commanded_raw_range'], bus, actual)
        result['origins_raw'] = dict(wire.origins)
        (folder/'before.json').write_text(json.dumps(result, indent=2)+'\n')
        start = last = time.monotonic()
        checkpoints = {7.: MAX_DELTA, 13.95: 0, 21.: MAX_DELTA, 27.95: 0}
        with (folder/'samples.jsonl').open('w', buffering=1) as log:
            while True:
                now = time.monotonic()
                common.require(now-last < .20, 'Hand loop scheduling gap')
                last = now
                common.require(not stopped and not (folder/'STOP').exists(), 'Operator stop')
                joystick.poll()
                arm_ready(json.loads(ARM_STATE.read_text()))
                wire.poll()
                # Poll duration varies. Enforce spacing from the actual last send,
                # rather than relying only on the loop's nominal sleep interval.
                delay = max(wire.last_write.values(), default=-math.inf)+PERIOD-time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                elapsed = time.monotonic()-start
                actuals = {b: wire.health(b) for b in HANDS}
                for bus, actual in actuals.items():
                    record_range(result['actual_raw_range'], bus, actual)
                for bus in HANDS:
                    desired = planned(elapsed, wire.origins[bus])
                    actual = actuals[bus]
                    common.require(all(abs(a-o) <= 2 for a, o in zip(actual[:2], wire.origins[bus][:2])),
                                   f'Uncommanded thumb drift: {bus}')
                    common.require(max(abs(d-a) for d, a in zip(desired, actual)) <= 4,
                                   f'Fingers not following limited trajectory: {bus}')
                    target = limited_target(desired, wire.previous[bus], actual)
                    target[:2] = wire.origins[bus][:2]
                    wire.send(bus, bytes([1]+target))
                    record_range(result['commanded_raw_range'], bus, target)
                for stamp in list(checkpoints):
                    if elapsed >= stamp:
                        amount = checkpoints.pop(stamp)
                        common.require(all(max(abs(actuals[b][i]-(wire.origins[b][i]-amount))
                                               for i in range(2, 6)) <= 2 for b in HANDS),
                                       f'Hand endpoint not reached at {stamp}s')
                log.write(json.dumps({'elapsed_s': elapsed, 'actual_raw': actuals,
                                      'targets_raw': wire.previous}, allow_nan=False)+'\n')
                if elapsed >= DURATION:
                    result['completed'] = True
                    break
                time.sleep(max(PERIOD-(time.monotonic()-now), 0.)+.001)
    except BaseException as e:
        result['stop_reason'] = str(e)
    finally:
        if wire:
            if wire.origins:
                result['freeze'] = wire.freeze()
            wire.close()
        result['motion_observed'] = len(result['actual_raw_range']) == 2 and all(
            item['max'][i]-item['min'][i] >= 4
            for item in result['actual_raw_range'].values() for i in range(2, 6))
        if joystick:
            joystick.close()
        for s, handler in handlers.items():
            signal.signal(s, handler)
        lock.close()
        (folder/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result['completed'] and result['motion_observed'] and result.get('freeze', {}).get('confirmed') else 2


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--output', type=Path)
    args = p.parse_args()
    if args.execute:
        common.require(args.output is not None, 'Execution requires a new output directory')
        return execute(args.output)
    print(json.dumps({'offline': True, 'hands': HANDS, 'fixed_channels': [0, 1],
                      'moving_channels': [2, 3, 4, 5], 'maximum_relative_codes': MAX_DELTA,
                      'codes_per_second': RATE, 'cycles': 2, 'duration_s': DURATION,
                      'maximum_target_lead_codes': 2, 'stop': 'fresh measured finger freeze, not disable'}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
