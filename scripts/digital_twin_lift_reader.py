#!/usr/bin/env python3
"""Subscribe to lift position turns and write raw, explicitly uncalibrated data.

Only a ROS subscription is created. No publishers, devices, CAN/serial commands
or service operations exist. /aimotor/position_state is std_msgs/Float64:
absolute encoder counts / 131072 rounded by the driver to 0.01 motor turns.
There is no source timestamp in that message, so recent ROS receipt is NOT an
independent proof of hardware freshness or a calibrated physical height.
"""
import argparse
from contextlib import ExitStack
import fcntl
import math
from pathlib import Path
import signal
import time
import uuid

from telemetry_common import BOOT_ID, write_json

TOPIC = '/aimotor/position_state'
DEFAULT_OUTPUT = Path('/run/svtrobo-telemetry/lift.json')
STOPPED = False


def stop(*_):
    global STOPPED
    STOPPED = True


def finite(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def timestamp(value):
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


class LiftState:
    """Keep original receipt timestamps; repeated snapshots cannot renew them."""
    def __init__(self, boot_id, session_id, freshness_s=.5):
        if (not isinstance(boot_id, str) or not boot_id or not isinstance(session_id, str)
                or not session_id or not finite(freshness_s) or not .05 <= freshness_s <= 5.):
            raise ValueError('Invalid lift bridge identity/freshness')
        self.boot_id, self.session_id, self.freshness_s = boot_id, session_id, freshness_s
        self.sequence, self.received_ns, self.received_wall_ns = 0, None, None
        self.value, self.error = None, 'waiting_for_ros_message'

    def ingest(self, value, received_ns, wall_ns):
        self.sequence += 1
        if (not timestamp(received_ns) or not timestamp(wall_ns)
                or self.received_ns is not None and received_ns <= self.received_ns):
            self.value, self.error = None, 'invalid_or_reversed_ros_receive_time'
            return False
        self.received_ns, self.received_wall_ns = received_ns, wall_ns
        if not finite(value):
            self.value, self.error = None, 'nonfinite_or_nonnumeric_ros_value'
            return False
        self.value, self.error = float(value), None
        return True

    def snapshot(self, now_ns, *, online=True):
        if not timestamp(now_ns):
            raise ValueError('Invalid publication timestamp')
        age = None if self.received_ns is None else (now_ns-self.received_ns)/1e9
        fresh = age is not None and 0 <= age <= self.freshness_s
        if not online:
            reason = 'lift_reader_stopped'
        elif self.error:
            reason = self.error
        elif not fresh:
            reason = 'stale_or_future_ros_message'
        else:
            reason = 'ros_receive_only_height_uncalibrated'
        valid = bool(online and self.error is None and fresh)
        return dict(schema_version=1, kind='lift', read_only=True, online=bool(online),
            boot_id=self.boot_id, session_id=self.session_id, sequence=self.sequence,
            # Top-level source time remains the actual ROS callback receipt time.
            monotonic_ns=self.received_ns, published_monotonic_ns=now_ns,
            host_timestamp_ns=self.received_wall_ns, received_monotonic_ns=self.received_ns,
            timestamp_source='ros_host_receive', source_topic=TOPIC,
            source_message_type='std_msgs/msg/Float64', valid=valid, reason=reason,
            ros_receive_fresh=fresh, ros_receive_age_s=age, freshness_s=self.freshness_s,
            raw_motor_turns=self.value, raw_unit='motor_turns', source_rounding_turns=.01,
            source_counts_per_motor_turn=131072, height_m=None, metres_per_motor_turn=None,
            height_calibrated=False, hardware_timestamp_known=False,
            hardware_freshness_verified=False, hardware_timestamp_ns=None,
            source_driver_behavior='Source position_timer_callback publishes only after a successful fresh register read; message has no source timestamp or sequence.',
            use_limit='Raw monitoring only; no calibrated lift height or motion authorization.')


class RosLiftInput:
    def __init__(self, state, clock_ns=time.monotonic_ns, wall_ns=time.time_ns):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Float64
        self.ros, self.node, self._closed = rclpy, None, False
        self.state, self.clock_ns, self.wall_ns = state, clock_ns, wall_ns
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.node = rclpy.create_node('svtrobo_digital_twin_lift_reader')
            self.subscription = self.node.create_subscription(Float64, TOPIC, self.on_message, 10)
        except BaseException:
            self.close()
            raise

    def on_message(self, message):
        self.state.ingest(message.data, self.clock_ns(), self.wall_ns())

    def poll(self):
        self.ros.spin_once(self.node, timeout_sec=.05)

    def is_running(self):
        return self.ros.ok()

    def close(self):
        if self._closed:
            return
        node, self.node = self.node, None
        try:
            if node is not None:
                node.destroy_node()
        finally:
            self.ros.try_shutdown()
            self._closed = True


def run_reader(output, duration_s=30., freshness_s=.5, *, ros_factory=RosLiftInput,
               writer=write_json, clock_ns=time.monotonic_ns, stop_requested=lambda: STOPPED,
               boot_id=BOOT_ID, session_id=None):
    if not finite(duration_s) or not 0 <= duration_s <= 86400:
        raise ValueError('duration_s must be 0 (continuous) or <=86400 seconds')
    output = Path(output)
    if output.suffix != '.json' or output.is_symlink():
        raise ValueError('Output must be a nonsymlink .json file')
    state = LiftState(boot_id, session_id or str(uuid.uuid4()), freshness_s)
    output.parent.mkdir(parents=True, exist_ok=True)
    started = clock_ns()
    with ExitStack() as stack:
        lock = stack.enter_context(output.with_suffix('.lock').open('a'))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Another lift bridge owns this output') from exc
        try:
            reader = ros_factory(state)
            stack.callback(reader.close)
            writer(output, state.snapshot(clock_ns()))
            while not stop_requested() and reader.is_running():
                if duration_s and (clock_ns()-started)/1e9 >= duration_s:
                    break
                reader.poll()
                writer(output, state.snapshot(clock_ns()))
        finally:
            # Even final-file failure leaves ROS cleanup and the lock to ExitStack.
            writer(output, state.snapshot(clock_ns(), online=False))
    return state


def main(argv=None):
    global STOPPED
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--duration-s', type=float, default=30.,
                        help='Default bounded 30s smoke; 0 means run until SIGINT/SIGTERM')
    parser.add_argument('--freshness-s', type=float, default=.5)
    args = parser.parse_args(argv)
    STOPPED = False
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    try:
        run_reader(args.output, args.duration_s, args.freshness_s)
    except (ValueError, RuntimeError, OSError) as exc:
        parser.exit(1, str(exc)+'\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
