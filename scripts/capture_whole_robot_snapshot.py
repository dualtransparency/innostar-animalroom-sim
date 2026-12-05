#!/usr/bin/env python3
"""Subscribe to existing feedback and save one snapshot; never publish commands."""
import argparse
import json
import math
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=3.)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 0 < args.duration <= 30:
        parser.error('--duration must be in (0, 30] seconds')
    import rclpy
    from std_msgs.msg import Float64, Float64MultiArray
    rclpy.init(args=[])
    node = rclpy.create_node('whole_robot_mapping_read_only_snapshot')
    records, subscriptions = {}, []

    def receive(topic, message):
        value = message.data
        records[topic] = {'data': value.tolist() if hasattr(value, 'tolist') else value,
                          'received_monotonic_ns': time.monotonic_ns(),
                          'hardware_timestamp_available': False}

    try:
        for topic, kind in [('/all_steering_angles', Float64MultiArray),
                            ('/all_wheel_rpm', Float64MultiArray),
                            ('/all_wheel_position', Float64MultiArray),
                            ('/all_hub_status', Float64MultiArray),
                            ('/aimotor/position_state', Float64)]:
            subscriptions.append(node.create_subscription(kind, topic,
                                 lambda message, topic=topic: receive(topic, message), 10))
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        upper = json.loads(Path('/run/svtrobo-telemetry/upper_body.json').read_text())
        snapshot = {'kind': 'whole_robot_recorded_snapshot',
                    'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                    'captured_monotonic_ns': time.monotonic_ns(),
                    'captured_host_timestamp_ns': time.time_ns(),
                    'upper_body': upper, 'ros_topics': records,
                    'hardware_commands_sent': False,
                    'note': 'ROS receipt time is not hardware sample time; cached chassis feedback may be repeated.'}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
        print(f'Saved recorded snapshot: {args.output}; received {len(records)}/5 chassis topics. '
              'Validity and calibration are checked separately by the mapping preview.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
