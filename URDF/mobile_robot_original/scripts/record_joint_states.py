#!/usr/bin/env python3
"""Optional ROS 2 read-only subscriber; writes JointState messages to JSONL.

Run in an environment with rclpy and sensor_msgs. This script creates no publisher,
service client, controller, CAN/serial connection, or hardware bringup node.
"""
import argparse
import json
import time

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output')
    ap.add_argument('--topic',action='append',default=None,help='sensor_msgs/JointState topic; repeatable')
    args=ap.parse_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    rclpy.init();node=Node('mobile_robot_pose_recorder_read_only')
    out=open(args.output,'x',encoding='utf-8')
    def received(msg,topic):
        if len(msg.name)!=len(msg.position):
            node.get_logger().warning('Skipping JointState without matching name/position lengths');return
        row=dict(timestamp=time.time(),ros_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
            topic=topic,name=list(msg.name),position=list(msg.position))
        out.write(json.dumps(row,allow_nan=False)+'\n');out.flush()
    subscriptions=[]
    for topic in args.topic or ['/joint_states']:
        subscriptions.append(node.create_subscription(JointState,topic,lambda msg,t=topic:received(msg,t),qos_profile_sensor_data))
    node.get_logger().info('Read-only recording started; Ctrl+C to finish.')
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:out.close();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
