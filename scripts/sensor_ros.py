"""Optional ROS output for read-only perception collectors; no subscriptions."""
import json


class SensorPublisher:
    def __init__(self, kind, camera=False):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        self.rclpy, self.String = rclpy, String
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('svt_' + kind + '_telemetry')
        self.status = self.node.create_publisher(String, '/svtrobo/telemetry/' + kind + '_status', 10)
        self.images = {}
        if camera:
            from sensor_msgs.msg import CompressedImage
            self.CompressedImage = CompressedImage
            for side in ('left', 'right'):
                self.images[side] = self.node.create_publisher(
                    CompressedImage, '/svtrobo/telemetry/zed/' + side + '/image_raw/compressed',
                    qos_profile_sensor_data)

    def publish(self, record, images=None):
        self.status.publish(self.String(data=json.dumps(record, allow_nan=False)))
        for side, jpeg in (images or {}).items():
            msg = self.CompressedImage()
            stamp = record['host_timestamp_ns']
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            msg.header.frame_id = 'zed_' + side + '_optical_frame'
            msg.format = 'bgr8; jpeg compressed bgr8'
            msg.data = jpeg
            self.images[side].publish(msg)

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()
