#!/usr/bin/env python3
"""Display quadratic lane curves; does not issue vehicle commands."""
import time
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3Stamped


from curve_lane_detector import LaneTracker, detect_lanes


class LaneView(Node):
    def __init__(self):
        super().__init__('morai_lane_view')
        self.bridge = CvBridge()
        self.count = 0
        self.tracker = LaneTracker()
        self.valid_count = 0
        self.processing_ms = 0.0
        self.last_frame_received = None
        self.max_frame_gap = 0.0
        self.output = self.create_publisher(Image, '/camera/lane/overlay', 5)
        self.mask = self.create_publisher(Image, '/camera/lane/mask', 5)
        # x: offset pixels (+right), y: offset / half image width,
        # z: detected lane width pixels; all NaN when either boundary is missing.
        self.center_error = self.create_publisher(
            Vector3Stamped, '/camera/lane/center_error', 5)
        self.subscription = self.create_subscription(
            Image, '/camera/image/raw', self.process,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self.get_logger().info(
            'Waiting for /camera/image/raw (RELIABLE, depth=1); output: /camera/lane/overlay')

    def process(self, message):
        started = time.monotonic()
        if self.last_frame_received is not None:
            self.max_frame_gap = max(self.max_frame_gap, started - self.last_frame_received)
        self.last_frame_received = started
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            overlay, mask, found, measurement = detect_lanes(
                frame, with_measurement=True, tracker=self.tracker)
            if len(found) == 2:
                self.valid_count += 1
            error_message = Vector3Stamped()
            error_message.header = message.header
            error_message.vector.x, error_message.vector.y, error_message.vector.z = measurement
            self.center_error.publish(error_message)
            for publisher, pixels, encoding in (
                    (self.output, overlay, 'bgr8'), (self.mask, mask, 'mono8')):
                output = self.bridge.cv2_to_imgmsg(pixels, encoding=encoding)
                output.header = message.header
                publisher.publish(output)
            self.count += 1
            self.processing_ms += (time.monotonic() - started) * 1000
            if self.count == 1 or self.count % 80 == 0:
                self.get_logger().info(
                    f'Processed {self.count} frames; candidates: {found}; '
                    f'two-boundary detection: {self.valid_count / self.count:.0%}; '
                    f'processing avg: {self.processing_ms / self.count:.1f} ms; '
                    f'max input gap: {self.max_frame_gap:.3f} s')
        except Exception as error:
            self.tracker.previous = None
            invalid = Vector3Stamped()
            invalid.header = message.header
            invalid.vector.x = invalid.vector.y = invalid.vector.z = float('nan')
            self.center_error.publish(invalid)
            self.get_logger().error(f'Lane processing failed: {error}')


def main():
    rclpy.init()
    node = LaneView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
