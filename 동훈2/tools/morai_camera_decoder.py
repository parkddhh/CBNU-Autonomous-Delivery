#!/usr/bin/env python3
"""Decode MORAI best-effort compressed images for ROS image viewers."""

import time

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


class CameraDecoder(Node):
    def __init__(self):
        super().__init__('morai_camera_decoder')
        self.bridge = CvBridge()
        self.count = 0
        self.decode_ms = 0.0
        self.publish_ms = 0.0
        self.max_processing_ms = 0.0
        self.last_received = None
        self.max_input_gap = 0.0
        self.publisher = self.create_publisher(Image, '/camera/image/raw', 1)
        self.subscription = self.create_subscription(
            CompressedImage, '/camera/image/compressed', self.decode,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE))
        self.get_logger().info('Waiting for /camera/image/compressed (BEST_EFFORT)')

    def decode(self, message):
        started = time.monotonic()
        if self.last_received is not None:
            self.max_input_gap = max(self.max_input_gap, started - self.last_received)
        self.last_received = started
        try:
            pixels = self.bridge.compressed_imgmsg_to_cv2(message, desired_encoding='bgr8')
            output = self.bridge.cv2_to_imgmsg(pixels, encoding='bgr8')
            output.header = message.header
            decoded = time.monotonic()
            self.publisher.publish(output)
            published = time.monotonic()
            self.count += 1
            self.decode_ms += (decoded - started) * 1000
            self.publish_ms += (published - decoded) * 1000
            self.max_processing_ms = max(self.max_processing_ms, (published - started) * 1000)
            if self.count == 1 or self.count % 80 == 0:
                self.get_logger().info(
                    f'Decoded {self.count} frames: {output.width}x{output.height}, '
                    f'frame_id={output.header.frame_id}; '
                    f'decode avg: {self.decode_ms / self.count:.1f} ms; '
                    f'publish avg: {self.publish_ms / self.count:.1f} ms; '
                    f'processing max: {self.max_processing_ms:.1f} ms; '
                    f'input gap max: {self.max_input_gap:.3f} s')
        except Exception as error:
            self.get_logger().error(f'Image decode failed: {error}')


def main():
    rclpy.init()
    node = CameraDecoder()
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
