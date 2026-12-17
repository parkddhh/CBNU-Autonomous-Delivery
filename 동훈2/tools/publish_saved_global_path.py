#!/usr/bin/env python3
"""Publish saved global_path.json at 10 Hz; automatically reload file changes."""
import argparse
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path as NavPath
from morai_path_message import path_message


class SavedPathPublisher(Node):
    def __init__(self, path, rate):
        super().__init__('saved_global_path_publisher')
        self.path, self.signature, self.message = path, None, None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(NavPath, '/global_path', qos)
        self.timer = self.create_timer(1./rate, self.tick)
        self.tick()

    def tick(self):
        try:
            stat = self.path.stat()
            signature = (stat.st_mtime_ns, stat.st_size)
        except OSError:
            signature = 'missing'
        if signature != self.signature:
            self.signature = signature
            try:
                record = json.loads(self.path.read_bytes())
                if record.get('frame_id') != 'map':
                    raise ValueError('Expected frame_id: map')
                points = record['points'] if record.get('status') == 'ok' else []
                self.message = path_message(points, self.get_clock().now().to_msg())
                self.get_logger().info(f'/global_path: {len(points)} poses from {self.path}')
            except (OSError, ValueError, KeyError, TypeError, IndexError) as error:
                self.message = path_message([], self.get_clock().now().to_msg())
                self.get_logger().warning(f'Empty path: {error}')
        if self.message is not None:
            self.message.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(self.message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--file', type=Path, default=Path(__file__).resolve().parents[1]/'recordings/global_path.json')
    parser.add_argument('--rate', type=float, default=10.)
    args, ros_args = parser.parse_known_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error('--rate must be finite and positive')
    rclpy.init(args=ros_args)
    node = SavedPathPublisher(args.file, args.rate)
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
