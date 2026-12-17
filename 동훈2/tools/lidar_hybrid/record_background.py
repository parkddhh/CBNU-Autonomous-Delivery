"""Read-only HDL32 survey recorder. Drive the empty MORAI course separately."""
import argparse
from collections import deque
import json
from pathlib import Path
import signal

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

from lidar_hybrid.background_map import VIEW_STEP_M
from lidar_hybrid.scan import scan_points, stamp_ns
from lidar_link.adapter import Adapter
from lidar_link.tracking import interpolate


class SurveyRecorder(Node):
    pose = Adapter.pose

    def __init__(self, directory, index):
        super().__init__('porter_background_survey')
        self.directory = directory
        self.index = index
        self.poses = deque(maxlen=80)
        self.pending = None
        self.last_position = None
        self.last_stamp = 0
        self.count = 0
        self.create_subscription(TFMessage, '/tf', self.pose, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/lidar/points', self.cloud, qos_profile_sensor_data)

    def cloud(self, message):
        try:
            cloud = scan_points(message)
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.)
            return
        self.pending = stamp_ns(message.header.stamp), cloud
        self.flush()

    def flush(self):
        if self.pending is None or not self.poses:
            return
        stamp, cloud = self.pending
        if self.poses[-1][0] < stamp:
            return
        self.pending = None
        if stamp <= self.last_stamp:
            return
        try:
            pose = interpolate(self.poses, stamp) @ self.mount
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.)
            return
        position = pose[:3, 3]
        if self.last_position is not None and np.linalg.norm(position - self.last_position) < VIEW_STEP_M:
            return
        cloud.tofile(self.directory / 'clouds' / f'{stamp}.bin')
        self.index.write(json.dumps({'stamp': stamp, 'pose': pose.tolist()}) + '\n')
        self.index.flush()
        self.count += 1
        self.last_position, self.last_stamp = position.copy(), stamp
        if self.count == 1 or self.count % 50 == 0:
            self.get_logger().info(f'Stored {self.count} aligned scans in {self.directory}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    args.directory.mkdir(parents=True, exist_ok=False)
    (args.directory / 'clouds').mkdir()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def request_stop(_sig, _frame):
        global stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)
    with (args.directory / 'poses.jsonl').open('x') as index:
        recorder = SurveyRecorder(args.directory, index)
        try:
            # Finish an in-flight ROS message before shutting down its context.
            while rclpy.ok() and not stopping:
                rclpy.spin_once(recorder, timeout_sec=.2)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            print(f'Stored {recorder.count} aligned scans in {args.directory}', flush=True)
            recorder.destroy_node()
            rclpy.try_shutdown()
