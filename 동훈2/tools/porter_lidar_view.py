"""Route MORAI's mislabeled HDL32 frame to an isolated RViz TF tree."""
import argparse
from collections import deque
import math
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos_event import SubscriptionEventCallbacks
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker

from morai_sensor_frames import stamp_seconds, transform_matrix


def ego_marker_height(x, y, z, *paths):
    highest = z
    for path in paths:
        if path is None:
            continue
        tree, points = path
        # Include both the truck footprint and the width of the path line.
        nearby = tree.query_ball_point((x, y), 3.8)
        if nearby:
            highest = max(highest, float(points[nearby, 2].max()))
    return highest + .75


class LidarView(Node):
    def __init__(self, scene_only=False):
        super().__init__('porter_lidar_view')
        self.scene_only = scene_only
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.frames = self.create_publisher(TFMessage, '/porter2/lidar/tf', 10)
        self.create_subscription(TFMessage, '/tf', self.pose, 10)
        if scene_only:
            self.mgeo_heights = None
            self.path_heights = None
            self.create_subscription(Path, '/global_path', self.update_path_heights, 1)
            self.ego = self.create_publisher(Marker, '/porter2/lidar_view/ego', 1)
            self.create_subscription(EgoVehicleStatus, '/ego_vehicle_status', self.show_ego, qos)
            self.show_mgeo_map()
            return

        self.points = self.create_publisher(PointCloud2, '/porter2/lidar/points', qos)
        self.poses = deque(maxlen=100)
        self.pending = None
        self.start = monotonic()
        self.received = self.sent = 0
        self.arrivals = deque(maxlen=512)
        self.lost = 0
        self.create_subscription(PointCloud2, '/lidar/points', self.cloud, qos,
            event_callbacks=SubscriptionEventCallbacks(message_lost=self.on_loss))
        self.create_timer(10., self.report)

    def show_mgeo_map(self):
        from lidar_hybrid.crossing_route import MAP
        from lidar_hybrid.scene_markers import road_samples
        from mgeo_routing import load_links

        try:
            roads = [road['points'] for road in load_links(MAP) if not road.get('lazy_init')]
        except (OSError, ValueError, KeyError) as error:
            self.get_logger().warning(f'Could not display MGeo roads. {error}')
            return
        lines = Marker()
        lines.header.frame_id = 'map'
        lines.header.stamp = self.get_clock().now().to_msg()
        lines.ns = 'mgeo_roads'
        lines.type = Marker.LINE_LIST
        lines.pose.orientation.w = 1.
        lines.scale.x = 1.05
        lines.color.r, lines.color.g, lines.color.b, lines.color.a = .43, .58, .69, 1.
        lines.points = [Point(x=float(x), y=float(y), z=float(z)-.10)
                        for road in roads for edge in zip(road, road[1:]) for x, y, z in edge]
        self.mgeo_heights = road_samples(roads)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mgeo_map = self.create_publisher(Marker, '/porter2/lidar_view/mgeo_map', qos)
        self.mgeo_map.publish(lines)

    def update_path_heights(self, path):
        from lidar_hybrid.scene_markers import road_samples

        points = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in path.poses]
        self.path_heights = road_samples((points,)) if path.header.frame_id == 'map' else None

    def show_ego(self, ego):
        position = ego.position
        if not all(map(math.isfinite, (position.x, position.y, position.z, ego.heading))):
            return
        box = Marker()
        box.header.frame_id = 'map'
        box.header.stamp = self.get_clock().now().to_msg()
        box.ns = 'ego'
        box.type = Marker.CUBE
        box.pose.position.x, box.pose.position.y = position.x, position.y
        box.pose.position.z = ego_marker_height(position.x, position.y, position.z,
                                                self.mgeo_heights, self.path_heights)
        heading = math.radians(ego.heading)
        box.pose.orientation.z = math.sin(heading / 2)
        box.pose.orientation.w = math.cos(heading / 2)
        box.scale.x, box.scale.y, box.scale.z = 5.23, 1.9, 1.2
        box.color.r, box.color.g, box.color.b, box.color.a = .15, .9, .45, 1.
        box.lifetime.nanosec = 500000000
        self.ego.publish(box)

    def on_loss(self, event):
        self.lost += event.total_count_change

    def report(self):
        elapsed = monotonic() - self.start
        detail = ''
        if self.received and len(self.arrivals) >= 2:
            ms = np.diff(self.arrivals) * 1000
            detail = (f', input ms min/mean/p95/max {ms.min():.1f}/{ms.mean():.1f}/'
                      f'{np.percentile(ms, 95):.1f}/{ms.max():.1f}, {self.payload} B')
        self.get_logger().info(
            f'HDL32 input {self.received/elapsed:.2f} Hz, relay {self.sent/elapsed:.2f} Hz, '
            f'DDS lost {self.lost}{detail}')
        if self.arrivals:
            self.arrivals = deque([self.arrivals[-1]], maxlen=512)
        self.lost = 0
        self.start = monotonic()
        self.received = self.sent = 0

    def pose(self, msg):
        pairs = {(t.header.frame_id.strip('/'), t.child_frame_id.strip('/')): t
                 for t in msg.transforms}
        base = pairs.get(('map', 'base_link'))
        if base is None:
            return
        mount = pairs.get(('base_link', 'map'))
        try:
            if mount is None or mount.header.stamp != base.header.stamp:
                raise ValueError('Missing synchronous HDL32 mount TF')
            offset = transform_matrix(mount.transform)
            if (np.linalg.norm(offset[:3, 3] - [2.39, 0., 1.62]) > .02 or
                    not np.allclose(offset[:3, :3], np.eye(3), atol=.001)):
                raise ValueError('Unexpected HDL32 mount TF')
            world = transform_matrix(base.transform)
        except ValueError as exc:
            if not self.scene_only:
                self.poses.clear()
            self.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return
        sensor = world @ offset
        if self.scene_only:
            self.publish_frame(base.header.stamp, sensor, base.transform.rotation)
            return
        ts = stamp_seconds(base.header.stamp)
        if self.poses and ts < self.poses[-1][0]:
            self.poses.clear()
        self.poses.append((ts, sensor, base.transform.rotation))
        self.flush()

    def cloud(self, msg):
        self.arrivals.append(monotonic())
        self.payload = len(msg.data)
        self.received += 1
        if msg.header.frame_id != '/map':
            self.get_logger().warning('Unexpected LiDAR frame', throttle_duration_sec=5.)
            return
        self.pending = msg
        self.flush()

    def flush(self):
        if self.pending is None or not self.poses:
            return
        msg = self.pending
        ts = stamp_seconds(msg.header.stamp)
        if self.poses[-1][0] < ts:
            return
        self.pending = None
        stamp, matrix, rotation = min(self.poses, key=lambda p: abs(p[0] - ts))
        if abs(stamp - ts) > .06:
            return
        self.publish_frame(msg.header.stamp, matrix, rotation)
        msg.header.frame_id = 'porter_hdl32'
        self.points.publish(msg)
        self.sent += 1

    def publish_frame(self, stamp, matrix, rotation):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'porter_hdl32'
        pos = tf.transform.translation
        pos.x, pos.y, pos.z = map(float, matrix[:3, 3])
        tf.transform.rotation = rotation
        self.frames.publish(TFMessage(transforms=[tf]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene-only', action='store_true', help='Publish scene TF and ego marker only')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = LidarView(scene_only=args.scene_only)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
