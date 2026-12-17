"""MORAI-only experimental LiDAR publisher. It publishes no control commands."""
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos_event import SubscriptionEventCallbacks
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String
from visualization_msgs.msg import MarkerArray

from core import CLASSES, VALID
from lidar_classes.view import FRAME, load_model, markers
from fusion import CLS_MIN_M, detect_named_candidates
from lidar_ground.geometry import CLUSTER_CELL_M, DEFAULT_MAX_OBSTACLE_HEIGHT_M, SENSOR_HEIGHT_ABOVE_ROAD_M
from semantic import select_named
from scan import scan_points, stamp_ns


GRID_COLORS = np.array((0x62DDD7, 0xD6A4FF, 0x97E86F, 0xFE9475, 0x66ADFF, 0xFFD566,
                        0xF485CB, 0x89E6AD, 0xAEA3FF, 0xFFC18E, 0x83D6FF, 0xE1E77B), dtype=np.uint32)
GRID_FIELDS = [PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
               for index, name in enumerate(('x', 'y', 'z', 'rgb'))]


def component_cloud(stamp, components):
    rows = np.empty((0, 4), dtype='<f4')
    if components:
        points, cells, labels, origin = components[0]
        occupied, indices = np.unique(cells, axis=0, return_index=True)
        rows = np.empty((len(occupied), 4), dtype='<f4')
        rows[:, :2] = (occupied + .5) * CLUSTER_CELL_M + origin
        rows[:, 2] = points[indices, 2]
        rows.view('<u4')[:, 3] = GRID_COLORS[(labels[indices] - 1) % len(GRID_COLORS)]
    return PointCloud2(header=Header(stamp=stamp, frame_id=FRAME), height=1, width=len(rows),
                       fields=GRID_FIELDS, point_step=16, row_step=16 * len(rows),
                       is_dense=True, data=rows.tobytes())


class HybridPublisher(Node):
    def __init__(self):
        super().__init__("porter_hybrid_lidar")
        self.model = load_model(VALID / "classes_model_02")
        self.compare_background = bool(os.getenv('PORTER_BACKGROUND_MAP'))
        self.yield_profile = os.getenv("PORTER_LIDAR_YIELD_ONLY") == "1"
        self.maximum_height = SENSOR_HEIGHT_ABOVE_ROAD_M if self.yield_profile else DEFAULT_MAX_OBSTACLE_HEIGHT_M
        self.dbscan = None
        self.euclidean_radius = None
        settings = ''
        clustering = os.getenv("PORTER_LIDAR_CLUSTERING", "grid")
        if clustering == "dbscan":
            radius = float(os.getenv("PORTER_DBSCAN_EPS_M", ".24"))
            minimum = int(os.getenv("PORTER_DBSCAN_MIN_SAMPLES", "3"))
            if not math.isfinite(radius) or radius <= 0. or minimum < 1:
                raise ValueError("DBSCAN requires a positive radius and at least one occupied cell")
            self.dbscan = (radius, minimum)
            settings = f' (eps={radius:g} m, min_samples={minimum} occupied cells)'
        elif clustering == 'euclidean':
            radius = float(os.getenv('PORTER_EUCLIDEAN_RADIUS_M', '.32'))
            if not math.isfinite(radius) or radius <= 0.:
                raise ValueError('Euclidean clustering requires a finite positive radius')
            self.euclidean_radius = radius
            settings = f' (radius={radius:g} m)'
        elif clustering != "grid":
            raise ValueError(f"Unknown LiDAR clustering method: {clustering}")
        self.lost = 0
        self.last_view = -float("inf")
        self.last_grid_view = -float("inf")
        self.raw_pending = None
        self.evidence = self.create_publisher(String, "/porter2/lidar/detections", 1)
        self.raw_view = self.create_publisher(PointCloud2, "/porter2/lidar_view/raw_points",
                                              qos_profile_sensor_data)
        self.create_timer(.5, self.publish_raw)
        self.grid_view = (self.create_publisher(PointCloud2, "/porter2/lidar_view/grid_components",
                                                qos_profile_sensor_data) if clustering == 'grid' else None)
        self.labels = None if self.yield_profile else self.create_publisher(MarkerArray, "/porter2/classes/boxes", 1)
        self.get_logger().info(f"Obstacle height range above road: {CLS_MIN_M:.2f}–{self.maximum_height:.2f} m")
        self.get_logger().info(f"LiDAR clustering: {clustering}{settings}")
        self.create_subscription(
            PointCloud2, "/lidar/points", self.cloud, qos_profile_sensor_data,
            event_callbacks=SubscriptionEventCallbacks(message_lost=self.on_loss),
        )

    def on_loss(self, event):
        self.lost += event.total_count_change

    def publish_raw(self):
        message = self.raw_pending
        self.raw_pending = None
        if message is not None:
            # MORAI sends sensor coordinates with a /map label. Match the RViz
            # TF frame while keeping the scan stamp and every original return.
            message.header.frame_id = FRAME
            self.raw_view.publish(message)

    def cloud(self, message):
        begin = time.monotonic()
        stamp = message.header.stamp
        try:
            cloud = scan_points(message)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=2.)
            return
        if self.raw_view.get_subscription_count():
            self.raw_pending = message
        xyz = cloud[:, :3]
        road_returns = np.isfinite(xyz).all(axis=1) & (xyz[:, 0] > 2) & (xyz[:, 2] < -.5)
        if np.count_nonzero(road_returns) < 100:
            self.get_logger().error("Invalid HDL32 coverage", throttle_duration_sec=2.)
            return
        components = None
        if (self.grid_view is not None and begin - self.last_grid_view >= .30
                and self.grid_view.get_subscription_count()):
            components = []
        boxes, coverage = detect_named_candidates(xyz, include_support=True, maximum_height=self.maximum_height,
                                                 far_pavement=self.yield_profile, dbscan=self.dbscan,
                                                 euclidean_radius=self.euclidean_radius, grid_components=components)
        if coverage is None:
            self.get_logger().error("Missing HDL32 ground coverage", throttle_duration_sec=2.)
            return
        measured = []
        unlabelled = [] if self.compare_background else None
        named = select_named(self.model, boxes, cloud, measured=measured, unlabelled=unlabelled,
                             cone_as_occupancy=self.yield_profile, keep_pedestrian_returns=self.yield_profile)
        packet = dict(stamp=stamp_ns(stamp), named=named, measured=measured, coverage=coverage, lost=self.lost,
                      process_ms=(time.monotonic() - begin) * 1000)
        if unlabelled is not None:
            packet['unlabelled_returns'] = unlabelled
        self.evidence.publish(String(data=json.dumps(packet, allow_nan=False)))
        self.get_logger().info(f"Named obstacles {len(named)} | geometry only {len(measured)}",
                               throttle_duration_sec=1.)
        if components is not None:
            self.grid_view.publish(component_cloud(stamp, components))
            self.last_grid_view = begin

        if self.labels is None or begin - self.last_view < .33:
            return
        self.last_view = begin
        if self.labels.get_subscription_count():
            self.labels.publish(markers(
                stamp, named, [CLASSES.index(item["label"]) for item in named],
                [item["score"] for item in named],
            ))


if __name__ == "__main__":
    rclpy.init()
    node = HybridPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
