"""Named Lattice obstacles and the existing scan/pose readiness checks."""
import json
import os
from pathlib import Path
import time

import rclpy
from nav_msgs.msg import Path as PathMessage
from rclpy.executors import ExternalShutdownException
from morai_ros2_msgs.msg import ObjectStatus, ObjectStatusList
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from lidar_link.adapter import Adapter
from lidar_hybrid.background_map import BackgroundMap, unpack_returns
from measured_occupancy import MeasuredOccupancy, measured_boxes
from scene_markers import SceneMarkers
from semantic import PedestrianEvidence, speed_bump_returns, to_map


class SemanticAdapter(Adapter):
    def __init__(self):
        super().__init__()
        path = os.getenv('PORTER_BACKGROUND_MAP')
        self.background = BackgroundMap.load(path) if path else None
        filtered_view = os.getenv("PORTER_LIDAR_YIELD_ONLY") == "1"
        self.pedestrians = PedestrianEvidence() if filtered_view else None
        self.labels = self.create_publisher(MarkerArray, '/porter2/classes/boxes', 1) if filtered_view else None
        if self.labels is not None:
            self.scene_markers = SceneMarkers()
            self.create_subscription(PathMessage, '/global_path', self.scene_markers.on_path, 1)
        config = os.getenv('PORTER_LIDAR_CROSSINGS_FILE') if filtered_view else None
        self.speed_bump_edge = json.loads(Path(config).read_text()).get('speed_bump_edge_xy') if config else None
        self.last_view = -float('inf')

    def publish_cells(self, packet, pose, age):
        stamp = packet["stamp"]
        background = getattr(self, 'background', None)
        if background is None:
            detections, occupancy_data, comparison = packet['named'], packet.get('measured', []), None
        else:
            detections, occupancy_data, comparison = background.plan_inputs(packet, pose)
        bump_edge = getattr(self, 'speed_bump_edge', None)
        if bump_edge is not None:
            remaining, bump_returns = [], []
            for item in detections:
                measured_bump = speed_bump_returns(item, pose, bump_edge)
                if measured_bump is None:
                    remaining.append(item)
                else:
                    bump_returns.append(measured_bump)
            if bump_returns:
                detections = remaining
                occupancy_data = [*occupancy_data, *bump_returns]
                if comparison is not None:
                    comparison['bump_edge_footprints'] = len(bump_returns)
        named = list(to_map(detections, pose))
        unverified = 0
        if self.pedestrians is not None:
            moving = self.pedestrians.moving_indices(stamp / 1e9, named)
            verified_boxes, verified_detections, pedestrian_returns = [], [], []
            for index, (box, item) in enumerate(zip(named, detections, strict=True)):
                if box[0] == 'Pedestrian' and index not in moving:
                    # A stationary person can still occupy the path. Use the
                    # measured surface without expanding it as a pedestrian.
                    returns = unpack_returns(item.get('background_returns', ''))
                    if not len(returns):
                        raise ValueError('Missing returns for unconfirmed pedestrian')
                    pedestrian_returns.append({'returns': returns})
                    continue
                verified_boxes.append(box)
                verified_detections.append(item)
            unverified = len(pedestrian_returns)
            named, detections = verified_boxes, verified_detections
            occupancy_data = [*occupancy_data, *pedestrian_returns]
        measured = list(measured_boxes(occupancy_data, pose))
        # Preserve scan continuity, observed-ground coverage and pose checks
        # without turning unnamed geometry into an independent brake request.
        observation = {"ground": packet.get("coverage"), "columns": []}
        _, stop = self.occupancy.update(stamp/1e9, pose, observation, packet["lost"])
        out = ObjectStatusList()
        out.header.stamp.sec, out.header.stamp.nanosec = divmod(stamp, 10**9)
        out.header.frame_id = "lidar_stop" if stop else "map"
        envelopes, objects = [], []
        for index, (label, pos, yaw, length, width, height) in enumerate(named + measured, 1):
            obj = ObjectStatus()
            obj.unique_id = index
            obj.name = label
            # This phase measures footprint; it has no verified map velocity.
            obj.type = 2
            obj.position.x, obj.position.y, obj.position.z = map(float, pos)
            obj.heading = yaw
            obj.size.x, obj.size.y, obj.size.z = width, length, height
            out.obstacle_list.append(obj)
            if index <= len(named):
                envelopes.append([index, obj.position.x, obj.position.y, yaw, length, width])
                objects.append([index, label, obj.position.x, obj.position.y, width])
        out.num_of_obstacle = len(out.obstacle_list)
        self.pub.publish(out)
        publish_age_ms = (self.get_clock().now().nanoseconds - stamp) * 1e-6
        view = getattr(self, 'labels', None)
        now = time.monotonic()
        if view is not None and view.get_subscription_count() and now - self.last_view >= .12:
            header = Header(frame_id='map', stamp=out.header.stamp)
            visible = not stop or stop == ['unobserved forward sector']
            view.publish(self.scene_markers.markers(header, named if visible else [], detections if visible else []))
            self.last_view = now
        status = ", ".join(stop) if stop else "scan ready"
        if status != self.last_cell_status:
            self.get_logger().info(f"semantic5 {status} | named={len(named)} | measured={len(measured)}")
            self.last_cell_status = status
        print(json.dumps(dict(stamp=stamp, pose=pose.tolist(), mode="semantic",
              age_ms=age*1000, publish_age_ms=publish_age_ms, process_ms=packet["process_ms"], lost=packet["lost"],
              stop=stop, motion=[], cells=len(self.occupancy.cells),
              background=comparison,
              measured_count=len(measured), unconfirmed_pedestrians=unverified,
              geometry_only=[{k: item[k] for k in ("label", "xyz", "size", "score", "vertical_support")}
                             for item in packet.get("measured", [])],
              named_geometry=[dict(label=item["label"], height=item["size"][2],
                                   vertical_support=item.get("vertical_support"), score=item["score"])
                              for item in detections],
              envelopes=envelopes, objects=objects)), flush=True)


if __name__ == "__main__":
    os.environ["PORTER_OCCUPANCY"] = "1"
    rclpy.init()
    node = SemanticAdapter()
    node.occupancy = MeasuredOccupancy(build_envelopes=False)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
