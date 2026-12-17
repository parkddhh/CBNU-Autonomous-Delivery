#!/usr/bin/env python3
"""Display MGeo/GPS in RViz and select a road destination; no vehicle control."""
import argparse
import ctypes
import ctypes.util
import json
import math
import os
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import NavSatFix
from visualization_msgs.msg import Marker, MarkerArray
from morai_ros2_msgs.msg import GPSMessage
from nav_msgs.msg import Path as NavPath
from mgeo_routing import ROUTING_ALGORITHMS, Router, apply_vehicle_paths, nearest_road, save_route, load_links
from morai_path_message import path_message


class ProjCoord(ctypes.Structure):
    _fields_ = [('values', ctypes.c_double * 4)]


class Projection:
    """Use installed PROJ library; normalized input order is longitude, latitude."""
    def __init__(self, crs):
        self.lib = ctypes.CDLL(ctypes.util.find_library('proj'))
        self.lib.proj_create_crs_to_crs.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_void_p]
        self.lib.proj_create_crs_to_crs.restype = ctypes.c_void_p
        self.lib.proj_normalize_for_visualization.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        self.lib.proj_normalize_for_visualization.restype = ctypes.c_void_p
        self.lib.proj_destroy.argtypes = [ctypes.c_void_p]
        self.lib.proj_trans.argtypes = [ctypes.c_void_p, ctypes.c_int, ProjCoord]
        self.lib.proj_trans.restype = ProjCoord
        raw = self.lib.proj_create_crs_to_crs(None, b'EPSG:4326', crs.encode(), None)
        if not raw:
            raise ValueError('Cannot create map projection')
        self.transform = self.lib.proj_normalize_for_visualization(None, raw)
        self.lib.proj_destroy(raw)
        if not self.transform:
            raise ValueError('Cannot normalize map projection')

    def xy(self, longitude, latitude):
        result = self.lib.proj_trans(self.transform, 1, ProjCoord((longitude, latitude, 0, 0)))
        return result.values[0], result.values[1]

    def close(self):
        self.lib.proj_destroy(self.transform)


class MapGoal(Node):
    def __init__(self, args):
        super().__init__('morai_map_goal')
        self.args = args
        self.original_links = load_links(args.map_dir)
        self.links = apply_vehicle_paths(args.map_dir,self.original_links)
        self.router = Router(self.links, algorithm=getattr(args, 'routing_algorithm', 'dijkstra'))
        self.route = None
        self.selected_goal = None
        self.route_pending = False
        self.last_gps_monotonic = None
        self.plan_status = 'Click a road to set destination'
        self.path_file = getattr(args, 'path_file', args.goal_file.parent/'global_path.json')
        info = json.loads((args.map_dir / 'global_info.json').read_bytes())
        self.origin = info['local_origin_in_global']
        self.projection = Projection(info['global_coordinate_system'])
        self.sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(MarkerArray, '/mgeo/markers', self.sticky)
        self.vehicle_pub = self.create_publisher(Marker, '/mgeo/vehicle', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/gps/map_pose', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/planning/goal', self.sticky)
        self.path_pub = self.create_publisher(NavPath, '/global_path', self.sticky)
        self.path_message = None
        self.path_timer = self.create_timer(.1, self.repeat_path)
        self.goal_marker_pub = self.create_publisher(Marker, '/mgeo/goal', self.sticky)
        gps_type = GPSMessage if args.gps_type == 'morai' else NavSatFix
        self.gps_sub = self.create_subscription(gps_type, args.gps_topic, self.on_gps, qos_profile_sensor_data)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.last_gps = None
        self.latest_xy = None
        self.health_timer = self.create_timer(5., self.health)
        self.publish_map()
        self.get_logger().info(f'Map: {len(self.links)} links. GPS: {args.gps_topic} ({args.gps_type}). Destination input ready.')

    def marker(self, namespace, index, kind):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns, marker.id, marker.type = namespace, index, kind
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.
        return marker

    def publish_map(self):
        result = MarkerArray()
        for index, link in enumerate(self.links):
            if link.get('lazy_init'):continue
            marker = self.marker('roads', index, Marker.LINE_STRIP)
            marker.scale.x = 1.1
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = .3, .75, 1., 1.
            if link.get('custom_connection'):
                marker.color.r, marker.color.g, marker.color.b = 1., .88, .4
            # Flat top view: GPS altitude and road elevation need not share a datum.
            marker.points = [Point(x=float(p[0]), y=float(p[1]), z=0.) for p in link['points']]
            result.markers.append(marker)
        self.map_pub.publish(result)

    def on_gps(self, msg):
        latitude, longitude = msg.latitude, msg.longitude
        if not (math.isfinite(latitude) and math.isfinite(longitude) and -90 <= latitude <= 90 and -180 <= longitude <= 180) or (latitude == 0 and longitude == 0):
            return
        if isinstance(msg, NavSatFix) and msg.status.status < 0:
            return
        east, north = self.projection.xy(longitude, latitude)
        x, y = east-self.origin[0], north-self.origin[1]
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        self.last_gps = self.get_clock().now()
        self.last_gps_monotonic = time.monotonic()
        self.latest_xy = (x, y)
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = 'map', self.last_gps.to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.w = 1.
        self.pose_pub.publish(pose)
        marker = self.marker('gps', 0, Marker.SPHERE)
        marker.pose = pose.pose
        marker.pose.position.z = 1.
        marker.scale.x = marker.scale.y = marker.scale.z = 5.
        marker.color.r, marker.color.g, marker.color.a = .1, 1., 1.
        marker.lifetime.sec = 2
        self.vehicle_pub.publish(marker)
        if self.route_pending:
            self.plan_route()

    def on_goal(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().warning('Goal rejected: frame_id must be map')
            return
        x, y = msg.pose.position.x, msg.pose.position.y
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        selected = nearest_road(self.links, x, y)
        if selected['distance_m'] > self.args.max_snap:
            self.get_logger().warning(f"Goal rejected: {selected['distance_m']:.1f} m from road (limit {self.args.max_snap} m)")
            return
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = selected['x'], selected['y']
        pose.pose.orientation.z = math.sin(selected['road_heading']/2)
        pose.pose.orientation.w = math.cos(selected['road_heading']/2)
        record = dict(frame_id='map', map_dir=str(self.args.map_dir.resolve()),
                      clicked_x=x, clicked_y=y, **selected)
        temporary = self.args.goal_file.with_suffix('.tmp')
        try:
            self.args.goal_file.parent.mkdir(parents=True, exist_ok=True)
            temporary.write_text(json.dumps(record, indent=2) + '\n')
            os.replace(temporary, self.args.goal_file)
        except OSError as error:
            self.get_logger().error(f'Cannot save goal: {error}')
            return
        self.goal_pub.publish(pose)
        marker = self.marker('goal', 0, Marker.ARROW)
        marker.pose = pose.pose
        marker.pose.position.z = 1.
        marker.scale.x, marker.scale.y, marker.scale.z = 10., 3., 3.
        marker.color.r, marker.color.g, marker.color.a = 1., .3, 1.
        self.goal_marker_pub.publish(marker)
        self.get_logger().info(f"Goal {selected['link_id']}: x={selected['x']:.2f}, y={selected['y']:.2f}, snap={selected['distance_m']:.1f} m; saved {self.args.goal_file}")
        self.selected_goal = record
        self.route_pending = True
        self.plan_route()
        return record

    def plan_route(self):
        self.route = None
        if self.last_gps_monotonic is None or time.monotonic()-self.last_gps_monotonic > 3.:
            self.plan_status = 'Waiting for fresh GPS to plan route'
            self.publish_route(None)
            return
        self.route_pending = False
        try:
            route = self.router.plan(self.latest_xy, self.selected_goal, self.args.max_snap)
            self.publish_route(route)
            self.route = route
            self.plan_status = f"Route: {route['length_m']:.1f} m | {len(route['link_ids'])} links | {len(route['points'])} points"
            self.plan_status += f" | {route.get('routing_algorithm', 'dijkstra')} | expanded {route.get('graph_expanded_nodes', 0)} nodes"
            self.get_logger().info(self.plan_status)
        except (ValueError, OSError) as error:
            self.plan_status = 'Route failed: ' + str(error)
            self.get_logger().warning(self.plan_status)
            self.publish_route(None)

    def publish_route(self, route):
        points = route['points'] if route else []
        message = path_message(points, self.get_clock().now().to_msg())
        # An empty path invalidates the previous route on failure/new goal without GPS.
        if route is None:
            self.path_message = message
            self.path_pub.publish(message)
        try:
            record = dict(route, map_dir=str(self.args.map_dir.resolve())) if route else dict(
                status='unavailable', reason=self.plan_status, frame_id='map', points=[])
            save_route(self.path_file, record)
        except OSError as error:
            if route is not None:
                raise
            self.get_logger().error(f'Could not clear route files: {error}')
        if route is not None:
            self.path_message = message
            self.path_pub.publish(message)

    def repeat_path(self):
        if self.path_message is not None:
            self.path_message.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.path_message)

    def health(self):
        if self.last_gps is None or (self.get_clock().now()-self.last_gps).nanoseconds > 3e9:
            self.get_logger().warning(f'No fresh valid GPS on {self.args.gps_topic}; check sensor topic/type')


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, default=root/'maps/chungbuk_uni')
    parser.add_argument('--gps-topic', default='/gps')
    parser.add_argument('--gps-type', choices=['morai', 'navsat'], default='morai')
    parser.add_argument('--max-snap', type=float, default=20.)
    parser.add_argument('--routing-algorithm', choices=ROUTING_ALGORITHMS, default='dijkstra')
    parser.add_argument('--goal-file', type=Path, default=root/'recordings/selected_goal.json')
    parser.add_argument('--path-file', type=Path, default=root/'recordings/global_path.json')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = MapGoal(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.projection.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
