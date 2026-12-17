"""Map-frame RViz markers for road-relevant LiDAR detections."""
import math

import numpy as np
from scipy.spatial import cKDTree
from visualization_msgs.msg import Marker, MarkerArray

from lidar_hybrid.crossing_route import MAP
from mgeo_routing import load_links
from occupancy import PAD


LANE_HALF_WIDTH_M = 1.35
COLORS = {
    'Vehicle': (.19, .61, 1.),
    'Pedestrian': (1., .19, .27),
    'Cone': (1., .55, .12),
}


def road_samples(paths):
    samples = []
    for vertices in paths:
        points = np.asarray(vertices, dtype=float)
        if points.ndim != 2 or points.shape[0] < 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            continue
        span = np.diff(points, axis=0)
        steps = np.maximum(1, np.ceil(np.linalg.norm(span[:, :2], axis=1) / .5)).astype(int)
        edges = np.repeat(np.arange(len(span)), steps)
        fractions = (np.arange(len(edges)) - np.repeat(np.cumsum(steps) - steps, steps)) / steps[edges]
        samples.append(points[:-1][edges] + span[edges] * fractions[:, None])
        samples.append(points[-1:])
    if samples:
        points = np.concatenate(samples)
        return cKDTree(points[:, :2]), points
    return None


def overlaps_road(index, x, y, z, length, width, yaw):
    if index is None:
        return False
    tree, points = index
    radius = math.hypot(length, width) / 2 + LANE_HALF_WIDTH_M
    near = points[tree.query_ball_point((x, y), radius)] - [x, y, z]
    c, s = math.cos(yaw), math.sin(yaw)
    along = np.maximum(0., np.abs(near[:, 0]*c + near[:, 1]*s) - length/2)
    across = np.maximum(0., np.abs(-near[:, 0]*s + near[:, 1]*c) - width/2)
    # Allow the map's elevation offset while distinguishing separated decks.
    return bool(np.any((np.abs(near[:, 2]) <= 2.5) & (np.hypot(along, across) <= LANE_HALF_WIDTH_M)))


class SceneMarkers:
    def __init__(self):
        self.roads = road_samples(road['points'] for road in load_links(MAP) if not road.get('lazy_init'))
        self.global_points = ()
        self.global_path = None

    def on_path(self, msg):
        points = tuple((p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in msg.poses)
        if msg.header.frame_id != 'map':
            points = ()
        if points != self.global_points:
            self.global_path = road_samples((points,))
            self.global_points = points

    def markers(self, header, objects, detections):
        clear = Marker(header=header, action=Marker.DELETEALL)
        result = MarkerArray(markers=[clear])
        for index, ((label, center, heading, length, width, height), item) in enumerate(zip(objects, detections, strict=True)):
            x, y, z = map(float, center)
            yaw = math.radians(heading)
            length, width = max(.12, length-2*PAD), max(.12, width-2*PAD)
            if label == 'Vehicle':
                size = (4.85, 2.18, 1.48)
            elif label == 'Pedestrian':
                size = (1.08, 1.08, 3.40)
            else:
                size = (length, width, height)
            body = (x, y, z, length, width, yaw)
            if not (overlaps_road(self.global_path, *body) or overlaps_road(self.roads, *body)):
                continue
            box = Marker(header=header, ns='road_object', id=index, type=Marker.CUBE)
            box.lifetime.nanosec = 450_000_000
            box.pose.position.x, box.pose.position.y = x, y
            box.pose.position.z = z-height/2 + size[2]/2
            box.pose.orientation.z, box.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            box.scale.x, box.scale.y, box.scale.z = size
            box.color.r, box.color.g, box.color.b = COLORS[label]
            box.color.a = .95
            text = Marker(header=header, ns='road_object_label', id=index, type=Marker.TEXT_VIEW_FACING)
            text.lifetime = box.lifetime
            text.pose.position.x, text.pose.position.y = x, y
            text.pose.position.z = box.pose.position.z + size[2]/2 + .30
            text.pose.orientation.w = 1.
            text.scale.z = .70
            text.color.r, text.color.g, text.color.b, text.color.a = 1., 1., 1., 1.
            text.text = f"{label} {item['score']:.0%}"
            result.markers.extend((box, text))
        return result
