"""Shared nav_msgs/Path conversion for live and saved global routes."""
import math
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def path_message(points, stamp):
    message = Path()
    message.header.frame_id = 'map'
    message.header.stamp = stamp
    for i, point in enumerate(points):
        if len(point) != 3 or not all(math.isfinite(float(v)) for v in point):
            raise ValueError('Path points must contain finite x, y, z values')
        pose = PoseStamped()
        pose.header = message.header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, point)
        a, b = (point, points[i+1]) if i+1 < len(points) else (points[max(0, i-1)], point)
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
        message.poses.append(pose)
    return message
