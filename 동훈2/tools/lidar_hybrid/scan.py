"""Validate the 32-channel MORAI scan before using or recording its points."""
import numpy as np


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def scan_points(message):
    fields = [(f.name, f.offset, f.datatype) for f in message.fields[:4]]
    expected = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7)]
    if (stamp_ns(message.header.stamp) <= 0 or message.header.frame_id.strip('/') != 'map'
            or message.is_bigendian or message.point_step != 16
            or message.row_step != message.width * 16
            or len(message.data) != message.row_step * message.height
            or len(message.data) != 69504 * 16 or fields != expected):
        raise ValueError('Invalid HDL32 scan')
    return np.frombuffer(message.data, '<f4').reshape(-1, 4)
