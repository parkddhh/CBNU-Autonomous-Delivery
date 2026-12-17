"""Additional first-frame evidence for an isolated HDL32 return."""
import math

import numpy as np

from isolated import Confirmation, isolated_returns
from recover import detect_and_classify
from sparse import CHANNELS


def strong_first_return(cloud, box):
    """Distinguish a strong foreground return from a slice of a surface."""
    x, y, center_z = box["xyz"]
    return_z = center_z + box["size"][2] / 2
    distance = np.hypot(cloud[:, 0] - x, cloud[:, 1] - y)
    current = np.flatnonzero((distance < 1e-5) & (abs(cloud[:, 2] - return_z) < 1e-5))
    if len(current) != 1:
        return False
    index = int(current[0])
    neighbors = index + CHANNELS * np.array([-2, -1, 1, 2])
    if neighbors[0] < 0 or neighbors[-1] >= len(cloud):
        return False
    background = np.hypot(cloud[neighbors, 0], cloud[neighbors, 1])
    # Require a strong interruption of a significantly farther surface.
    if not np.all(background >= 1.5 * math.hypot(x, y)):
        return False
    # A nearby run of returns on the same height can be a kerb or ledge.
    same_level = (distance > .20) & (distance <= 1.) & (abs(cloud[:, 2] - return_z) < .08)
    return not np.any(same_level)


def evaluate_isolated(cloud, boxes, tracker, stamp_ns, sensor_to_map):
    candidates = list(isolated_returns(cloud, boxes))
    first = np.array([strong_first_return(cloud, box) for box in candidates], dtype=bool)
    elapsed = stamp_ns - tracker.stamp if tracker.stamp is not None else None
    # Repeated or out-of-order messages cannot provide new confirmation.
    if elapsed is not None and elapsed <= 0:
        return candidates, np.zeros(len(candidates), bool), np.zeros(len(candidates), bool)
    temporal = tracker.update(stamp_ns, candidates, sensor_to_map)
    return candidates, first, temporal


class RangeDetector:
    def __init__(self, model):
        self.model = model
        self.confirmation = Confirmation()

    def update(self, cloud, stamp_ns, sensor_to_map):
        result = detect_and_classify(self.model, cloud)
        candidates, first, temporal = evaluate_isolated(
            cloud, [row["box"] for row in result], self.confirmation, stamp_ns, sensor_to_map
        )
        result.extend(
            dict(box=box, label=0, confidence=None, tentative=True,
                 evidence="two_scans" if repeat else "isolated_foreground")
            for box, immediate, repeat in zip(candidates, first, temporal, strict=True)
            if immediate or repeat
        )
        return result
