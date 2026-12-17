"""Confirm a sparse HDL32 return using local ground and consecutive scans."""
import math

import numpy as np

from sparse import AZIMUTHS, CHANNELS

MIN_RANGE_M = 18.
MAX_RANGE_M = 30.
MAX_FRAME_NS = 250_000_000
MAX_MATCH_M = .20


def isolated_returns(cloud, boxes):
    """Find one-ray foreground returns. Box height uses nearby ground support."""
    if cloud.shape != (CHANNELS * AZIMUTHS, 4):
        return
    xyz = cloud[:, :3]
    ranges = np.hypot(xyz[:, 0], xyz[:, 1])
    center = np.arange(2 * CHANNELS, len(xyz) - 2 * CHANNELS)
    # Both sides on the same beam must continue onto a farther surface.
    neighbors = ranges[center[:, None] + CHANNELS * np.array([-2, -1, 1, 2])]
    gap = neighbors.min(axis=1) - ranges[center]
    allowed = (
        (ranges[center] >= MIN_RANGE_M)
        & (ranges[center] <= MAX_RANGE_M)
        & (xyz[center, 0] > 0)
        & (abs(xyz[center, 1]) < 27)
        & (xyz[center, 2] > -2.4)
        & (xyz[center, 2] < 1.)
        & np.isfinite(neighbors).all(axis=1)
        & (gap > .2 * ranges[center])
    )
    for index in center[allowed]:
        beam = xyz[index - 2 * CHANNELS:index + 2 * CHANNELS + 1:CHANNELS]
        azimuth_steps = np.diff(np.unwrap(np.arctan2(beam[:, 1], beam[:, 0])))
        if not (np.all(azimuth_steps > 0) or np.all(azimuth_steps < 0)):
            continue
        if not np.all((abs(azimuth_steps) >= .001) & (abs(azimuth_steps) <= .006)):
            continue
        x, y, z = xyz[index]
        if any(
            math.hypot(x - b["xyz"][0], y - b["xyz"][1]) < .45
            and max(b["size"][:2]) < .8
            for b in boxes
        ):
            continue
        local = xyz[(abs(xyz[:, 0] - x) < 2.5) & (abs(xyz[:, 1] - y) < 2.5)]
        distance = np.hypot(local[:, 0] - x, local[:, 1] - y)
        below = (distance < 2.5) & (local[:, 2] < z - .17)
        if below.sum() < 8:
            continue
        lower = local[below][np.argsort(distance[below])[:8], 2]
        height = float(z - np.median(lower))
        if not .42 <= height <= .85 or np.ptp(lower) > .10:
            continue
        if np.any((distance < .35) & (local[:, 2] > z + .15)):
            continue
        yield dict(
            xyz=[float(x), float(y), float(z) - height / 2],
            size=[.20, .20, height],
            yaw=0.,
            points=1,
            source="isolated_return",
        )


class Confirmation:
    """Require matching map-frame evidence from two distinct scans."""

    def __init__(self):
        self.stamp = None
        self.centers = np.empty((0, 3))

    def update(self, stamp_ns, boxes, sensor_to_map):
        world = np.asarray(
            [(sensor_to_map @ [*box["xyz"], 1])[:3] for box in boxes]
        ).reshape(-1, 3)
        elapsed = stamp_ns - self.stamp if self.stamp is not None else 0
        matched = np.zeros(len(world), dtype=bool)
        if 0 < elapsed <= MAX_FRAME_NS and len(self.centers):
            distance = np.linalg.norm(world[:, None] - self.centers, axis=2)
            # A previous return can confirm at most one current return.
            for i, j in sorted(np.argwhere(distance <= MAX_MATCH_M), key=lambda pair: distance[tuple(pair)]):
                if not matched[i] and distance[i, j] <= MAX_MATCH_M:
                    matched[i] = True
                    distance[:, j] = np.inf
        if elapsed != 0 or self.stamp is None:
            self.stamp = stamp_ns
            self.centers = world
        return matched
