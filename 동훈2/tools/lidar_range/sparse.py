"""Add compact, isolated candidates for organized MORAI HDL32 scans."""
import math
import numpy as np

CHANNELS = 32
AZIMUTHS = 2172


def proposals(cloud, boxes):
    # One record per beam per azimuth. A compact candidate uses two to six
    # consecutive firing positions on the same beam.
    if cloud.shape != (CHANNELS * AZIMUTHS, 4):
        return
    xyz = cloud[:, :3]
    ranges = np.hypot(xyz[:, 0], xyz[:, 1])
    inner = ranges[CHANNELS:]
    starts = np.flatnonzero(
        (ranges[:-CHANNELS] - inner > .35) & (inner >= 18) & (inner <= 30)
    ) + CHANNELS
    for start in starts:
        stop = start + CHANNELS * 6
        x0, y0, z0 = xyz[start]
        if stop >= len(ranges) or not (0 < x0 < 32 and abs(y0) < 27 and -2.4 < z0 < 1.):
            continue
        run = ranges[start:stop + 1:CHANNELS]
        ends = np.flatnonzero(np.diff(run) > .35)
        if not len(ends):
            continue
        count = int(ends[0]) + 1
        if count < 2 or not np.isfinite(run[:count + 1]).all() or not np.isfinite(ranges[start - CHANNELS]):
            continue
        points = xyz[start:start + count * CHANNELS:CHANNELS]
        if not np.isfinite(points).all() or np.ptp(run[:count]) > .10 or np.ptp(points[:, 2]) > .04:
            continue
        dx, dy = points[-1, :2] - points[0, :2]
        length = math.hypot(dx, dy)
        # The expected spacing grows with range on the azimuth axis.
        expected_length = (count - 1) * ranges[start] * 2 * math.pi / AZIMUTHS
        if not .04 <= length <= .30 or length > 1.6 * expected_length:
            continue
        x, y, z = points.mean(0)
        if any(math.hypot(x - b["xyz"][0], y - b["xyz"][1]) < .45 and max(b["size"][:2]) < .8
               for b in boxes):
            continue
        local = xyz[(abs(xyz[:, 0] - x) < 2.5) & (abs(xyz[:, 1] - y) < 2.5)]
        distance = np.hypot(local[:, 0] - x, local[:, 1] - y)
        below = (local[:, 2] < z - .17) & (distance < 2.5)
        if below.sum() < 4:
            continue
        lower = local[below][np.argsort(distance[below])[:8], 2]
        height = float(z - np.median(lower))
        if not .22 < height < .87 or np.ptp(lower) > .16:
            continue
        if np.any((distance < .35) & (local[:, 2] > z + .15)):
            continue
        yield dict(
            xyz=[float(x), float(y), float(z) - height / 2],
            size=[length, .08, height],
            yaw=math.atan2(dy, dx),
            points=count,
            source="ring",
        )
