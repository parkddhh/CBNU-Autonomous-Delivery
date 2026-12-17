"""Expose measured occupied bounds without adding the size of empty grid areas."""
import numpy as np
from occupancy import CELL, PAD, Occupancy

MEASURED_RETURN = "measured_return"


def measured_boxes(detections, sensor_to_map):
    """Bound contiguous occupied cells only, leaving unmeasured space out of the envelope."""
    if not isinstance(detections, list) or any(not isinstance(item, dict) for item in detections):
        raise ValueError('Invalid measured obstacle list')
    if not detections:
        return
    clouds = [np.asarray(item.get('returns'), dtype=float) for item in detections]
    if any(p.ndim != 2 or p.shape[1] != 3 or not len(p) or not np.isfinite(p).all() for p in clouds):
        raise ValueError('Missing or invalid obstacle returns')
    world = np.concatenate(clouds) @ sensor_to_map[:3, :3].T + sensor_to_map[:3, 3]
    cell, dz = .08, .40
    # Sort by height and row, then combine only adjacent columns in each row.
    keys = np.unique(np.floor(world[:, [2, 1, 0]] / [dz, cell, cell]).astype(np.int32), axis=0)
    breaks = np.flatnonzero((np.diff(keys[:, :2], axis=0) != 0).any(axis=1)
                             | (np.diff(keys[:, 2]) != 1)) + 1
    z, y, left = keys[np.r_[0, breaks]].astype(np.int64).T
    right = keys[np.r_[breaks - 1, len(keys) - 1], 2].astype(np.int64) + 1
    centers = zip((left + right) * cell / 2., (y + .5) * cell, (z + .5) * dz, strict=True)
    for center, length in zip(centers, (right - left) * cell, strict=True):
        yield MEASURED_RETURN, center, 0., length, cell, dz


class MeasuredOccupancy(Occupancy):
    """Use the original grid for retention and braking checks."""

    def __init__(self, build_envelopes=True):
        super().__init__()
        self.bounds = {}
        self.build_envelopes = build_envelopes
        self.previous_scan = None

    def scan_speed(self, stamp, position):
        speed = super().scan_speed(stamp, position)
        previous = self.previous_scan
        self.previous_scan = (self.stamp, self.position) if self.stamp is not None else None
        if (previous is None or speed <= 20 / 3.6 + 1 or stamp - self.stamp >= .05):
            return speed
        # A delayed LiDAR stamp can split two normal scans into long/short
        # intervals. Confirm both steps agree and keep large pose jumps invalid.
        older_stamp, older_position = previous
        earlier = self.position[:2] - older_position[:2]
        latest = position[:2] - self.position[:2]
        earlier_dist, latest_dist = np.linalg.norm(earlier), np.linalg.norm(latest)
        if (.14 <= self.stamp - older_stamp and stamp - older_stamp < .25
                and earlier_dist >= .08 and latest_dist <= .30
                and earlier @ latest >= .94 * earlier_dist * latest_dist):
            return float((earlier_dist + latest_dist) / (stamp - older_stamp))
        return speed

    def update(self, stamp, pose, evidence, lost):
        # A simulator reset invalidates the retained occupancy history.
        # The stock pose-discontinuity check still inhibits the jump frame.
        elapsed = 0. if self.stamp is None else stamp - self.stamp
        displaced = (0. if self.position is None else
                     float(np.linalg.norm(pose[:2, 3] - self.position[:2])))
        new_epoch = (np.isfinite(pose).all() and elapsed > 0 and displaced >= 1.
                     and displaced / elapsed > 20/3.6+1)
        if new_epoch:
            self.cells.clear()
            self.bounds.clear()
            self.streak = 0
        _, stop = super().update(stamp, pose, evidence, lost)
        if new_epoch:
            stop.append("occupancy rebuilding after pose reset")
        if not self.build_envelopes:
            return [], stop
        points = np.asarray(evidence["columns"], dtype=float).reshape(-1, 3)
        world = points @ pose[:3, :3].T + pose[:3, 3]
        keys = np.floor(world[:, :2] / CELL).astype(int)
        # Preserve extents observed throughout each cell's lifetime. Occlusion
        # cannot shrink a box before the original visibility rule clears it.
        self.bounds = {key: bound for key, bound in self.bounds.items() if key in self.cells}
        if len(world):
            unique, inverse = np.unique(keys, axis=0, return_inverse=True)
            lo = np.full((len(unique), 3), np.inf)
            hi = np.full((len(unique), 3), -np.inf)
            np.minimum.at(lo, inverse, world)
            np.maximum.at(hi, inverse, world)
            for key, lower, upper in zip(map(tuple, unique), lo, hi, strict=True):
                if key not in self.cells:
                    continue
                prior = self.bounds.get(key)
                if prior is not None:
                    lower = np.minimum(lower, prior[0])
                    upper = np.maximum(upper, prior[1])
                self.bounds[key] = (lower, upper)

        pos = pose[:3, 3]
        rows = {}
        for (i, j), cell in self.cells.items():
            center = np.array([(i+.5)*CELL, (j+.5)*CELL, cell.z])
            x, y, _ = pose[:3, :3].T @ (center-pos)
            if abs(y) <= 12 and x <= 32:
                rows.setdefault(j, []).append((i, cell.z))

        boxes = []
        for j, row in sorted(rows.items()):
            row.sort()
            start = 0
            for k in range(1, len(row)+1):
                if (k < len(row) and row[k][0] == row[k-1][0]+1
                        and abs(row[k][1]-row[start][1]) < .5):
                    continue
                # Same contiguous-row grouping and PAD as the old cell path.
                # The obstacle extent starts at measured returns, rather than
                # the outer edges of cells that happen to contain a return.
                bounds = [self.bounds[i, j] for i, _ in row[start:k]]
                lower = np.min([lo for lo, _ in bounds], axis=0)
                upper = np.max([hi for _, hi in bounds], axis=0)
                length, width = upper[:2]-lower[:2]+2*PAD
                center = (upper+lower)/2
                boxes.append((float(center[0]), float(center[1]), float(max(z for _, z in row[start:k])),
                              float(length), float(width)))
                start = k
        return boxes, stop
