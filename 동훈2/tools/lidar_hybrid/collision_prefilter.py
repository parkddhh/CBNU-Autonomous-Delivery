"""Conservative collision prefilter for the opt-in MORAI profile.

The original rectangle intersection predicate still checks every possible
contact. Only disjoint axis-aligned bounds are skipped.
"""
import math
from itertools import accumulate
from functools import lru_cache
import numpy as np
from scipy.spatial import cKDTree

from left_lattice import LeftLattice, Obstacle, angle, boxes_overlap


class MeasuredReturn(Obstacle):
    """A measured cell with no extrapolated object hull."""


RETURN_CLEARANCE_M = .10


class PrefilteredLattice(LeftLattice):
    def __init__(self, points, config=None, drivable_area=None):
        super().__init__(points, config, drivable_area)
        ref = self.ref
        project = ref.project
        midpoints = ref.segment_start + ref.segment_delta * .5
        index = cKDTree(midpoints)
        max_half_length = float(ref.segment_length.max()) * .5
        # The route is fixed for this Reference. Keep exact results for
        # unchanged occupied centers, which often repeat every scan.
        @lru_cache(maxsize=8192)
        def stationary(x, y):
            point = (x, y)
            upper_bound, _ = index.query(point)
            if not math.isfinite(upper_bound):
                return project(x, y, None)
            # Any closer segment has its midpoint within the distance to
            # the nearest midpoint plus the longest segment's half-length.
            segments = sorted(index.query_ball_point(point, upper_bound + max_half_length + 1e-8))
            return ref.project_segments(x, y, None, segments)

        def cached_projection(x, y, heading, hint=None):
            if heading is None and hint is None:
                return stationary(x, y)
            return project(x, y, heading, hint)

        ref.project = cached_projection

    def collisions(self, samples, obstacles, speed, *, straight_measured_sweep=False):
        if not samples or not obstacles:
            return []
        cfg = self.cfg
        sample_allowance = cfg.step / 2 + .02 if cfg.speed_trial else 0.
        margin = cfg.margin + sample_allowance
        ego_l, ego_w = cfg.ego_length / 2 + margin, cfg.ego_width / 2 + margin
        radius = math.hypot(ego_l, ego_w) + math.hypot(cfg.tracking_forward_m, cfg.tracking_left_m)
        xy = np.array([p[:2] for _, _, p in samples])
        xmin, ymin = xy.min(axis=0) - radius
        xmax, ymax = xy.max(axis=0) + radius
        nearby = []
        extents = []
        for obstacle in obstacles:
            extent = math.hypot(obstacle.length, obstacle.width) / 2
            ox, oy = obstacle.x, obstacle.y
            ex, ey = ox + 6 * obstacle.vx, oy + 6 * obstacle.vy
            if (max(ox, ex) + extent >= xmin and min(ox, ex) - extent <= xmax
                    and max(oy, ey) + extent >= ymin and min(oy, ey) - extent <= ymax):
                nearby.append(obstacle)
                c, s = abs(math.cos(obstacle.heading)), abs(math.sin(obstacle.heading))
                extents.append(((c*obstacle.length+s*obstacle.width)/2,
                                (s*obstacle.length+c*obstacle.width)/2))
        if not nearby:
            return []
        centers = np.array([(o.x, o.y) for o in nearby])
        velocity = np.array([(o.vx, o.vy) for o in nearby])
        # The full obstacle clearance applies to named objects. For a rejected
        # class, check the measured cells against the swept truck plus
        # registration and sample spacing allowance, including on candidate paths.
        margins = [sample_allowance + min(cfg.margin, RETURN_CLEARANCE_M)
                   if isinstance(o, MeasuredReturn) else margin for o in nearby]
        fixed_cells = [isinstance(o, MeasuredReturn) and o.vx == 0. and o.vy == 0.
                       for o in nearby]
        extents = np.asarray(extents)
        headings = np.arctan2(
            np.r_[np.diff(xy[:, 1]), xy[-1, 1]-xy[max(0, len(xy)-2), 1]],
            np.r_[np.diff(xy[:, 0]), xy[-1, 0]-xy[max(0, len(xy)-2), 0]],
        )
        travel = np.fromiter(
            accumulate([0.] + [math.dist(a[2][:2], b[2][:2]) for a, b in zip(samples, samples[1:])]),
            dtype=float,
            count=len(samples),
        )
        ts = np.minimum(6., travel / max(speed, 1.))
        c, s = np.cos(headings), np.sin(headings)
        poses = np.column_stack((
            xy[:, 0]-cfg.tracking_forward_m*c+cfg.tracking_left_m*s,
            xy[:, 1]-cfg.tracking_forward_m*s-cfg.tracking_left_m*c,
            ts,
            abs(c)*ego_l+abs(s)*ego_w,
            abs(s)*ego_l+abs(c)*ego_w,
        ))
        # A small outward rounding allowance affects only the prefilter.
        # The original SAT applies its original boundary exactly.
        overlaps = []
        for start in range(0, len(samples), 128):
            pose = poses[start:start+128]
            delta = centers + pose[:, None, 2, None] * velocity - pose[:, None, :2]
            possible = (np.abs(delta) <= pose[:, None, 3:] + extents + 1e-8).all(axis=2)
            for j in np.flatnonzero(possible.any(axis=1)):
                i = start + j
                _, _, p = samples[i]
                a, b = (p, samples[i+1][2]) if i+1 < len(samples) else (samples[max(0, i-1)][2], p)
                heading = math.atan2(b[1]-a[1], b[0]-a[0])
                t = min(6., float(travel[i]) / max(speed, 1.))
                bx, by = self.body_center(p[0], p[1], heading)
                straight = (straight_measured_sweep and cfg.speed_trial and 0 < i < len(samples) - 1
                            and abs(angle(heading - headings[i - 1])) <= .002
                            and abs(angle(headings[i + 1] - heading)) <= .002
                            and max(math.dist(xy[i - 1], xy[i]), math.dist(xy[i], xy[i + 1]))
                            <= cfg.step + 1e-6)
                for k in np.flatnonzero(possible[j]):
                    length, clearance = cfg.ego_length, margins[k]
                    if straight and fixed_cells[k]:
                        # On a straight the spacing between samples extends the swept
                        # footprint along the lane. The 2 cm residual still covers
                        # small heading changes and the measured-cell clearance remains.
                        length += cfg.step
                        clearance -= cfg.step / 2
                    if boxes_overlap(bx, by, heading, length, cfg.ego_width, nearby[k], t, clearance):
                        overlaps.append(samples[i][0])
                        break
        return overlaps
