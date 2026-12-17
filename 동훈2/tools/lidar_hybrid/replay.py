"""Compare geometry and stop flags on contiguous recorded scans. No ROS."""
from collections import Counter
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

from core import VALID
from dataset import capture
from detect import detect
from fusion import detect_frame
from lidar_range_v2.replay import dense_background
from occupancy import Occupancy
from left_lattice import Config, LeftLattice, Obstacle


def compare(source, name, route=None):
    a, b = Occupancy(), Occupancy()
    counts = Counter()
    before, after, timings = [], [], []
    plan_stops = Counter()
    planner_times = {"original": [], "hybrid": []}
    previous_pos = None
    previous_stamp = None
    if route is not None:
        config = dict(speed_adaptive_candidates=True, speed_trial=True, follow_lead_vehicle=True,
                      transition=10., min_transition=10., max_transition=24.,
                      planning_distance_limit_m=90., ego_length=5.23, ego_width=1.9,
                      cruise_mps=5/3.6, avoid_mps=5/3.6, tracking_forward_m=2.178, tracking_left_m=-.125,
                      max_curvature=math.tan(math.radians(36.25))/2.7,
                      reference_lateral_acceleration=.8, reference_preview_uses_ego_speed=True)
        planners = {key: LeftLattice(route, Config(**config)) for key in planner_times}
    for path, pose, _ in source:
        xyz = np.fromfile(path, "<f4").reshape(-1, 4)[:, :3]
        start = time.perf_counter()
        boxes, evidence, low, n = detect_frame(xyz)
        timings.append((time.perf_counter() - start) * 1000)
        original = {"columns": []}
        baseline = detect(xyz, extended=True, evidence=original)
        assert boxes == baseline
        assert original["columns"] == evidence["columns"][:n]
        assert original["ground"] == evidence["ground"]
        stamp = int(path.stem) / 1e9
        old_boxes, old_stop = a.update(stamp, pose, original, 0)
        new_boxes, new_stop = b.update(stamp, pose, evidence, 0)
        assert not set(old_stop) - set(new_stop)
        counts["frames"] += 1
        counts["occupied_low_columns"] += len(low)
        counts["new_stop_flags"] += bool(set(new_stop) - set(old_stop))
        counts["ready_before"] += not old_stop
        counts["ready_after"] += not new_stop
        counts.update("before " + reason for reason in old_stop)
        counts.update("after " + reason for reason in new_stop)
        before.append(len(old_boxes))
        after.append(len(new_boxes))
        if route is not None:
            gps = pose[:3, 3] + pose[:3, :3] @ np.array([2.178-2.389, -.125-.008, -1.622])
            yaw = math.atan2(pose[1, 0], pose[0, 0])
            speed = 0. if previous_pos is None else math.dist(gps[:2], previous_pos)/(stamp-previous_stamp)
            previous_pos, previous_stamp = gps[:2], stamp
            if counts["frames"] % 10 == 0 and not old_stop and not new_stop:
                for key, candidates in (("original", old_boxes), ("hybrid", new_boxes)):
                    planner = planners[key]
                    objects = []
                    for i, (x, y, z, length, width) in enumerate(candidates, 1):
                        station = planner.ref.project(x, y, None)[0]
                        if abs(z-planner.ref.at(station)[0][2]) <= 3.:
                            objects.append(Obstacle(x, y, max(length, 1.), max(width, .8), id=i))
                    result = planner.plan(*gps[:2], yaw, speed, objects, now=stamp)
                    plan_stops[key + " checked"] += 1
                    if result.stop:
                        plan_stops[key + " " + result.reason] += 1
                    planner_times[key].append(result.diagnostics["planning_ms"])
    return dict(session=name, **counts, boxes_median_original=float(np.median(before)),
                boxes_median_hybrid=float(np.median(after)), detector_p95_ms=float(np.percentile(timings, 95)),
                replay_lattice=dict(plan_stops),
                lattice_p95_ms={key:float(np.percentile(values,95)) for key,values in planner_times.items() if values})


def run(output):
    cone = list(capture(VALID/"classes_test.vvic1r9r"))
    road = list(dense_background())
    # Keep the true scan timestamps and use contiguous subsequences.
    route = json.loads((VALID/"drive_trial/map.8UXXeI/path.json").read_text())["points"]
    checks = [
        compare(cone, "stationary_cones"),
        compare(road[13:213], "campus_start", route),
        compare(road[1025:1095], "campus_incline"),
    ]
    output.write_text(json.dumps(checks, indent=2))
    print(json.dumps(checks, indent=2))


if __name__ == "__main__":
    run(Path(sys.argv[1]))
