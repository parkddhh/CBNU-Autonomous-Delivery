"""Offline reset and current footprint regression for the hybrid profile."""
import json
from pathlib import Path

import numpy as np

from check_entry import config
from entry import EntryLattice
from left_lattice import Obstacle
from measured_occupancy import MeasuredOccupancy

ROOT = Path(__file__).resolve().parents[2]


def main():
    ground = [2**32-1] * 60
    pose = np.eye(4)
    evidence = {"ground":ground, "columns":[[-8., 0., .2]]}
    fresh = {"ground":ground, "columns":[[5., 4., .2]]}
    tracker = MeasuredOccupancy()
    for t in (1.,1.108,1.216):
        tracker.update(t,pose,evidence,0)
    cells_before = set(tracker.cells)
    pose = pose.copy()
    pose[0,3] = -3.47
    boxes, stop = tracker.update(1.324,pose,fresh,0)
    assert set(tracker.cells).isdisjoint(cells_before)
    assert "pose discontinuity" in stop and "waiting for continuous scans" in stop and boxes
    _, stop = tracker.update(1.432,pose,fresh,0)
    assert "waiting for continuous scans" in stop
    _, stop = tracker.update(1.540,pose,fresh,0)
    assert not stop
    new_cells = set(tracker.cells)
    _, stop = tracker.update(1.9,pose,{"ground":ground,"columns":[]},1)
    assert "waiting for continuous scans" in stop and set(tracker.cells)==new_cells

    route = json.loads((ROOT/"validation/hybrid_05/actual_route.json").read_text())["points"]
    planner = EntryLattice(route,config())
    point, yaw = planner.ref.at(2.)
    x,y=planner.body_center(*point[:2],yaw)
    planner.ego_center = (x+.05,y)
    result = planner.plan(*point[:2],yaw,0.,[Obstacle(x+.05,y,.9,.9,id=41)])
    assert result.stop and "object=41" in result.reason
    print("Pose reset discards pre-reset occupancy, re-arms only on three scans, "
          "keeps ordinary occlusion history, and still stops for a blocked body.")


if __name__=="__main__":
    main()
