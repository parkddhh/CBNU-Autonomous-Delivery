"""Offline comparison for the low planar false Vehicle at the LINK94 entry."""
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

from check_entry import config
from core import CLASSES, VALID, classify, descriptor
from entry import EntryLattice
from fusion import detect_named_candidates
from left_lattice import Obstacle
from lidar_range_v2.replay import dense_background
from semantic import flat_vehicle_candidate, select_named, to_map


def objects_from(mapped):
    return [
        Obstacle(x, y, max(length, 1.), max(width, .8), math.radians(yaw), id=i)
        for i, (_, (x, y, _), yaw, length, width, _) in enumerate(mapped, 1)
    ]


def run(out):
    model_path = VALID / "classes_model_02"
    model = cv2.ml.RTrees_load(str(model_path / "forest.xml"))
    validation = np.load(model_path / "validation.npz")
    features = validation["x"][validation["ok"]]
    expected = validation["y"][validation["ok"]]
    old, _ = classify(model, features)
    reject = np.array([flat_vehicle_candidate(CLASSES[i], f) for i, f in zip(old, features)])
    after = np.where(reject, 3, old)
    correct_old = [int(((expected == y) & (old == y)).sum()) for y in range(3)]
    correct_new = [int(((expected == y) & (after == y)).sum()) for y in range(3)]
    assert correct_old == correct_new

    records = [json.loads(s) for s in (VALID/"hybrid/preview.Zl2cn9/objects.jsonl").open()]
    live = records[-1]
    pose = np.asarray(live["pose"])
    path, recorded_pose, _ = min(dense_background(),key=lambda r:np.linalg.norm(r[1][:2,3]-pose[:2,3]))
    cloud = np.fromfile(path,"<f4").reshape(-1,4)
    boxes, _ = detect_named_candidates(cloud[:,:3])
    info = []
    before = []
    for box in boxes:
        features = np.asarray([descriptor(box,cloud)], np.float32)
        y, score = classify(model,np.nan_to_num(features))
        label = CLASSES[y[0]]
        if label != "Other":
            before.append(dict(label=label, score=float(score[0]), xyz=box["xyz"], size=box["size"], yaw=box["yaw"]))
        xyz = (recorded_pose @ [*box["xyz"],1])[:3]
        if np.linalg.norm(xyz[:2]-[7.12485,5.4134]) < .7 and label == "Vehicle":
            info.append(dict(position=xyz.tolist(),height=box["size"][2],score=float(score[0]),
                             rejected=bool(flat_vehicle_candidate(label,features[0]))))
    assert info and all(f["rejected"] for f in info)
    named = select_named(model,boxes,cloud)
    route = json.loads((out/"actual_route.json").read_text())["points"]
    ego = pose[:3,3]-pose[:3,:3]@[2.389,.008,1.622]
    gps = ego+pose[:3,:3]@[2.178,-.125,0.]
    yaw = math.atan2(pose[1,0],pose[0,0])
    live_objects = [Obstacle(x,y,max(l,1.),max(b,.8),math.radians(h),id=i)for i,x,y,h,l,b in live["envelopes"]]
    runs = {}
    for key, obstacles in (("latest_logged",live_objects),
                           ("archived_before",objects_from(to_map(before,recorded_pose))),
                           ("archived_after",objects_from(to_map(named,recorded_pose)))):
        planner = EntryLattice(route, config())
        planner.ego_center = tuple(ego[:2])
        result = planner.plan(*gps[:2], yaw, 0., obstacles)
        runs[key] = dict(state=result.state, reason=result.reason, stop=result.stop, speed_kmh=3.6*result.speed_mps)
    report = dict(correct_before=correct_old,correct_after=correct_new,
                  raw_scan=str(path),pose_distance_m=float(np.linalg.norm(recorded_pose[:2,3]-pose[:2,3])),
                  reproduced_false_vehicle=info,runs=runs)
    (out/"geometry_replay.json").write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    run(Path(sys.argv[1]))
