"""Recheck the fixed validation set and additional background recordings."""
import csv
import hashlib
import json
from pathlib import Path
import sys
from collections import Counter

import numpy as np

from core import VALID, detect
from dataset import capture, legacy
from lidar_range_v2.replay import associate, dense_background
from first_detection import evaluate_isolated
from isolated import Confirmation, isolated_returns
from recover import eligible
from sparse import proposals

CONE_TEST = "classes_test.vvic1r9r"
OLD = VALID / "range_02"
OLD_CACHE = VALID / "range_01/cache"


def archived_scans(tag):
    log = next(p for p in VALID.glob("drive_trial/map.*/lidar.log")
               if Path(p.open().readline().strip()).name == "live." + tag)
    poses = {}
    with (VALID / "lidar_link" / ("live." + tag) / "objects.jsonl").open() as file:
        for row in map(json.loads, file):
            if "pose" in row:
                poses[int(row["stamp"])] = np.array(row["pose"])
    for path in sorted((log.parent / "clouds").glob("*.bin")):
        if int(path.stem) in poses:
            yield path, poses[int(path.stem)], []


def scan(tag, source, rows, hashes=None):
    stats = Counter(frames=0, isolated=0, first_frame_only=0, previous_two_scan=0, unmatched_new=0)
    tracker = Confirmation()
    for index, (path, pose, refs) in enumerate(source):
        raw = path.read_bytes()
        if hashes is not None:
            assert hashlib.sha256(raw).hexdigest() == hashes[index]
        cloud = np.frombuffer(raw, "<f4").reshape(-1, 4)
        stamp = int(path.stem)
        stats["frames"] += 1
        if next(isolated_returns(cloud, ()), None) is None:
            tracker.update(stamp, [], pose)
            continue
        boxes = detect(cloud[:, :3], extended=True)
        boxes += [box for box in proposals(cloud, boxes) if eligible(box)]
        candidates, immediate, temporal = evaluate_isolated(cloud, boxes, tracker, stamp, pose)
        stats["isolated"] += len(candidates)
        stats["previous_two_scan"] += int(temporal.sum())
        first_only = immediate & ~temporal
        stats["first_frame_only"] += int(first_only.sum())
        positions = [(pose @ [*box["xyz"], 1])[:2] for box in candidates]
        matches = associate(positions, np.array([r[3] for r in refs]), np.array([r[2] for r in refs]))
        for i, j in matches.items():
            if immediate[j] or temporal[j]:
                rows.append(dict(session=tag, stamp=stamp, distance=refs[i][1], label=refs[i][2],
                                 target_x=refs[i][3][0], target_y=refs[i][3][1],
                                 x=positions[j][0], y=positions[j][1],
                                 added_on_first_scan=bool(first_only[j])))
        stats["unmatched_new"] += int(first_only.sum()) - sum(bool(first_only[j]) for j in matches.values())
    if hashes is not None:
        assert stats["frames"] == len(hashes)
    print(tag, dict(stats), flush=True)
    return dict(stats)


def run(out):
    model_report = json.loads((VALID / "classes_model_02/report.json").read_text())
    previous = json.loads((OLD / "report.json").read_text())
    rows, stats = [], {}
    for tag in model_report["sessions"]["test"]:
        data = np.load(VALID / "class_features_01" / (tag + ".npz"))
        source = legacy(tag) if tag == "C6mjHj" else capture(VALID / tag)
        stats[tag] = scan(tag, source, rows, data["hashes"])
    stats["C6mjHj_full"] = scan("C6mjHj_full", dense_background(), rows)
    for tag in ("1AcF9I", "Cq8uCw", "DPI8Fz"):
        stats[tag] = scan(tag, archived_scans(tag), rows)
    assert not any(key != CONE_TEST and value["previous_two_scan"] for key, value in stats.items())

    raw = np.load(VALID / "class_features_01" / (CONE_TEST + ".npz"))
    accepted = raw["ok"].copy()
    rings = json.loads((OLD_CACHE / (CONE_TEST + ".json")).read_text())
    for stamp in np.unique(raw["stamp"]):
        indexes = np.flatnonzero(raw["stamp"] == stamp)
        xy = [r["xy"] for r in rings if r["stamp"] == stamp and eligible(r["box"])]
        for i in associate(xy, raw["xy"][indexes], raw["y"][indexes]):
            accepted[indexes[i]] = True
    earlier = accepted.copy()
    for row in rows:
        if row["session"] != CONE_TEST:
            continue
        chosen = (raw["stamp"] == str(row["stamp"])) & (raw["r"] == row["distance"])
        chosen &= np.linalg.norm(raw["xy"] - [row["target_x"], row["target_y"]], axis=1) < 1e-5
        assert chosen.sum() == 1
        accepted[chosen] = True
        if not row["added_on_first_scan"]:
            earlier[chosen] = True
    added = accepted & ~earlier
    distance = {}
    for meters in (5, 10, 15, 20, 25):
        mask = raw["r"] == meters
        assert int(earlier[mask].sum()) == previous["distance"][str(meters)]["confirmed"]
        distance[meters] = dict(samples=int(mask.sum()), before=int(earlier[mask].sum()), after=int(accepted[mask].sum()))
    matrix = np.array(previous["confirmed_matrix"])
    matrix[0, 0] += added.sum()
    matrix[0, 4] -= added.sum()
    result = dict(distance=distance, sessions=stats, before=previous["confirmed_matrix"],
                  after=matrix.tolist(), boxes_matched=int(accepted.sum()), boxes_total=len(accepted))
    (out / "report.json").write_text(json.dumps(result, indent=2))
    with (out / "isolated_returns.csv").open("w") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    run(Path(sys.argv[1]))
