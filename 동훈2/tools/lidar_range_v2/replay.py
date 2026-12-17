"""Compare two-scan recovery against the saved 4-class and v1 evaluations."""
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.optimize import linear_sum_assignment

from core import VALID, detect
from dataset import capture, legacy
from recover import eligible
from sparse import proposals
from isolated import Confirmation, isolated_returns
from detector import update_isolated

MODEL = VALID / "classes_model_02"
OLD_EVAL = VALID / "range_01"
FEATURES = VALID / "class_features_01"
TOLERANCE = np.array([.5, .65, 2.5])


def dense_background():
    """Read every aligned scan in the C6mjHj background segment."""
    logs = VALID.glob("drive_trial/map.*/lidar.log")
    log = next(p for p in logs if Path(p.open().readline().strip()).name == "live.C6mjHj")
    pose_file = VALID / "lidar_link/live.C6mjHj/objects.jsonl"
    poses = {m["stamp"]: np.array(m["pose"]) for m in map(json.loads, pose_file.open()) if "pose" in m}
    for path in sorted((log.parent / "clouds").glob("*.bin")):
        stamp_ns = int(path.stem)
        if stamp_ns in poses:
            yield path, poses[stamp_ns], []


def associate(centers, target_xy, labels):
    if not centers or not len(target_xy):
        return {}
    distance = np.linalg.norm(target_xy[:, None] - np.array(centers), axis=2)
    valid = distance < TOLERANCE[labels, None]
    valid &= valid.sum(0) == 1
    ii, jj = linear_sum_assignment(np.where(valid, distance, 1e5))
    return {i: j for i, j in zip(ii, jj) if valid[i, j]}


def scan_many(source, tag, rows, stats, features=None):
    tracker = Confirmation()
    first = {}
    for index, (path, pose, refs) in enumerate(source):
        raw = path.read_bytes()
        if features is not None:
            assert hashlib.sha256(raw).hexdigest() == features["hashes"][index]
        cloud = np.frombuffer(raw, "<f4").reshape(-1, 4)
        stats["frames"] += 1
        stamp = int(path.stem)
        # If the raw pass found nothing, even considering no existing
        # boxes, the duplicate check cannot change the result.
        if next(isolated_returns(cloud, ()), None) is None:
            tracker.update(stamp, [], pose)
            continue
        boxes = detect(cloud[:, :3], extended=True)
        rings = [box for box in proposals(cloud, boxes) if eligible(box)]
        candidates, confirmed = update_isolated(tracker, cloud, boxes + rings, stamp, pose)
        stats["first_hits"] += len(candidates)
        stats["confirmed"] += int(confirmed.sum())
        centers = [(pose @ [*box["xyz"], 1])[:2] for box in candidates]
        match = associate(centers, np.array([r[3] for r in refs]), np.array([r[2] for r in refs]))
        stats["unmatched_confirmed"] += int(confirmed.sum()) - sum(bool(confirmed[j]) for j in match.values())
        for i, j in match.items():
            if not confirmed[j]:
                first[tuple(refs[i][3])] = stamp
            wait = first.get(tuple(refs[i][3]))
            rows.append(dict(session=tag, stamp=stamp, x=centers[j][0], y=centers[j][1],
                             distance=refs[i][1], label=refs[i][2], target_x=refs[i][3][0],
                             target_y=refs[i][3][1], confirmed=bool(confirmed[j]),
                             wait_ms=(stamp-wait)/1e6 if wait is not None else None))


def run(out):
    start = time.monotonic()
    rows = []
    summaries = {}
    test = json.loads((MODEL / "report.json").read_text())["sessions"]["test"]
    for tag in test:
        stats = Counter()
        features = dict(np.load(FEATURES / f"{tag}.npz"))
        source = legacy(tag) if tag == "C6mjHj" else capture(VALID / tag)
        scan_many(source, tag, rows, stats, features)
        assert stats["frames"] == len(features["hashes"])
        summaries[tag] = dict(stats)
    stats = Counter()
    scan_many(dense_background(), "C6mjHj_full", [], stats)
    summaries["C6mjHj_full"] = dict(stats)
    print(summaries, flush=True)

    tag = "classes_test.vvic1r9r"
    before = json.loads((OLD_EVAL / "comparison.json").read_text())
    model_report = np.array(before["after"])
    raw = dict(np.load(FEATURES / f"{tag}.npz"))
    previous = json.loads((OLD_EVAL / "cache" / f"{tag}.json").read_text())
    v1 = raw["ok"].copy()
    for stamp in np.unique(raw["stamp"]):
        ix = np.flatnonzero(raw["stamp"] == stamp)
        candidates = [r["xy"] for r in previous if r["stamp"] == stamp and eligible(r["box"])]
        matches = associate(candidates, raw["xy"][ix], raw["y"][ix])
        for i in matches:
            v1[ix[i]] = True
    with_first_hits = v1.copy()
    confirmed = v1.copy()
    for row in rows:
        if row["session"] != tag:
            continue
        select = (raw["stamp"] == str(row["stamp"])) & (raw["r"] == row["distance"])
        select &= np.linalg.norm(raw["xy"] - [row["target_x"], row["target_y"]], axis=1) < 1e-5
        assert select.sum() == 1
        with_first_hits[select] = True
        if row["confirmed"]:
            confirmed[select] = True

    count_new = (confirmed & ~v1)
    model_report[0, 0] += count_new.sum()
    model_report[0, 4] -= count_new.sum()
    by_distance = {}
    for meters in (5, 10, 15, 20, 25):
        mask = raw["r"] == meters
        by_distance[meters] = dict(total=int(mask.sum()), original=int(raw["ok"][mask].sum()),
                                  prior=int(v1[mask].sum()), first_hits=int(with_first_hits[mask].sum()),
                                  confirmed=int(confirmed[mask].sum()))
        assert by_distance[meters]["prior"] == before["distance"][str(meters)]["boxes_after"]

    delay_first = []
    for target in {(r["target_x"], r["target_y"], r["session"]) for r in rows}:
        batches = [r for r in rows if (r["target_x"], r["target_y"], r["session"]) == target]
        for i, row in enumerate(batches):
            if row["confirmed"] and i and not batches[i-1]["confirmed"]:
                delay_first.append(row["wait_ms"])
    report = dict(distance=by_distance, original=before["before"], prior=before["after"],
                  confirmed_matrix=model_report.tolist(), sessions=summaries,
                  total_box_matched=int(confirmed.sum()), total_samples=len(confirmed),
                  first_confirmation_ms=delay_first, run_s=time.monotonic()-start)
    (out / "report.json").write_text(json.dumps(report, indent=2))
    with (out / "isolated_returns.csv").open("w") as file:
        if rows:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    run(Path(sys.argv[1]))
