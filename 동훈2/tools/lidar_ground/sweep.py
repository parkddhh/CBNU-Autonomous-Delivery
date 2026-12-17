"""Replay the frozen four-class validation split with different ground cutoffs."""
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.stats import wasserstein_distance

from core import CLASSES, FIELDS, VALID, classify, descriptor
from dataset import capture, legacy
from first_detection import evaluate_isolated
from geometry import detect, ground_heights
from isolated import Confirmation
from lidar_range_v2.replay import dense_background
from recover import eligible
from sparse import proposals

CUTOFF_CM = (5, 10, 15, 17, 20, 25, 30)
CONE = "classes_test.vvic1r9r"
FIXED_BACKGROUND = "C6mjHj"
MODEL = VALID / "classes_model_02"
CACHE = VALID / "class_features_01"


def associate(refs, centers, tolerances, reject_ambiguous=True):
    if not len(refs) or not len(centers):
        return {}
    distance = np.linalg.norm(refs[:, None] - centers[None, :], axis=2)
    valid = distance < tolerances[:, None]
    if reject_ambiguous:
        valid &= valid.sum(0) == 1
    ii, jj = linear_sum_assignment(np.where(valid, distance, 1e5))
    return {i: j for i, j in zip(ii, jj) if valid[i, j]}


def positions(boxes, pose):
    return np.asarray([(pose @ [*box["xyz"], 1])[:2] for box in boxes]).reshape(-1, 2)


def save_csv(path, rows):
    if rows:
        with path.open("w") as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def cone_proxy(folder):
    meta = json.loads((folder / "sync.json").read_text())
    groups = [{str(s) for s in meta["scans"][a:b]} for a, b, *_ in meta["manifest"]]
    scans = np.stack([np.fromfile(folder / (min(group)+".bin"), "<f4").reshape(-1, 4)[:, :3]
                      for group in groups])
    ranges = np.linalg.norm(scans, axis=2)
    other = [np.nanmedian(np.delete(ranges, k, axis=0), axis=0) for k in range(len(groups))]
    return {stamp: other[k] for k, group in enumerate(groups) for stamp in group}


def dataset_frames(report):
    """Use the original held-out frames and add recorded high-inclination frames."""
    for tag in report["sessions"]["test"]:
        data = np.load(CACHE / (tag + ".npz"))
        reader = legacy(tag) if tag == FIXED_BACKGROUND else capture(VALID/tag)
        for index, (path, pose, refs) in enumerate(reader):
            yield tag, path, pose, refs, str(data["hashes"][index])
        assert index + 1 == len(data["hashes"])
    original_paths = {p for p, *_ in legacy(FIXED_BACKGROUND)}
    sloped = [(p, pose) for p, pose, _ in dense_background()
              if p not in original_paths and pose[2, 2] < np.cos(np.deg2rad(3.))]
    for index in np.linspace(0, len(sloped)-1, min(24, len(sloped)), dtype=int):
        p, pose = sloped[index]
        yield "C6mjHj_inclined", p, pose, [], None


def feature_summary(rows, report):
    training = defaultdict(list)
    for tag in report["sessions"]["train"]:
        path = CACHE / (tag + ".npz")
        if not path.exists():
            continue
        data = np.load(path)
        for i in range(3):
            take = (data["y"] == i) & data["ok"]
            training[i].extend(data["x"][take])
    result = []
    for cutoff in CUTOFF_CM:
        for i in range(3):
            baseline = {r["key"]:r["x"] for r in rows if r["cutoff_cm"]==17 and r["actual"]==i and r["x"] is not None}
            current = {r["key"]:r["x"] for r in rows if r["cutoff_cm"]==cutoff and r["actual"]==i and r["x"] is not None}
            common = sorted(baseline.keys() & current.keys())
            before = np.asarray([baseline[k] for k in common])
            after = np.asarray([current[k] for k in common])
            train = np.asarray(training[i])
            for col, name in enumerate(FIELDS):
                size = np.ptp(np.percentile(train[:, col], [25, 75]))
                q0, m0, q1 = np.percentile(before[:, col], [25, 50, 75])
                a0, m1, a1 = np.percentile(after[:, col], [25, 50, 75])
                result.append(dict(cutoff_cm=cutoff, label=CLASSES[i], feature=name, paired=len(common),
                                   median_17=m0, iqr_17=q1-q0, median=m1, iqr=a1-a0,
                                   median_abs_change=float(np.median(abs(after[:, col]-before[:, col]))),
                                   changed_fraction=float(np.mean(abs(after[:, col]-before[:, col])>1e-5)),
                                   train_iqr=float(size),
                                   w1_to_train=float(wasserstein_distance(train[:,col],after[:,col])),
                                   w1_17_to_train=float(wasserstein_distance(train[:,col],before[:,col])),
                                   w1_change_vs_17=float(wasserstein_distance(before[:, col], after[:, col]))))
    return result


def sweep(out):
    report = json.loads((MODEL/"report.json").read_text())
    model = cv2.ml.RTrees_load(str(MODEL/"forest.xml"))
    stored = np.load(MODEL/"validation.npz")
    fixed_xy = {tuple(xy) for xy in stored["xy"][stored["y"] == 3]}
    bg = np.load(CACHE/(FIXED_BACKGROUND+".npz"))
    fixed = defaultdict(list)
    for stamp, xy in zip(bg["stamp"], bg["xy"], strict=True):
        if tuple(xy) in fixed_xy:
            fixed[stamp].append(xy)
    assert sum(map(len,fixed.values()))==136
    proxy = cone_proxy(VALID/CONE)
    rows, background, times, rays = [], [], [], []
    trackers = defaultdict(Confirmation)
    count = 0
    for tag, path, pose, refs, check_hash in dataset_frames(report):
        raw = path.read_bytes()
        if check_hash is not None:
            assert hashlib.sha256(raw).hexdigest()==check_hash
        cloud = np.frombuffer(raw,"<f4").reshape(-1,4)
        xyz = cloud[:,:3]
        tilt = float(np.degrees(np.arccos(np.clip(pose[2,2],-1.,1.))))
        start = time.perf_counter()
        prepared = ground_heights(xyz,27)
        ground_ms = (time.perf_counter()-start)*1000
        labels = np.asarray([ref[2] for ref in refs],dtype=int)
        ref_xy = np.asarray([ref[3] for ref in refs]).reshape(-1,2)
        tol = np.array([.5,.65,2.5])[labels]
        if tag == CONE:
            world = xyz @ pose[:2,:3].T + pose[:2,3]
            ranges = np.linalg.norm(xyz,axis=1)
            foreground = proxy[path.stem]-ranges > .05
            support = {v.tobytes():h for v,h in zip(*prepared)}
            raw_support = [xyz[foreground & (np.linalg.norm(world-xy,axis=1)<=.55)] for xy in ref_xy]
            heights = [np.asarray([support.get(v.tobytes(),np.nan) for v in group]) for group in raw_support]
        # Rotate execution order to reduce systematic timing bias.
        shift = count % len(CUTOFF_CM)
        for cm in CUTOFF_CM[shift:]+CUTOFF_CM[:shift]:
            cutoff = cm / 100
            tick = time.perf_counter()
            boxes = detect(xyz, extended=True, minimum_height=cutoff, prepared=prepared)
            features = np.nan_to_num(np.asarray([descriptor(b,cloud) for b in boxes],np.float32).reshape(-1,len(FIELDS)))
            pred, _ = classify(model,features)
            ms = ground_ms+(time.perf_counter()-tick)*1000
            tick = time.perf_counter()
            rings = [box for box in proposals(cloud,boxes) if eligible(box)]
            single, instant, repeat = evaluate_isolated(cloud,boxes+rings,trackers[tag,cm],int(path.stem),pose)
            extras = rings+[box for box,ok in zip(single,instant|repeat,strict=True) if ok]
            extra_ms = (time.perf_counter()-tick)*1000
            times.append(dict(cm=cm, session=tag, stamp=path.stem, ground_ms=ground_ms,
                              model_path_ms=ms, with_range_recovery_ms=ms+extra_ms))
            centers = positions(boxes,pose)
            match = associate(ref_xy,centers,tol)
            missing = [i for i in range(len(refs)) if i not in match]
            recovery = associate(ref_xy[missing],positions(extras,pose),tol[missing])
            for i, (_,distance,label,_) in enumerate(refs):
                j = match.get(i)
                prediction = int(pred[j]) if j is not None else 4
                combined = 0 if i in [missing[k] for k in recovery] else prediction
                rows.append(dict(cutoff_cm=cm, key=(tag,path.stem,i), session=tag, stamp=path.stem,
                                 meters=distance, actual=label, predicted=prediction, with_recovery=combined,
                                 x=features[j] if j is not None else None))
                if tag == CONE:
                    h = heights[i]
                    rays.append(dict(cutoff_cm=cm, stamp=path.stem, meters=distance, raw_proxy_count=len(h),
                                     passed=int(((h>cutoff)&(h<3.25)).sum()),
                                     low_retained_for_review=int(((h>=.05)&(h<=cutoff)).sum())))
            if tag.startswith(FIXED_BACKGROUND):
                reference = np.asarray(fixed[path.stem]).reshape(-1,2) if tag==FIXED_BACKGROUND else np.empty((0,2))
                matched = associate(reference,centers,np.full(len(reference),.75),reject_ambiguous=False)
                counts = Counter(int(p) for p in pred)
                other_match = Counter(int(pred[j]) for j in matched.values())
                background.append(dict(cutoff_cm=cm, session=tag, stamp=path.stem, tilt_deg=tilt,
                                       boxes=len(boxes), cone=counts[0], ped=counts[1], vehicle=counts[2],
                                       other=counts[3], recovery_extras=len(extras),
                                       fixed_other_total=len(reference), fixed_other_matched=len(matched),
                                       fixed_other_as_cone=other_match[0],fixed_other_as_ped=other_match[1],
                                       fixed_other_as_vehicle=other_match[2],
                                       raw_above_5cm_below_cut=int(((prepared[1]>=.05)&(prepared[1]<=cutoff)).sum())))
        count += 1
        if count % 50 == 0:
            print(count, "frames", flush=True)

    rows17=[r for r in rows if r["cutoff_cm"]==17]
    scored = np.zeros((3,5),int)
    np.add.at(scored,([r["actual"] for r in rows17],[r["predicted"] for r in rows17]),1)
    assert np.array_equal(scored,report["actual_rows_prediction_columns_plus_missed"][:3])
    other17=[r for r in background if r["cutoff_cm"]==17 and r["session"]==FIXED_BACKGROUND]
    assert sum(r["fixed_other_total"] for r in other17)==136
    assert sum(r["fixed_other_as_ped"] for r in other17)==27

    save_csv(out/"features.csv",feature_summary(rows,report))
    save_csv(out/"background.csv",background)
    save_csv(out/"timing.csv",times)
    save_csv(out/"cone_returns.csv",rays)
    save_csv(out/"target_predictions.csv",[{k:v for k,v in r.items() if k not in ("x","key")} for r in rows])
    print("baseline reproduced",scored.tolist(),flush=True)


if __name__=="__main__":
    sweep(Path(sys.argv[1]))
