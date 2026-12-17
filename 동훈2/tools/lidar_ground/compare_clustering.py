"""Compare grid, DBSCAN, and Euclidean clustering on saved HDL32 captures."""

import argparse
from collections import defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

from core import CLASSES, FIELDS, VALID, classify, descriptor
from dataset import capture, legacy
from lidar_ground.geometry import SENSOR_HEIGHT_ABOVE_ROAD_M, detect, ground_heights
from lidar_hybrid.ground_support import far_pavement_mask


TUNE_SESSIONS = ("classes_train._za4ban0", "classes_train.4yv25cwy",
                 "ped_train.5ygttn90", "ped_train.v0cohq6y", "RGbtC2")
TUNE_CONFIGS = ((.16, 3), (.24, 2), (.24, 3), (.24, 4), (.32, 3))
TOLERANCES = np.array([.50, .65, 2.50])


def evaluate(args):
    cv2.setNumThreads(1)
    model_folder = VALID / "classes_model_02"
    model = cv2.ml.RTrees_load(str(model_folder / "forest.xml"))
    report = json.loads((model_folder / "report.json").read_text())
    configs = (None, *TUNE_CONFIGS) if args.split == "tune" else (None, (args.eps, args.min_samples))
    if getattr(args, 'euclidean_radius', None) is not None:
        configs += (args.euclidean_radius,)
    sessions = TUNE_SESSIONS if args.split == "tune" else report["sessions"]["test"]
    output = defaultdict(lambda: {"targets": [], "background": [], "timing": []})
    frame_number = 0
    for session in sessions:
        stored = np.load(VALID / "class_features_01" / (session + ".npz"))
        background = "." not in session
        reader = legacy(session) if background else capture(VALID / session)
        for index, (path, pose, refs) in enumerate(reader):
            if args.split == "tune" and index % 4:
                continue
            raw = path.read_bytes()
            if hashlib.sha256(raw).hexdigest() != stored["hashes"][index]:
                raise ValueError(f"Saved input changed: {path}")
            cloud = np.frombuffer(raw, "<f4").reshape(-1, 4)
            xyz = cloud[:, :3]
            before = time.perf_counter()
            prepared = ground_heights(xyz, 27)
            prepared[1][far_pavement_mask(*prepared)] = 0.
            ground_ms = (time.perf_counter() - before) * 1000
            offset = frame_number % len(configs)
            frame_number += 1
            for config in configs[offset:] + configs[:offset]:
                started = time.perf_counter()
                radius = config if isinstance(config, float) else None
                boxes = detect(xyz, extended=True, maximum_height=SENSOR_HEIGHT_ABOVE_ROAD_M,
                               prepared=prepared, dbscan=config if radius is None else None, euclidean_radius=radius)
                features = np.nan_to_num(np.asarray([descriptor(box, cloud) for box in boxes],
                                                    dtype=np.float32).reshape(-1, len(FIELDS)))
                prediction, _ = classify(model, features)
                model_ms = (time.perf_counter() - started) * 1000
                if radius is not None:
                    key = f'euclidean={radius:g}'
                else:
                    key = 'grid' if config is None else f'eps={config[0]:g},min_samples={config[1]}'
                rows = output[key]
                rows["timing"].append(ground_ms + model_ms)
                centers = np.asarray([(pose @ [*box["xyz"], 1])[:2] for box in boxes]).reshape(-1, 2)
                if background:
                    eligible = np.ones(len(boxes), dtype=bool)
                    if len(refs):
                        eligible = (np.linalg.norm(centers[:, None] - np.asarray(refs)[None, :], axis=2) >= 5.).all(axis=1)
                    rows["background"].append((int(eligible.sum()), int((eligible & (prediction < 3)).sum())))
                    continue
                labels = np.asarray([ref[2] for ref in refs], dtype=int)
                targets = np.asarray([ref[3] for ref in refs]).reshape(-1, 2)
                distance = np.linalg.norm(targets[:, None] - centers[None, :], axis=2)
                valid = distance < TOLERANCES[labels, None]
                valid &= valid.sum(axis=0) == 1
                target_ids, box_ids = linear_sum_assignment(np.where(valid, distance, 1e5))
                match = {i: j for i, j in zip(target_ids, box_ids) if valid[i, j]}
                for i, (_, meters, label, _) in enumerate(refs):
                    j = match.get(i)
                    rows["targets"].append(dict(session=session, stamp=path.stem, target=i,
                                                distance_m=meters, label=CLASSES[label],
                                                predicted=CLASSES[int(prediction[j])] if j is not None else "missed",
                                                error_m=float(distance[i, j]) if j is not None else None))
        print(f"{args.split}: {session} done ({frame_number} frames)", flush=True)
    return output, frame_number


def summarize(result, grid_targets):
    paired = {(r["session"], r["stamp"], r["target"]): r for r in grid_targets if r["error_m"] is not None}
    groups = {}
    for label in CLASSES[:3]:
        rows = [r for r in result["targets"] if r["label"] == label]
        hits = [r for r in rows if r["error_m"] is not None]
        pairs = [(r["error_m"], paired[key]["error_m"]) for r in hits
                 if (key := (r["session"], r["stamp"], r["target"])) in paired]
        errors = [r["error_m"] for r in hits]
        distance = {str(d): [sum(r["error_m"] is not None for r in rows if r["distance_m"] == d),
                             sum(r["distance_m"] == d for r in rows)]
                    for d in sorted({r["distance_m"] for r in rows})}
        groups[label] = dict(total=len(rows), detected=len(hits), correctly_classified=sum(r["predicted"] == label for r in rows),
                             center_error_median_m=float(np.median(errors)) if errors else None,
                             paired_frames=len(pairs),
                             paired_error_median_m=np.median(pairs, axis=0).tolist() if pairs else None,
                             detected_by_distance_m=distance)
    background = result["background"]
    return dict(classes=groups, background_frames=len(background),
                background_boxes=sum(r[0] for r in background),
                background_named=sum(r[1] for r in background),
                frame_processing_median_ms=float(np.median(result["timing"])),
                frame_processing_p95_ms=float(np.percentile(result["timing"], 95)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("split", choices=("tune", "validation"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--eps", type=float, default=.24)
    parser.add_argument("--min-samples", type=int, default=3)
    parser.add_argument('--euclidean-radius', type=float)
    args = parser.parse_args()
    if args.euclidean_radius is not None and (not math.isfinite(args.euclidean_radius) or args.euclidean_radius <= 0.):
        parser.error('--euclidean-radius must be finite and positive')
    results, count = evaluate(args)
    scores = {name: summarize(result, results["grid"]["targets"]) for name, result in results.items()}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / (args.split + ".json")).write_text(json.dumps(dict(frames=count, settings=scores), indent=2) + "\n")
    with (args.output / (args.split + "_targets.csv")).open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["method", "session", "stamp", "target", "distance_m",
                                                   "label", "predicted", "error_m"])
        writer.writeheader()
        for method, result in results.items():
            writer.writerows(dict(method=method, **row) for row in result["targets"])
