"""Replay held-out HDL32 captures at 8, 4 and 2 cm with a fixed 24 cm neighbourhood."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from collections import defaultdict

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"
sys.path[:0] = [
    str(TOOLS), str(TOOLS / "lidar_ground"), str(TOOLS / "lidar_classes"),
    str(TOOLS / "lidar_hybrid"), str(TOOLS / "lidar_link"),
]

from compare_clustering import VALID, CLASSES, TOLERANCES, capture, legacy, summarize
from lidar_ground import geometry
from lidar_hybrid.ground_support import far_pavement_mask
from core import FIELDS, classify, descriptor
from scipy.optimize import linear_sum_assignment
from time import perf_counter


def detector_at(resolution):
    if resolution == .08:
        return geometry.detect
    path = Path(geometry.__file__)
    source = path.read_text()
    changes = (
        ("CLUSTER_CELL_M = .08", f"CLUSTER_CELL_M = {resolution}"),
        ("width = 25 * lateral + 1", "width = round(2 * lateral / CLUSTER_CELL_M) + 1"),
        ("grid=np.zeros((526,width),np.uint8)",
         "grid=np.zeros((round((ROI[1] - ROI[0]) / CLUSTER_CELL_M) + 1, width),np.uint8)"),
        ("mask=cv2.dilate(grid,np.ones((3,3),np.uint8))",
         f"mask=cv2.dilate(grid,np.ones(({round(.24 / resolution)},) * 2, np.uint8))"),
    )
    for old, new in changes:
        if source.count(old) != 1:
            raise ValueError(f"Could not isolate setting {old!r}")
        source = source.replace(old, new)
    module = {"__name__": f"geometry_{resolution}"}
    exec(compile(source, str(path), "exec"), module)
    return module["detect"]


def check_neighbourhood(detectors):
    for size in detectors:
        reach = round(.24 / size)
        for separation, connected in ((reach, True), (reach + 1, False)):
            mask = np.zeros((50, 50), np.uint8)
            mask[20, 20] = mask[20 + separation, 20 + separation] = 1
            _, labels = cv2.connectedComponents(cv2.dilate(mask, np.ones((reach, reach), np.uint8)),
                                               connectivity=8)
            assert bool(labels[20, 20] == labels[20 + separation, 20 + separation]) == connected


def main(output):
    cv2.setNumThreads(1)
    sizes = (.08, .04, .02)
    detectors = {size: detector_at(size) for size in sizes}
    check_neighbourhood(detectors)
    model_folder = VALID / "classes_model_02"
    model = cv2.ml.RTrees_load(str(model_folder / "forest.xml"))
    sessions = json.loads((model_folder / "report.json").read_text())["sessions"]["test"]
    results = {size: defaultdict(list) for size in sizes}
    count = 0
    for session in sessions:
        background = "." not in session
        reader = legacy(session) if background else capture(VALID / session)
        with np.load(VALID / "class_features_01" / f"{session}.npz") as stored:
            hashes = stored["hashes"]
        for index, (path, pose, refs) in enumerate(reader):
            raw = path.read_bytes()
            if hashlib.sha256(raw).hexdigest() != hashes[index]:
                raise ValueError(f"Saved input changed: {path}")
            cloud = np.frombuffer(raw, "<f4").reshape(-1, 4)
            xyz = cloud[:, :3]
            start = perf_counter()
            prepared = geometry.ground_heights(xyz, 27)
            prepared[1][far_pavement_mask(*prepared)] = 0.
            ground_ms = (perf_counter() - start) * 1000.
            offset = count % len(sizes)
            count += 1
            for size in sizes[offset:] + sizes[:offset]:
                rows = results[size]
                start = perf_counter()
                boxes = detectors[size](xyz, extended=True, maximum_height=geometry.SENSOR_HEIGHT_ABOVE_ROAD_M,
                                        prepared=prepared)
                detected_at = perf_counter()
                features = np.nan_to_num(np.asarray([descriptor(box, cloud) for box in boxes],
                                                    dtype=np.float32).reshape(-1, len(FIELDS)))
                prediction, _ = classify(model, features)
                rows["timing"].append(ground_ms + (perf_counter() - start) * 1000.)
                rows["box_timing"].append((detected_at - start) * 1000.)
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
                    matched = match.get(i)
                    rows["targets"].append(dict(
                        session=session, stamp=path.stem, target=i, distance_m=meters, label=CLASSES[label],
                        predicted=CLASSES[int(prediction[matched])] if matched is not None else "missed",
                        error_m=float(distance[i, matched]) if matched is not None else None,
                    ))
        print(f"{session}: {count} frames processed", flush=True)

    summary = {}
    for size, rows in results.items():
        key = f"{round(size * 100)} cm"
        summary[key] = dict(
            **summarize(rows, results[.08]["targets"]),
            detection_and_box_median_ms=float(np.median(rows["box_timing"])),
            dilation_cells=round(.24 / size),
        )
    (output / "result.json").write_text(json.dumps(dict(frames=count, held_out_sessions=sessions,
                                                        neighbourhood_m=.24, settings=summary), indent=2) + "\n")
    with (output / "targets.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["grid_m", "session", "stamp", "target", "distance_m",
                                                    "label", "predicted", "error_m"])
        writer.writeheader()
        for size, rows in results.items():
            writer.writerows(dict(grid_m=size, **row) for row in rows["targets"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    main(parser.parse_args().output)
