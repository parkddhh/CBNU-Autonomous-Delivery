"""Trace baseline losses using the recorded cone placements and organized scans."""
from pathlib import Path
import csv
import json
import sys
from collections import Counter
import numpy as np
import cv2
from dataset import capture, VALID
from detect import candidates, ROI

TAG = "classes_test.vvic1r9r"


def scan(path):
    return np.fromfile(path, "<f4").reshape(-1, 4)[:, :3]


def components(points):
    cells = np.floor((points[:, :2] - [ROI[0], -27]) / .08).astype(int)
    grid = np.zeros((526, 676), np.uint8)
    grid[tuple(cells.T)] = 1
    labels = cv2.connectedComponents(cv2.dilate(grid, np.ones((3, 3), np.uint8)))[1]
    return labels[tuple(cells.T)]


def first_gate(points, heights):
    if len(points) < 2:
        return "minimum_count"
    top = heights.max()
    if top < .29 or heights.min() > .85:
        return "cluster_height"
    _, size, _ = cv2.minAreaRect(points[:, :2].copy())
    length, width = sorted(size, reverse=True)
    distance = np.linalg.norm(points[:, :2].mean(0))
    sparse = distance >= 12 and len(points) < 5
    if sparse:
        if len(points) < (3 if distance < 18 else 2):
            return "minimum_count"
        if not .30 <= top <= .95:
            return "sparse_height"
        if not .035 <= length <= .48:
            return "sparse_size"
    elif len(points) < 5:
        return "minimum_count"
    if length > 7.5 or width > 3.3 or (length < .07 and not sparse):
        return "box_size"
    return "center_outside_match"


def audit(out):
    folder = VALID / TAG
    baseline = np.load(VALID / "class_features_01" / (TAG + ".npz"))
    manifest = json.loads((folder / "sync.json").read_text())["manifest"]
    stamps = json.loads((folder / "sync.json").read_text())["scans"]
    groups = [set(str(s) for s in stamps[a:b]) for a, b, *_ in manifest]
    samples = np.stack([scan(folder / (min(g) + ".bin")) for g in groups])
    # Stationary ego and identical scan layout. Compare the same azimuth/beam
    # in other placements. A nearer return is an attribution proxy only.
    backgrounds = [np.nanmedian(np.linalg.norm(np.delete(samples, k, axis=0), axis=2), axis=0)
                   for k in range(len(samples))]
    rows = []
    for path, pose, refs in capture(folder):
        group = next(k for k, g in enumerate(groups) if path.stem in g)
        xyz = scan(path)
        points, heights = candidates(xyz, lateral=27)
        ids = components(points)
        candidate_indices = {p.tobytes(): i for i, p in enumerate(points)}
        world_xy = xyz @ pose[:2, :3].T + pose[:2, 3]
        ray_range = np.linalg.norm(xyz, axis=1)
        frame = np.flatnonzero(baseline["stamp"] == path.stem)
        for i, (_, distance, _, xy) in zip(frame, refs, strict=True):
            assert distance == baseline["r"][i] and np.allclose(xy, baseline["xy"][i])
            near = np.linalg.norm(world_xy - xy, axis=1) <= .55
            rays = xyz[near & (backgrounds[group] - ray_range > .05)]
            keep = [candidate_indices[p.tobytes()] for p in rays if p.tobytes() in candidate_indices]
            if baseline["ok"][i]:
                cause = "matched"
            elif not len(rays):
                cause = "no_attributable_return"
            elif not keep:
                roi = ((rays[:, 0] >= ROI[0]) & (rays[:, 0] < ROI[1]) &
                       (rays[:, 1] >= -27) & (rays[:, 1] < 27) &
                       (rays[:, 2] > -5) & (rays[:, 2] < 2.5))
                cause = "ground_filter" if np.any(roi) else "roi"
            else:
                member_counts = Counter(ids[keep])
                selected = ids == member_counts.most_common(1)[0][0]
                cause = first_gate(points[selected], heights[selected])
            rows.append(dict(stamp=path.stem, distance=distance, raw_support=len(rays),
                             ground_survivors=len(keep), cause=cause))
    assert len(rows) == 350
    with (out / "stages.csv").open("w") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for distance in (5, 10, 15, 20, 25):
        print(distance, dict(Counter(r["cause"] for r in rows if r["distance"] == distance)))


if __name__ == "__main__":
    audit(Path(sys.argv[1]))
