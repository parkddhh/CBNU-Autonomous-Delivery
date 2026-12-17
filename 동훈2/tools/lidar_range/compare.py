"""Measure changes against the exact validation rows from the four-class model."""
import csv
import json
from collections import Counter
from pathlib import Path
import numpy as np
import cv2
from scipy.optimize import linear_sum_assignment
from core import CLASSES, FIELDS, VALID, classify
from recover import eligible

BASE = VALID / "classes_model_02"
CACHE = VALID / "class_features_01"
TOLERANCE = np.array([.5, .65, 2.5])

def evaluate(root):
    report = json.loads((BASE / "report.json").read_text())
    stored = np.load(BASE / "validation.npz")
    model = cv2.ml.RTrees_load(str(BASE / "forest.xml"))
    truth, before = stored["y"], stored["pred"]
    after = before.copy()
    offset = 0
    session_counts = {}
    for tag in report["sessions"]["test"]:
        proposals = json.loads((root / "cache" / (tag+".json")).read_text())
        stats = Counter(raw_candidates=len(proposals))
        data = np.load(CACHE / (tag + ".npz"))
        # The validation split kept only geographically separated Other
        # rows. Those rows keep the same class and features by construction.
        if np.all(data["y"] == 3):
            size = int((truth == 3).sum())
            assert (truth[offset:offset+size] == 3).all()
            stats["unknown_background_additions"] = sum(eligible(v["box"]) for v in proposals)
            offset += size
            session_counts[tag] = dict(stats)
            continue
        sl = slice(offset, offset+len(data["y"]))
        assert np.array_equal(truth[sl], data["y"])
        assert np.array_equal(stored["xy"][sl], data["xy"])
        assert np.array_equal(stored["x"][sl], data["x"])
        for stamp in np.unique(data["stamp"]):
            selected = [r for r in proposals if r["stamp"] == stamp and eligible(r["box"])]
            if not selected:
                continue
            ids = np.flatnonzero(data["stamp"] == stamp)
            distance = np.linalg.norm(data["xy"][ids, None] - np.array([r["xy"] for r in selected]), axis=2)
            valid = distance < TOLERANCE[data["y"][ids], None]
            valid &= valid.sum(0) == 1
            ii, jj = linear_sum_assignment(np.where(valid, distance, 1e5))
            paired = [(ids[i], j) for i, j in zip(ii, jj) if valid[i, j]]
            stats["unmatched_additions"] += len(selected)-len(paired)
            for i, j in paired:
                if before[offset+i] == 4:
                    after[offset+i] = 0
                    stats["recovered"] += 1
                else:
                    stats["duplicate_additions"] += 1
        offset += len(data["y"])
        session_counts[tag] = dict(stats)
    assert offset == len(truth)
    def matrix(predictions):
        matrix = np.zeros((4, 5), int)
        np.add.at(matrix, (truth, predictions), 1)
        return matrix
    baseline = matrix(before)
    assert baseline.tolist() == report["actual_rows_prediction_columns_plus_missed"]
    updated = matrix(after)
    distance = {}
    for k in (5, 10, 15, 20, 25):
        mask = (truth == 0) & (stored["r"] == k)
        distance[k] = dict(samples=int(mask.sum()),
                           boxes_before=int((before[mask]!=4).sum()),
                           boxes_after=int((after[mask]!=4).sum()),
                           cone_before=int((before[mask]==0).sum()),
                           cone_after=int((after[mask]==0).sum()))
    wrong = (truth == 3) & (before == 1)
    correct = (truth == 1) & (before == 1)
    labels, confidence = classify(model, stored["x"][wrong])
    assert len(labels) == 27 and (labels == 1).all()
    with (root / "other_as_pedestrian.csv").open("w") as file:
        writer = csv.writer(file)
        writer.writerow(["map_x", "map_y", "range", "vote_share", *FIELDS])
        for xy, distance_m, score, x in zip(stored["xy"][wrong], stored["r"][wrong], confidence, stored["x"][wrong]):
            writer.writerow([*xy, distance_m, score, *x])
    result = dict(distance=distance, before=baseline.tolist(), after=updated.tolist(),
                  extra_candidates=session_counts, other_as_pedestrian=len(labels),
                  median_false_positive_vote=float(np.median(confidence)),
                  median_other_as_pedestrian=dict(zip(FIELDS, np.median(stored["x"][wrong], axis=0).tolist())),
                  median_true_pedestrian=dict(zip(FIELDS, np.median(stored["x"][correct], axis=0).tolist())))
    (root / "comparison.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))

if __name__ == "__main__":
    import sys
    evaluate(Path(sys.argv[1]))
