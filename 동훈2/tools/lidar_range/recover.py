"""Experimental cone proposals for stored HDL32 scans and read-only viewers."""
from core import extract, classify
from sparse import proposals

# A compact, isolated run roughly 0.4–0.9 m above a consistent local
# floor is eligible. A single beam supports a tentative class only.
MIN_SUPPORT_HEIGHT = .42


def eligible(box):
    return box["size"][2] >= MIN_SUPPORT_HEIGHT


def detect_and_classify(model, cloud):
    """Preserve the original boxes and scores and append tentative Cone boxes."""
    boxes, features = extract(cloud)
    labels, scores = classify(model, features)
    result = [
        dict(box=box, label=int(label), confidence=float(score))
        for box, label, score in zip(boxes, labels, scores, strict=True)
    ]
    for box in proposals(cloud, boxes):
        if eligible(box):
            result.append(dict(box=box, label=0, confidence=None, tentative=True))
    return result


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path
    import cv2
    import numpy as np
    from core import VALID

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path, help="Recorded 32-channel XYZI .bin file")
    args = parser.parse_args()
    cloud = np.fromfile(args.scan, "<f4").reshape(-1, 4)
    model = cv2.ml.RTrees_load(str(VALID / "classes_model_02" / "forest.xml"))
    print(json.dumps(detect_and_classify(model, cloud), ensure_ascii=False, allow_nan=False))
