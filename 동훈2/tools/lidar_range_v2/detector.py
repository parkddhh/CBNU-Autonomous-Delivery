"""An opt-in, offline classifier using acquisition-time sensor poses."""
from recover import detect_and_classify
from isolated import Confirmation, isolated_returns


class RangeDetector:
    def __init__(self, model):
        self.model = model
        self.confirmation = Confirmation()

    def update(self, cloud, stamp_ns, sensor_to_map):
        result = detect_and_classify(self.model, cloud)
        boxes = [row["box"] for row in result]
        candidates, confirmed = update_isolated(self.confirmation, cloud, boxes, stamp_ns, sensor_to_map)
        result.extend(
            dict(box=box, label=0, confidence=None, tentative=True)
            for box, accepted in zip(candidates, confirmed, strict=True) if accepted
        )
        return result


def update_isolated(tracker, cloud, boxes, stamp_ns, sensor_to_map):
    """Return current measurements and their two-scan confirmation mask."""
    candidates = list(isolated_returns(cloud, boxes))
    return candidates, tracker.update(stamp_ns, candidates, sensor_to_map)
