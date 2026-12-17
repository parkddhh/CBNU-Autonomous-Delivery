"""Named objects for path planning with observed geometry for class outliers."""
from collections import deque
import math
import numpy as np

from core import CLASSES, FIELDS, classify, descriptor
from occupancy import PAD
from lidar_hybrid.background_map import pack_returns, unpack_returns

ALLOWED = ("Cone", "Pedestrian", "Vehicle")
HEIGHT_INDEX = FIELDS.index("height")
VERTICAL_SUPPORT_INDEX = FIELDS.index("vertical_span_above_floor")


def flat_vehicle_candidate(label, feature):
    """Reject a low, flat return that the classifier called a vehicle."""
    return (label == "Vehicle" and feature[HEIGHT_INDEX] < .85
            and feature[VERTICAL_SUPPORT_INDEX] < .50)


def requires_measured_footprint(label, height, vertical_support):
    # In the saved validation set even the partial pedestrians have vertical
    # extent above the floor. Tall, vertically continuous Vehicle predictions
    # in the same set are roadside structures, beyond the observed NPC range.
    return ((label == 'Pedestrian' and height < .50 and vertical_support < .015)
            or (label == 'Vehicle' and height >= 2.45 and vertical_support >= 2.30))


def select_named(model, boxes, cloud, *, measured=None, unlabelled=None, cone_as_occupancy=False,
                 keep_pedestrian_returns=False):
    if cone_as_occupancy and measured is None:
        raise ValueError('Measured occupancy output is required when cone envelopes are disabled')
    features = np.asarray([descriptor(box, cloud) for box in boxes], np.float32).reshape(-1, len(FIELDS))
    features = np.nan_to_num(features)
    labels, scores = classify(model, features)
    named = []
    for box, index, score, feature in zip(boxes, labels, scores, features, strict=True):
        label = CLASSES[index]
        if label not in ALLOWED or flat_vehicle_candidate(label, feature):
            if unlabelled is not None:
                encoded = pack_returns(box['cluster_xyz'], forward_only=True)
                if encoded:
                    unlabelled.append(encoded)
            continue
        support = float(feature[VERTICAL_SUPPORT_INDEX])
        item = dict(label=label, score=float(score), xyz=box['xyz'], size=box['size'],
                    yaw=box['yaw'], vertical_support=support)
        measured_only = ((cone_as_occupancy and label == 'Cone')
                         or requires_measured_footprint(label, box['size'][2], support))
        if measured is not None and measured_only:
            measured.append(dict(item, returns=box['cluster_xyz'].astype(float).round(3).tolist()))
        else:
            if unlabelled is not None or (keep_pedestrian_returns and label == 'Pedestrian'):
                item['background_returns'] = pack_returns(box['cluster_xyz'])
            named.append(item)
    return named


class PedestrianEvidence:
    """Require consistent map-frame motion before adding a pedestrian envelope."""

    def __init__(self):
        self.scans = deque(maxlen=2)

    def moving_indices(self, stamp, boxes):
        current = {i: (center[:2], np.sort([length, width]))
                   for i, (label, center, _, length, width, _) in enumerate(boxes)
                   if label == 'Pedestrian' and max(length, width) - 2 * PAD <= 1.20}
        if self.scans and not 0 < stamp - self.scans[-1][0] < .25:
            self.scans.clear()
        confirmed = set()
        if len(self.scans) == 2:
            (first_stamp, first), (last_stamp, last) = self.scans
            before, after = last_stamp - first_stamp, stamp - last_stamp
            for index, latest in current.items():
                if self.moved(latest, last, first, before, after):
                    confirmed.add(index)
        self.scans.append((stamp, tuple(current.values())))
        return confirmed

    @staticmethod
    def moved(latest, last, first, before, after):
        if not last or not first:
            return False
        center, size = latest
        prior, prior_size = min(last, key=lambda sample: math.dist(sample[0], center))
        initial, initial_size = min(first, key=lambda sample: math.dist(sample[0], prior))
        step1, step2 = prior - initial, center - prior
        d1, d2 = math.hypot(*step1), math.hypot(*step2)
        if not (.40 * before <= d1 <= 3. * before and .40 * after <= d2 <= 3. * after):
            return False
        advance = math.dist(initial, center)
        # A rigid surface can expose a different centroid as its extent changes.
        return (advance >= .14 and step1 @ step2 >= .55 * d1 * d2
                and max(math.dist(size, prior_size), math.dist(prior_size, initial_size))
                <= max(.18, advance * .55))


def speed_bump_returns(item, sensor_to_map, anchor):
    """Retain only observed geometry for the logged bump-edge cone outlier."""
    if item['label'] != 'Cone' or not 1. <= item['size'][0] <= 3.:
        return None
    if item['size'][2] > .48 or item['vertical_support'] > .15 or item['score'] > .65:
        return None
    center = sensor_to_map[:3, :3] @ item['xyz'] + sensor_to_map[:3, 3]
    if math.dist(center[:2], anchor) > 1.:
        return None
    returns = unpack_returns(item.get('background_returns', ''))
    return dict(item, returns=returns.tolist()) if len(returns) >= 3 else None


def to_map(detections, sensor_to_map):
    if not isinstance(detections, list):
        raise ValueError("Missing semantic obstacle list")
    for item in detections:
        if not isinstance(item, dict) or item.get("label") not in ALLOWED:
            raise ValueError("Unexpected semantic class")
        try:
            center = np.asarray(item["xyz"], dtype=float)
            size = np.asarray(item["size"], dtype=float)
            yaw = float(item["yaw"])
            score = float(item["score"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("Malformed semantic box") from exc
        if (center.shape != (3,) or size.shape != (3,) or not np.isfinite(center).all()
                or not np.isfinite(size).all() or np.any(size <= 0.) or not math.isfinite(yaw)
                or not 0. <= score <= 1.):
            raise ValueError("Invalid semantic box")
        c, s = math.cos(yaw), math.sin(yaw)
        axes = sensor_to_map[:3,:3] @ np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
        position = sensor_to_map[:3,:3] @ center + sensor_to_map[:3,3]
        heading = math.atan2(axes[1,0], axes[0,0])
        c, s = math.cos(heading), math.sin(heading)
        # Project all three axes so pitch and roll on a ramp do not drop
        # the footprint contributed by visible height.
        length = np.abs(np.array([c,s]) @ axes[:2,:]) @ size + 2*PAD
        width = np.abs(np.array([-s,c]) @ axes[:2,:]) @ size + 2*PAD
        height = np.abs(axes[2,:]) @ size
        yield item["label"], position, math.degrees(heading), float(length), float(width), float(height)
