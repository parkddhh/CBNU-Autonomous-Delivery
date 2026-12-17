"""Replay saved class outliers and check the measured collision fallback."""
import json
import math

import cv2
import numpy as np

from check_entry import config
from collision_prefilter import MeasuredReturn
from core import CLASSES, FIELDS, VALID, classify
from entry import EntryLattice
from fusion import detect_named_candidates
from left_lattice import Obstacle
from measured_occupancy import measured_boxes
from semantic import requires_measured_footprint, select_named, to_map


def main():
    model_path = VALID / 'classes_model_02'
    model = cv2.ml.RTrees_load(str(model_path / 'forest.xml'))
    samples = np.load(model_path / 'validation.npz')
    expected = samples['y'][samples['ok']]
    features = samples['x'][samples['ok']]
    labels, _ = classify(model, features)
    measured = np.array([requires_measured_footprint(CLASSES[i], h, v) for i, h, v in zip(
        labels, features[:, FIELDS.index('height')], features[:, FIELDS.index('vertical_span_above_floor')],
        strict=True)])
    assert not np.any(measured & (labels == expected))
    print('Correct named validation samples kept:', [int(np.sum((labels == i) & (expected == i)))
                                                     for i in range(3)])

    recent = VALID / 'hybrid/preview.miGx39/objects.jsonl'
    triggers = []
    with recent.open() as file:
        for row in map(json.loads, file):
            if row['stamp'] > 1797339604500000000:
                break
            for shape, obj in zip(row['named_geometry'], row['objects'], strict=True):
                if shape['label'] == 'Pedestrian' and math.dist(obj[2:4], (42.9, 43.9)) < .5:
                    triggers.append(shape)
    assert len(triggers) == 3
    assert all(requires_measured_footprint(e['label'], e['height'], e['vertical_support'])
               for e in triggers)
    print('Three logged planar Pedestrian detections would use measured occupancy')

    scans = VALID / 'drive_trial/map.J3Gbqb/clouds'
    poses = VALID / 'lidar_link/live.C6mjHj/objects.jsonl'
    route = json.loads((VALID / 'hybrid_09/actual_route.json').read_text())['points']
    # Aligned scans from a different drive in the same road section.
    times = {1797298744676000000, 1797298745010000000}
    with poses.open() as file:
        selected = {row['stamp']: row['pose'] for row in map(json.loads, file)
                    if row['stamp'] in times and 'pose' in row}
    assert selected.keys() == times
    for stamp, pose in selected.items():
        pose = np.asarray(pose)
        cloud = np.fromfile(scans / f'{stamp}.bin', '<f4').reshape(-1, 4)
        boxes, _ = detect_named_candidates(cloud[:, :3], include_support=True)
        target = [b for b in boxes if math.dist((pose[:3, :3] @ b['xyz'] + pose[:3, 3])[:2],
                                               (70.65, 83.55)) < 1.]
        prior = select_named(model, target, cloud)
        flagged = []
        assert not select_named(model, target, cloud, measured=flagged)
        assert len(flagged) == 1 and flagged[0]['label'] == 'Vehicle'
        old_obstacles = [Obstacle(x, y, max(length, 1.), max(width, .8), math.radians(yaw))
                         for _, (x, y, _), yaw, length, width, _ in to_map(prior, pose)]
        occupied = [MeasuredReturn(x, y, length, width)
                    for _, (x, y, _), _, length, width, _ in measured_boxes(flagged, pose)]
        assert old_obstacles and occupied

        gps = pose[:3, 3] + pose[:3, :3] @ [-.211, -.133, -1.622]
        heading = math.atan2(pose[1, 0], pose[0, 0])

        def plan(obstacles):
            return EntryLattice(route, config()).plan(*gps[:2], heading, 5 / 3.6, obstacles)

        before, after = plan(old_obstacles), plan(occupied)
        assert before.stop and not after.stop and after.state == 'FOLLOW'
        # Check that the same returns would still stop the truck if they
        # protruded into the path instead of remaining alongside it.
        dx, dy = -.70 * math.sin(heading), .70 * math.cos(heading)
        protruding = [MeasuredReturn(o.x + dx, o.y + dy, o.length, o.width) for o in occupied]
        assert plan(protruding).stop
        print(f'{stamp} roadside Vehicle: {before.state} -> {after.state}; protrusion -> STOP')


if __name__ == '__main__':
    main()
