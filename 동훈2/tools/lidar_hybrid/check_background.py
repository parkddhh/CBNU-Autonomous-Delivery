"""Check surveyed background and new measured obstacles without ROS or MORAI."""
import json
import math

import cv2
import numpy as np

from check_entry import config
from collision_prefilter import MeasuredReturn
from core import VALID
from entry import EntryLattice
from fusion import detect_named_candidates
from left_lattice import Obstacle
from lidar_hybrid.background_map import BackgroundMap, pack_returns
from measured_occupancy import measured_boxes
from semantic import select_named, to_map


def new_obstacle_guard():
    roadside = np.array([[12., 1.60, .2], [12., 1.62, .4], [12., 1.64, .6]])
    viewpoints = np.array([[x, 0., 0., 1., 0.] for x in (-1., 0., 1.)])
    atlas = BackgroundMap(roadside, viewpoints)
    item = dict(label='Vehicle', xyz=[12., 1.62, .4], size=[.8, .5, .8], score=.8,
                yaw=0., background_returns=pack_returns(roadside))
    packet = dict(named=[item], measured=[], unlabelled_returns=[])
    pose = np.eye(4)
    planner = EntryLattice([(0., 0., 0.), (55., 0., 0.)], config())
    route = planner.samples(0., 25., lambda _: 0.)

    def occupied(measured):
        return [MeasuredReturn(x, y, length, width)
                for _, (x, y, _), _, length, width, _ in measured_boxes(measured, pose)]

    keep, measured, stats = atlas.plan_inputs(packet, pose)
    assert not keep and stats['background_boxes'] == 1
    assert occupied(measured) and not planner.collisions(route, occupied(measured), 5 / 3.6)

    other = np.array([[12., .25, .35], [12.12, .25, .55]])
    packet['unlabelled_returns'] = [pack_returns(other)]
    _, measured, stats = atlas.plan_inputs(packet, pose)
    assert stats['new_unlabelled_clusters'] == 1
    assert planner.collisions(route, occupied(measured), 5 / 3.6)

    packet['unlabelled_returns'] = []
    packet['named'][0]['background_returns'] = pack_returns(np.vstack([roadside, other[:1]]))
    _, measured, stats = atlas.plan_inputs(packet, pose)
    assert stats['background_boxes'] == 1
    assert planner.collisions(route, occupied(measured), 5 / 3.6)

    packet['named'][0]['label'] = 'Cone'
    keep, measured, _ = atlas.plan_inputs(packet, pose)
    assert len(keep) == 1 and not measured
    outside = pose.copy()
    outside[1, 3] = 10.
    assert atlas.plan_inputs(packet, outside) == (packet['named'], [], {'mode': 'outside_survey'})
    print('Static roadside clearance, novel occupancy, mixed clusters and unsurveyed fallback passed')


def saved_roadside():
    atlas = BackgroundMap.load(VALID / 'hybrid_11/campus_partial.npz')
    model = cv2.ml.RTrees_load(str(VALID / 'classes_model_02/forest.xml'))
    route = json.loads((VALID / 'hybrid_09/actual_route.json').read_text())['points']
    poses = VALID / 'lidar_link/live.C6mjHj/objects.jsonl'
    scans = VALID / 'drive_trial/map.J3Gbqb/clouds'
    times = {1797298744676000000, 1797298745010000000}
    with poses.open() as file:
        selected = {row['stamp']: np.asarray(row['pose']) for row in map(json.loads, file)
                    if row['stamp'] in times and 'pose' in row}
    assert selected.keys() == times
    for stamp, pose in selected.items():
        cloud = np.fromfile(scans / f'{stamp}.bin', '<f4').reshape(-1, 4)
        boxes, _ = detect_named_candidates(cloud[:, :3], include_support=True)
        measured, unlabelled = [], []
        named = select_named(model, boxes, cloud, measured=measured, unlabelled=unlabelled)
        packet = dict(named=named, measured=measured, unlabelled_returns=unlabelled)
        gps = pose[:3, 3] + pose[:3, :3] @ [-.211, -.133, -1.622]
        yaw = math.atan2(pose[1, 0], pose[0, 0])

        def plan(named, measured):
            obs = [Obstacle(x, y, max(length, 1.), max(width, .8), math.radians(h))
                   for _, (x, y, _), h, length, width, _ in to_map(named, pose)]
            obs.extend(MeasuredReturn(x, y, length, width)
                       for _, (x, y, _), _, length, width, _ in measured_boxes(measured, pose))
            return EntryLattice(route, config()).plan(*gps[:2], yaw, 5 / 3.6, obs)

        before = plan(named, measured)
        keep, occupancy, stats = atlas.plan_inputs(packet, pose)
        after = plan(keep, occupancy)
        assert stats['background_boxes'] >= 1
        assert after.state == 'FOLLOW' and after.offset == 0.
        print(f'{stamp} saved roadside: {before.state} -> {after.state}, {stats["background_boxes"]} boxes matched')


if __name__ == '__main__':
    new_obstacle_guard()
    saved_roadside()
