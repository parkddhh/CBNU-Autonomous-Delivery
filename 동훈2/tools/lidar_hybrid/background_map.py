"""Build and query a surveyed MORAI LiDAR background in map coordinates."""
import argparse
import base64
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from lidar_ground.geometry import ground_heights

VOXEL_M = .15
VIEW_STEP_M = .55
MATCH_M = .16
SURVEY_RADIUS_M = 1.75
MIN_VIEWS = 3


def pack_returns(points, *, forward_only=False):
    if forward_only:
        points = points[(points[:, 0] > .5) & (np.abs(points[:, 1]) < 9.)]
    if not len(points):
        return ''
    _, indices = np.unique(np.floor(points / [.05, .05, .08]).astype(np.int32), axis=0,
                           return_index=True)
    cm = np.round(points[indices] * 100).astype('<i2')
    return base64.b64encode(cm.tobytes()).decode('ascii')


def unpack_returns(encoded):
    if not isinstance(encoded, str) or len(encoded) > 556032:
        raise ValueError('Invalid background returns')
    return np.frombuffer(base64.b64decode(encoded, validate=True), '<i2').reshape(-1, 3) * .01


class BackgroundMap:
    def __init__(self, points, viewpoints):
        if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 3
                or viewpoints.ndim != 2 or viewpoints.shape[1] != 5 or len(viewpoints) < 3
                or not np.isfinite(points).all() or not np.isfinite(viewpoints).all()):
            raise ValueError('Invalid LiDAR background map')
        self.points = cKDTree(points)
        self.viewpoints = viewpoints
        self.views = cKDTree(viewpoints[:, :3])

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as data:
            if int(data['version']) != 1:
                raise ValueError('Unsupported LiDAR background map')
            return cls(data['points'], data['viewpoints'])

    def surveyed(self, pose):
        ids = self.views.query_ball_point(pose[:3, 3], SURVEY_RADIUS_M)
        return bool(ids and np.any(self.viewpoints[ids, 3:] @ pose[:2, 0] > .94))

    def matches(self, local, pose):
        world = local @ pose[:3, :3].T + pose[:3, 3]
        distance, _ = self.points.query(world, distance_upper_bound=MATCH_M)
        return np.isfinite(distance)

    def plan_inputs(self, packet, pose):
        named, measured = packet['named'], packet.get('measured', [])
        if not self.surveyed(pose):
            return named, measured, {'mode': 'outside_survey'}
        keep, occupied = [], list(measured)
        static_count, weak_vehicle_count, new_count = 0, 0, 0
        for item in named:
            if item['label'] == 'Cone':
                keep.append(item)
                continue
            points = unpack_returns(item.get('background_returns', ''))
            if len(points) < 3:
                keep.append(item)
                continue
            if np.mean(self.matches(points, pose)) >= .70:
                # Keep every measured point, including new returns clustered
                # with the background. Only the expanded semantic hull goes away.
                occupied.append(dict(item, returns=points.tolist()))
                static_count += 1
            elif (item['label'] == 'Vehicle' and item['score'] < .50
                  and item.get('vertical_support') is not None and item['vertical_support'] < .50):
                # A low-confidence vehicle with little vertical support can be
                # a roadside surface. Check all of its measured cells without
                # treating the whole inferred vehicle rectangle as occupied.
                occupied.append(dict(item, returns=points.tolist()))
                weak_vehicle_count += 1
            else:
                keep.append(item)
        for encoded in packet.get('unlabelled_returns', []):
            points = unpack_returns(encoded)
            if not len(points):
                continue
            # The current geometry can block a candidate path even if all
            # returns already exist in the survey.
            occupied.append({'label': 'Other', 'returns': points.tolist()})
            new_count += int(np.count_nonzero(~self.matches(points, pose)) >= 2)
        return keep, occupied, {'mode': 'surveyed', 'background_boxes': static_count,
                                'weak_vehicle_boxes': weak_vehicle_count,
                                'new_unlabelled_clusters': new_count}


def build(cloud_dir, poses_file, output, *, rear_only=False, base_map=None):
    with poses_file.open() as file:
        poses = {row['stamp']: np.asarray(row['pose'], dtype=float) for row in map(json.loads, file)
                 if 'pose' in row}
    viewpoints, voxels = [], []
    for path in sorted(cloud_dir.glob('*.bin')):
        pose = poses.get(int(path.stem))
        if pose is None:
            continue
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError(f'Invalid scan pose in {path.name}')
        pos = pose[:3, 3]
        if viewpoints and np.linalg.norm(pos - viewpoints[-1][:3]) < VIEW_STEP_M:
            continue
        cloud = np.fromfile(path, '<f4').reshape(-1, 4)
        if len(cloud) != 69504:
            raise ValueError(f'Unexpected HDL32 scan size in {path.name}')
        points, h = ground_heights(cloud[:, :3], lateral=27)
        sector = points[:, 0] <= .5 if rear_only else points[:, 0] > .5
        keep = (h > .12) & (h < 3.30) & sector & (np.abs(points[:, 1]) < 12.)
        world = points[keep] @ pose[:3, :3].T + pos
        if not len(world):
            continue
        voxels.append(np.unique(np.floor(world / VOXEL_M).astype(np.int32), axis=0))
        viewpoints.append(np.r_[pos, pose[:2, 0]])
    if len(viewpoints) < MIN_VIEWS:
        raise ValueError('Insufficient aligned background scans')
    keys, views = np.unique(np.concatenate(voxels), axis=0, return_counts=True)
    points = ((keys[views >= MIN_VIEWS] + .5) * VOXEL_M).astype(np.float32)
    if len(points) < 3:
        raise ValueError('No stable background voxels')
    viewpoints = np.asarray(viewpoints)
    if base_map is not None:
        base = BackgroundMap.load(base_map)
        points = np.unique(np.concatenate((base.points.data.astype(np.float32), points)), axis=0)
        viewpoints = np.unique(np.concatenate((base.viewpoints, viewpoints)), axis=0)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('xb') as file:
        np.savez_compressed(file, version=1, points=points, viewpoints=viewpoints)
    print(f'{output} | {len(viewpoints)} viewpoints | {len(points)} stable voxels')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cloud_dir', type=Path)
    parser.add_argument('poses_file', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--rear-only', action='store_true')
    parser.add_argument('--base-map', type=Path)
    args = parser.parse_args()
    build(args.cloud_dir, args.poses_file, args.output, rear_only=args.rear_only, base_map=args.base_map)
