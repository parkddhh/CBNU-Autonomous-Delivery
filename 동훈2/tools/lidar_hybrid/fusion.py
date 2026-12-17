"""Combine class-independent LiDAR occupancy with a separate 17 cm detector."""
import cv2
import numpy as np

from lidar_ground.geometry import DEFAULT_MAX_OBSTACLE_HEIGHT_M, detect, ground_heights, ROI
from ground_support import agrees_with_floor, far_pavement_mask

GRID_M = .08
CLS_MIN_M = .17
LOW_MIN_M = .05
GRID_SHAPE = (526, 676)


def grid_cells(points):
    return np.floor((points[:, :2] - [ROI[0], -27]) / GRID_M).astype(int)


def supported_low_columns(points, height):
    """Keep low returns supported by nearby floor and distinct occupied columns."""
    low = points[(height >= LOW_MIN_M) & (height <= CLS_MIN_M)]
    floor = points[np.abs(height) < .04]
    if not len(low) or not len(floor):
        return np.empty((0, 3))
    cells, first = np.unique(grid_cells(low), axis=0, return_index=True)
    occupied = np.zeros(GRID_SHAPE, np.uint8)
    occupied[tuple(cells.T)] = 1
    observed_floor = np.zeros(GRID_SHAPE, np.uint8)
    observed_floor[tuple(grid_cells(floor).T)] = 1
    local_low = cv2.boxFilter(occupied, cv2.CV_16U, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT)
    local_floor = cv2.boxFilter(observed_floor, cv2.CV_16U, (9, 9), normalize=False, borderType=cv2.BORDER_CONSTANT)
    # Keep the raised columns separate from the surrounding floor. Sparse
    # one-ray returns remain in the unfiltered input point cloud.
    keep = (local_low[tuple(cells.T)] >= 3) & (local_floor[tuple(cells.T)] >= 4)
    supported = low[first[keep]]
    return supported[~agrees_with_floor(points, height, supported)]


def detect_frame(xyz):
    evidence = {"columns": []}
    prepared = ground_heights(xyz, lateral=27, evidence=evidence)
    boxes = detect(
        xyz, extended=True, minimum_height=CLS_MIN_M, evidence=evidence, prepared=prepared
    )
    original_columns = len(evidence["columns"])
    low = supported_low_columns(*prepared)
    evidence["columns"].extend(low.astype(float).round(4).tolist())
    return boxes, evidence, low, original_columns


def detect_named_candidates(xyz, *, include_support=False, maximum_height=DEFAULT_MAX_OBSTACLE_HEIGHT_M,
                            far_pavement=False, dbscan=None, euclidean_radius=None, grid_components=None):
    """Generate classification boxes and scan coverage."""
    coverage = {}
    prepared = ground_heights(xyz, lateral=27, evidence=coverage)
    if far_pavement:
        points, heights = prepared
        heights[far_pavement_mask(points, heights)] = 0.
    boxes = detect(xyz, extended=True, minimum_height=CLS_MIN_M, prepared=prepared,
                   include_support=include_support, maximum_height=maximum_height, dbscan=dbscan,
                   euclidean_radius=euclidean_radius, grid_components=grid_components)
    return boxes, coverage.get("ground")
