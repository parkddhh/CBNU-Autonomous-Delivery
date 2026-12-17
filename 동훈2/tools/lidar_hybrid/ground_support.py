"""Reject a low column only when neighboring measured ground supports its plane."""
import cv2
import numpy as np

from lidar_ground.geometry import ROI


def far_pavement_mask(points, heights):
    """Recover distant pavement supported by a broad, measured surface."""
    mask = np.zeros(len(points), dtype=bool)
    x, y, z = points.T
    floor_band = (x > 5.) & (np.abs(y) < 2.7) & (z > -2.3) & (z < -1.35)
    floor = points[floor_band]
    if len(floor) < 24:
        return mask

    # One low return per half-metre cell prevents a single dense scan line
    # or a vertical face from dominating the fit.
    order = np.argsort(floor[:, 2])
    cells = np.floor(floor[order, :2] * 2.).astype(int)
    _, first = np.unique(cells, axis=0, return_index=True)
    chosen = order[first]
    floor = floor[chosen]
    known = np.abs(heights[floor_band][chosen]) < .10
    # Overlap the windows so the same pavement can use neighboring support
    # as the truck approaches and the scan rings move across a window boundary.
    for start in range(8, 32, 3):
        candidates = np.flatnonzero((x >= start) & (x < start + 5.) & (np.abs(y) < 2.7)
                                    & (heights > .17) & ~mask)
        use = (floor[:, 0] >= start - 4.) & (floor[:, 0] < start + 8.)
        support, tracked = floor[use], known[use]
        if not len(candidates) or len(support) < 24:
            continue
        matrix = np.column_stack((support[:, 0] - start, support[:, 1], np.ones(len(support))))
        for _ in range(3):
            plane = np.linalg.lstsq(matrix, support[:, 2], rcond=None)[0]
            residual = support[:, 2] - matrix @ plane
            inliers = np.abs(residual - np.median(residual)) < .085
            support, matrix, tracked = support[inliers], matrix[inliers], tracked[inliers]
            if len(support) < 24:
                break
        anchors = support[tracked]
        if (len(support) < 24 or len(anchors) < 8 or np.ptp(anchors[:, 0]) < 2.
                or np.ptp(support[:, 0]) < 4. or np.ptp(support[:, 1]) < 2.6):
            continue
        plane = np.linalg.lstsq(matrix, support[:, 2], rcond=None)[0]
        if np.linalg.norm(plane[:2]) > .25:
            continue
        lower, upper = support[:, :2].min(axis=0), support[:, :2].max(axis=0)
        px, py, pz = points[candidates].T
        predicted = plane[0] * (px - start) + plane[1] * py + plane[2]
        agrees = (np.abs(pz - predicted) < .065) & (px >= lower[0]) & (px <= upper[0])
        agrees &= (py >= lower[1]) & (py <= upper[1])
        mask[candidates[agrees]] = True
    return mask


def agrees_with_floor(points, heights, low):
    if not len(low):
        return np.zeros(0, dtype=bool)
    shape = (105, 135)
    origin = np.array([ROI[0], -27.])
    step = .4
    ground = points[np.abs(heights) < .04].astype(float)
    if not len(ground):
        return np.zeros(len(low), dtype=bool)
    grid = np.floor((ground[:, :2] - origin) / step).astype(int)
    ids = grid[:, 0]*shape[1] + grid[:, 1]
    x, y, z = ground.T

    def surrounding(values):
        tile = np.bincount(ids, weights=values, minlength=shape[0]*shape[1]).reshape(shape)
        # Leave the candidate's own tile out of the plane estimate.
        return cv2.boxFilter(tile, -1, (5, 5), normalize=False, borderType=cv2.BORDER_CONSTANT)-tile

    count = surrounding(np.ones(len(ground)))
    size = np.maximum(count, 1.)
    def mean(values):
        return surrounding(values) / size

    mx, my, mz = map(mean,(x,y,z))
    xx, yy, xy = mean(x*x)-mx*mx, mean(y*y)-my*my, mean(x*y)-mx*my
    xz, yz = mean(x*z)-mx*mz, mean(y*z)-my*mz
    determinant = xx*yy-xy*xy
    scale = np.maximum(determinant, 1e-8)
    dx, dy = (yy*xz-xy*yz)/scale, (xx*yz-xy*xz)/scale
    residual = np.maximum(0.,mean(z*z)-mz*mz-dx*xz-dy*yz)
    u,v = np.floor((low[:,:2]-origin)/step).astype(int).T
    lx,ly = low[:,0]-mx[u,v], low[:,1]-my[u,v]
    plane = mz[u,v]+dx[u,v]*lx+dy[u,v]*ly
    return (
        (count[u,v] >= 24)
        & (determinant[u,v] >= .015)
        & (np.hypot(lx,ly) <= .38)
        & (np.hypot(dx[u,v],dy[u,v]) <= .45)
        & (residual[u,v] <= .025**2)
        & (np.abs(low[:,2]-plane) <= .025)
    )
