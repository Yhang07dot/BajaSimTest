import numpy as np
from baja_demo_perception.geometry import ground_plane


def ground_level_returns(points):
    """Estimate gravity from the dominant lidar ground, without pose truth.

    Return None when ground is unsupported so callers can retain the original
    body-frame projection. Yaw and translation are not estimated here.
    """
    points = np.asarray(points, float).reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)]
    radius = np.linalg.norm(points[:, :2], axis=1)
    points = points[(radius >= 2) & (radius <= 30)]
    plane = ground_plane(points)
    if plane is None:
        return None
    normal = np.array([-plane[0], -plane[1], 1.])
    norm = np.linalg.norm(normal); normal /= norm
    height = points @ normal-plane[2]/norm
    points = points[(height > .10) & (height < 2.5)]
    v = np.cross(normal, [0., 0., 1.])
    sine = np.linalg.norm(v)
    if sine < 1e-8:
        return points
    cross = np.array([[0., -v[2], v[1]], [v[2], 0., -v[0]], [-v[1], v[0], 0.]])
    rotation = np.eye(3)+cross+cross@cross*((1-normal[2])/(sine*sine))
    return points @ rotation.T


def laser_ranges(points, bins=720, min_height=-.36, max_height=2.,
                 min_range=2., max_range=30.):
    """Nearest observed return per angular bin; unseen space stays infinite."""
    points = np.asarray(points, float).reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)]
    radius = np.linalg.norm(points[:, :2], axis=1)
    keep = ((points[:, 2] >= min_height) & (points[:, 2] <= max_height) &
            (radius >= min_range) & (radius <= max_range))
    angles = np.arctan2(points[keep, 1], points[keep, 0])
    indices = np.floor((angles+np.pi)*bins/(2*np.pi)).astype(int) % bins
    ranges = np.full(bins, np.inf)
    np.minimum.at(ranges, indices, radius[keep])
    return ranges
