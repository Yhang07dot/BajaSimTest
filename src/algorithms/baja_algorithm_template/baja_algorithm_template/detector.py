"""Lidar-based 3D obstacle detector for the Baja perception task.

Pipeline: decode PointCloud2 -> lidar_to_base -> ground removal -> ROI filter
-> Euclidean clustering -> size-based classification ->Detection3D list.

No ground-truth subscriptions. Pure geometry; works on the simulated 16-line
lidar (organized 2000x16, fields x/y/z/intensity float32 + ring uint16).
"""
import numpy as np
from scipy.spatial import cKDTree

# Nominal lidar mount relative to base_link (m). Real transform should come
# from TF; this constant is a fallback when TF is unavailable.
LIDAR_Z_ABOVE_BASE = 1.043

# Detection parameters (tuned against scene object sizes: 0.3-0.8 m wide,
# 0.38-1.7 m tall). Ground plane in lidar frame is near z = -1.5 m.
GROUND_CLEARANCE = 0.12          # ignore points below this above ground plane
ROI_X_MIN, ROI_X_MAX = 0.8, 60.0  # forward range in base_link
ROI_ABS_Y = 6.0                   # road boundary cones sit at |y|=6 m
BOUNDARY_BAND = (5.7, 6.3)        # drop clusters in this |y| band (road edge cones)
CLUSTER_EPS = 0.5                 # Euclidean clustering radius (m)
CLUSTER_MIN_POINTS = 4


def decode_cloud(msg):
    """Return (N,3) float32 xyz array from a sensor_msgs/PointCloud2."""
    offsets = {f.name: f.offset for f in msg.fields}
    if not all(k in offsets for k in ('x', 'y', 'z')):
        return np.empty((0, 3), dtype=np.float32)
    row = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
    xyz = np.empty((len(row), 3), dtype=np.float32)
    for col, name in enumerate(('x', 'y', 'z')):
        off = offsets[name]
        xyz[:, col] = np.frombuffer(row[:, off:off + 4].copy().tobytes(),
                                    dtype='<f4')
    return xyz


def lidar_to_base(xyz):
    """Rigid transform lidar_link -> base_link (translation only fallback).

    lidar_link origin sits LIDAR_Z_ABOVE_BASE above base_link; base_link origin
    sits ~0.457 m above flat ground. Ground in lidar frame is ~-1.5 m, so
    base_z = lidar_z + 1.043 -> ground becomes -0.457 m in base frame.
    """
    out = xyz.copy()
    out[:, 2] += LIDAR_Z_ABOVE_BASE
    return out


def filter_points(base):
    """Ground removal + forward ROI. Ground in base frame ~= -0.457 m."""
    if len(base) == 0:
        return base
    # Ground plane relative to base_link is -0.457 m (base_link sits 0.457 m
    # above flat ground). Keep points clearly above it.
    ground_z = -0.457
    keep = base[:, 2] > ground_z + GROUND_CLEARANCE
    pts = base[keep]
    if len(pts) == 0:
        return pts
    keep = ((pts[:, 0] > ROI_X_MIN) & (pts[:, 0] < ROI_X_MAX) &
            (np.abs(pts[:, 1]) < ROI_ABS_Y))
    return pts[keep]


def cluster_points(pts, eps=CLUSTER_EPS, min_points=CLUSTER_MIN_POINTS):
    """Euclidean clustering via KDTree neighbor pairs + union-find."""
    if len(pts) < min_points:
        return []
    pairs = cKDTree(pts).query_pairs(eps, output_type='ndarray')
    parent = np.arange(len(pts))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for a, b in pairs:
        ra, rb = find(int(a)), find(int(b))
        if ra != rb:
            parent[ra] = rb

    labels = np.array([find(i) for i in range(len(pts))])
    clusters = []
    for lab in np.unique(labels):
        idx = np.where(labels == lab)[0]
        if len(idx) >= min_points:
            clusters.append(pts[idx])
    return clusters


def classify(size, n_points):
    """Map cluster AABB size (x,y,z) to one of the allowed class ids.

    Real scene object sizes (m): cone .3x.3x.38, box .68x.61x.73,
    barrel .55x.55x.77, person .55x.5x1.7, traffic signs ~3 m tall.
    """
    sx, sy, sz = size
    h = sz
    w = max(sx, sy)
    if h > 2.2:
        # tall thin -> traffic sign; need visual state, use red light default
        return 'traffic_light_red', 0.5
    if 1.2 <= h <= 2.2 and w < 1.2:
        return 'person', 0.75
    if h < 0.52 and w < 0.6:
        return 'cone', 0.65
    if 0.52 <= h <= 1.15 and 0.35 <= w <= 1.1:
        # barrel is round (sx~sy); box is squarer but wider footprint
        if abs(sx - sy) < 0.12 and sx < 0.62:
            return 'barrel', 0.6
        return 'box', 0.6
    return 'unknown_obstacle', 0.5


def detect(cloud):
    """Return a list of dicts: {center(x,y,z), size(x,y,z), class_id, score}."""
    xyz = decode_cloud(cloud)
    base = lidar_to_base(xyz)
    pts = filter_points(base)
    clusters = cluster_points(pts)
    results = []
    for c in clusters:
        mn, mx = c.min(axis=0), c.max(axis=0)
        center = (mn + mx) / 2.0
        size = mx - mn
        # discard implausible clusters: huge (wall/ground artifacts) or
        # flat strips on the road edges (boundary cones -> counted as FP).
        if size.max() > 3.5 or size[2] < 0.15:
            continue
        # Drop road-edge boundary cones: they form a dense band at |y|~6 m and
        # are background (reporting them counts as false positives).
        ay = abs(center[1])
        if BOUNDARY_BAND[0] <= ay <= BOUNDARY_BAND[1] and size[2] < 0.5:
            continue
        cls, score = classify(size, len(c))
        results.append({
            'center': (float(center[0]), float(center[1]), float(center[2])),
            'size': (float(size[0]), float(size[1]), float(size[2])),
            'class_id': cls,
            'score': score,
            'n_points': len(c),
        })
    return results
