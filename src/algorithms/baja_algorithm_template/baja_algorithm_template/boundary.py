"""Road boundary extraction from lidar low points (cone bases).

Boundary cones form two dense continuous lines along the road edges. We take
low points above the ground, bin them along x in base_link, and track the left
and right boundary cluster bin-by-bin using nearest-continuity so that bends do
not swap sides or jump to stray obstacle cones.

Segments are broken wherever a side loses support (never bridge gaps), per the
task contract.
"""
import numpy as np

from .detector import decode_cloud, lidar_to_base

GROUND_Z_BASE = -0.457     # flat-ground height in base_link
CONE_Z_LOW = -0.40         # low-point band: cone bodies just above ground
CONE_Z_HIGH = 0.10
BIN_WIDTH = 1.0
X_MIN, X_MAX = 2.0, 30.0
Y_ABS_MAX = 16.0           # covers tight bends; the opposite leg of the loop
                           # sits at |y| ~ 25 m and is rejected by continuity
CLUSTER_GAP = 0.7          # y gap that separates two boundary clusters (m)
MIN_BIN_POINTS = 2
MIN_CLUSTER_POINTS = 2     # a boundary cluster needs at least this many pts
MIN_SEGMENT_POINTS = 2
MAX_TRACK_JUMP = 3.0       # reject a tracked cluster farther than this (m)


def _split_clusters(y_sorted, gap=CLUSTER_GAP):
    """Split sorted y values into clusters separated by > gap."""
    if len(y_sorted) == 0:
        return []
    groups = [[y_sorted[0]]]
    for y in y_sorted[1:]:
        if y - groups[-1][-1] > gap:
            groups.append([y])
        else:
            groups[-1].append(y)
    return groups


def _bin_side_points(pts):
    """Track left/right boundary samples bin-by-bin with nearest continuity."""
    left, right = [], []
    prev_left = None
    prev_right = None
    edges = np.arange(X_MIN, X_MAX + BIN_WIDTH, BIN_WIDTH)
    for i in range(len(edges) - 1):
        m = (pts[:, 0] >= edges[i]) & (pts[:, 0] < edges[i + 1])
        if int(m.sum()) < MIN_BIN_POINTS:
            prev_left = prev_right = None  # lost support -> break continuity
            continue
        ys = np.sort(pts[m, 1])
        groups = _split_clusters(ys)
        centers = [float(np.mean(g)) for g in groups
                   if len(g) >= MIN_CLUSTER_POINTS]
        if not centers:
            prev_left = prev_right = None
            continue
        cx = (edges[i] + edges[i + 1]) / 2.0

        if prev_left is None and prev_right is None:
            # bootstrap: left = rightmost positive cluster, right = leftmost
            # negative cluster (path centre at y=0 near the vehicle).
            pos = [c for c in centers if c > 0]
            neg = [c for c in centers if c < 0]
            cur_left = max(pos) if pos else None
            cur_right = min(neg) if neg else None
        else:
            # track each side to the nearest candidate that preserves ordering
            cur_left = None
            if prev_left is not None:
                cand = [c for c in centers
                        if abs(c - prev_left) <= MAX_TRACK_JUMP and
                        (prev_right is None or c > prev_right)]
                if cand:
                    cur_left = min(cand, key=lambda c: abs(c - prev_left))
            cur_right = None
            if prev_right is not None:
                cand = [c for c in centers
                        if abs(c - prev_right) <= MAX_TRACK_JUMP and
                        (cur_left is None or c < cur_left)]
                if cand:
                    cur_right = min(cand, key=lambda c: abs(c - prev_right))
            # if one side lost, try bootstrap for the missing side
            if cur_left is None:
                pos = [c for c in centers if c > 0 and
                       (cur_right is None or c > cur_right)]
                if pos:
                    cur_left = max(pos)
            if cur_right is None:
                neg = [c for c in centers if c < 0 and
                       (cur_left is None or c < cur_left)]
                if neg:
                    cur_right = min(neg)

        if cur_left is not None:
            left.append((cx, cur_left))
        if cur_right is not None:
            right.append((cx, cur_right))
        prev_left, prev_right = cur_left, cur_right
    return left, right


def _to_segments(samples, max_gap_bins=1):
    """Split ordered (x,y) samples into continuous segments (no big x jumps)."""
    if not samples:
        return []
    segs = [[samples[0]]]
    for prev, cur in zip(samples, samples[1:]):
        if cur[0] - prev[0] > BIN_WIDTH * (max_gap_bins + 0.5):
            segs.append([cur])
        else:
            segs[-1].append(cur)
    return [s for s in segs if len(s) >= MIN_SEGMENT_POINTS]


def extract_boundaries(cloud):
    """Return (left_segments, right_segments): lists of [(x,y), ...] polylines."""
    xyz = decode_cloud(cloud)
    if len(xyz) == 0:
        return [], []
    base = lidar_to_base(xyz)
    mask = ((base[:, 2] > CONE_Z_LOW) & (base[:, 2] < CONE_Z_HIGH) &
            (base[:, 0] >= X_MIN) & (base[:, 0] <= X_MAX) &
            (np.abs(base[:, 1]) <= Y_ABS_MAX))
    pts = base[mask]
    if len(pts) < 6:
        return [], []
    left, right = _bin_side_points(pts)
    return _to_segments(left), _to_segments(right)
