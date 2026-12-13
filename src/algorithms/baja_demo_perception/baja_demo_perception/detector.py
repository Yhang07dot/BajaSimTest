"""Pure geometry helpers for the demo detector (no ROS imports).

All input points are in ``base_link`` unless stated otherwise.  Keeping the
geometry separate makes the detector testable without starting Gazebo or ROS.
"""
from collections import defaultdict, deque

import numpy as np
from scipy.spatial import cKDTree

# Nominal geometry of the reference vehicle in the scenario (metres).
GROUND_Z = -0.457
LIDAR_MOUNT_Z = 1.043


def decode_cloud(msg):
    """Decode x/y/z from a PointCloud2-like message into an (N, 3) array."""
    wanted = ('x', 'y', 'z')
    offsets = {field.name: field.offset for field in msg.fields}
    if not all(name in offsets for name in wanted):
        return np.empty((0, 3))
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({
        'names': list(wanted),
        'formats': [endian + 'f4'] * len(wanted),
        'offsets': [offsets[name] for name in wanted],
        'itemsize': msg.point_step,
    })
    data = np.ndarray((msg.height, msg.width), dtype=dtype,
                      buffer=msg.data, strides=(msg.row_step, msg.point_step))
    points = np.stack([data[name].ravel() for name in wanted], axis=1)
    points = points.astype(np.float64)
    return points[np.isfinite(points).all(axis=1)]


def segment_distances(points, lines):
    """Minimum distance from each 2-D point to a set of polylines."""
    result = np.full(len(points), np.inf)
    p = np.asarray(points, dtype=float)
    for line in lines:
        line = np.asarray(line, dtype=float)
        if len(line) < 2:
            continue
        for a, b in zip(line[:-1], line[1:]):
            v = b - a
            length2 = float(v @ v)
            if length2 < 1e-12:
                distance = np.linalg.norm(p - a, axis=1)
            else:
                t = np.clip(((p - a) @ v) / length2, 0.0, 1.0)
                distance = np.linalg.norm(p - a - t[:, None] * v, axis=1)
            result = np.minimum(result, distance)
    return result


def cluster_2d(points, eps=0.55):
    """Single-link clustering in the horizontal plane."""
    n = len(points)
    labels = -np.ones(n, dtype=int)
    if n == 0:
        return labels
    tree = cKDTree(points[:, :2])
    current = 0
    for i in range(n):
        if labels[i] >= 0:
            continue
        stack = [i]
        labels[i] = current
        while stack:
            j = stack.pop()
            for k in tree.query_ball_point(points[j, :2], eps):
                if labels[k] < 0:
                    labels[k] = current
                    stack.append(k)
        current += 1
    return labels


def estimate_ground(points):
    """Mode of the near-road height histogram; robust to obstacles and verges."""
    region = points[(np.abs(points[:, 1]) < 7.0) & (points[:, 0] > 0.0) &
                    (points[:, 0] < 30.0) &
                    (points[:, 2] > GROUND_Z - 0.35) &
                    (points[:, 2] < GROUND_Z + 0.30)]
    if len(region) < 50:
        return GROUND_Z
    hist, edges = np.histogram(region[:, 2], bins=np.arange(GROUND_Z - 0.36,
                                                           GROUND_Z + 0.32, 0.02))
    ground = float(edges[int(np.argmax(hist))] + 0.01)
    return float(np.clip(ground, GROUND_Z - 0.20, GROUND_Z + 0.20))


def boundary_chains(points, ground):
    """Chain low returns into boundary polylines (cone lines)."""
    low = points[(points[:, 2] > ground + 0.06) &
                 (points[:, 2] < ground + 0.45) &
                 (points[:, 0] > 0.8)]
    if len(low) < 6:
        return []
    labels = cluster_2d(low, eps=0.30)
    centers = []
    for label in range(labels.max() + 1):
        pts = low[labels == label]
        if len(pts):
            centers.append(pts[:, :2].mean(axis=0))
    centers = np.asarray(centers)
    if len(centers) < 3:
        return []
    tree = cKDTree(centers)
    pairs = tree.query_pairs(1.8, output_type='ndarray')
    adjacency = defaultdict(list)
    for a, b in pairs:
        adjacency[int(a)].append(int(b))
        adjacency[int(b)].append(int(a))

    def bfs(source):
        distance = {source: 0}
        parent = {source: None}
        queue = deque([source])
        while queue:
            node = queue.popleft()
            for nxt in adjacency[node]:
                if nxt not in distance:
                    distance[nxt] = distance[node] + 1
                    parent[nxt] = node
                    queue.append(nxt)
        far = max(distance, key=distance.get)
        return far, parent

    seen = set()
    chains = []
    for start in range(len(centers)):
        if start in seen:
            continue
        stack = [start]
        seen.add(start)
        component = []
        while stack:
            node = stack.pop()
            component.append(node)
            for nxt in adjacency[node]:
                if nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        if len(component) < 3:
            continue
        # A boundary chain is a long, thin component; discard dense blobs that
        # are actually a single obstacle plus a nearby cone.
        pts = centers[component]
        span = pts.max(axis=0) - pts.min(axis=0)
        if max(span) < 1.2:
            continue
        far_a, _ = bfs(component[0])
        far_b, parent = bfs(far_a)
        path = []
        node = far_b
        while node is not None:
            path.append(node)
            node = parent[node]
        chains.append(centers[path[::-1]])
    return chains


def classify(extents, height):
    """Small size heuristic; unknown_obstacle is intentionally not used."""
    foot = float(max(extents[0], extents[1]))
    if height >= 1.15:
        return 'person'
    if foot <= 0.40 and height <= 0.55:
        return 'cone'
    if 0.40 <= foot <= 0.75 and height <= 1.05:
        return 'barrel'
    return 'box'


def detect_objects(points, ground, chains, clearance=0.42):
    """Cluster above-ground returns into 3-D boxes, excluding boundary points."""
    candidates = points[points[:, 2] > ground + 0.05]
    if len(candidates) and chains:
        boundary_lines = [chain for chain in chains if len(chain) >= 2]
        if boundary_lines:
            distance = segment_distances(candidates[:, :2], boundary_lines)
            candidates = candidates[distance > clearance]
    if len(candidates) == 0:
        return []

    detections = []
    labels = cluster_2d(candidates, eps=0.55)
    for label in range(labels.max() + 1):
        pts = candidates[labels == label]
        if len(pts) < 2:
            continue
        lower = pts.min(axis=0)
        upper = pts.max(axis=0)
        extents = upper - lower
        height = float(upper[2] - ground)
        if height < 0.15 or height > 2.2:
            continue
        if extents[0] > 1.6 or extents[1] > 1.6:
            continue
        if extents[0] < 0.05 or extents[1] < 0.05:
            continue
        center = np.array([(lower[0] + upper[0]) / 2.0,
                           (lower[1] + upper[1]) / 2.0,
                           ground + height / 2.0])
        size = np.array([max(extents[0], 0.18), max(extents[1], 0.18),
                         max(height, 0.18)])
        detections.append({
            'center': center,
            'size': size,
            'class_id': classify(extents, height),
            'points': int(len(pts)),
        })
    return detections
