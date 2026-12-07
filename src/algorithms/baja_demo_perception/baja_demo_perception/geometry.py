"""ROS-independent geometry. No scene files or ground-truth inputs."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist
from scipy.sparse.csgraph import minimum_spanning_tree, dijkstra


def decode_xyz(cloud):
    """Read float32 XYZ including organised row padding and byte order."""
    fields = {f.name: f for f in cloud.fields}
    offsets = []
    for name in ('x', 'y', 'z'):
        field = fields[name]
        if field.datatype != 7 or field.count != 1:
            raise ValueError('Expected scalar float32 XYZ')
        offsets.append(field.offset)
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': [('>' if cloud.is_bigendian else '<') + 'f4'] * 3,
                      'offsets': offsets, 'itemsize': cloud.point_step})
    data = np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
                      strides=(cloud.row_step, cloud.point_step))
    xyz = np.column_stack([data[k].ravel() for k in ('x', 'y', 'z')])
    return xyz[np.isfinite(xyz).all(axis=1)].astype(float)


def transform_xyz(xyz, translation, quaternion):
    x, y, z, w = np.asarray(quaternion, float) / np.linalg.norm(quaternion)
    rotation = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    return xyz @ rotation.T + translation


def components(points, radius):
    if not len(points):
        return []
    tree = cKDTree(points)
    seen = np.zeros(len(points), dtype=bool)
    groups = []
    for start in range(len(points)):
        if seen[start]:
            continue
        seen[start] = True
        group, pending = [], [start]
        while pending:
            index = pending.pop()
            group.append(index)
            for other in tree.query_ball_point(points[index], radius):
                if not seen[other]:
                    seen[other] = True
                    pending.append(other)
        groups.append(np.asarray(group))
    return groups


def ground_plane(points):
    """Dominant near-horizontal RANSAC plane; return None without support."""
    if len(points) < 30:
        return None
    rng = np.random.default_rng(0)
    sample = points[rng.choice(len(points), min(len(points), 3000), replace=False)]
    best, mask = 0, None
    for _ in range(100):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        length = np.linalg.norm(normal)
        if length < 1e-8:
            continue
        normal /= length
        if abs(normal[2]) < 0.94:
            continue
        inside = np.abs((sample-a) @ normal) < 0.10
        if inside.sum() > best:
            best, mask = inside.sum(), inside
    if best < max(30, len(sample)*0.15):
        return None
    # z = ax + by + c, in the sensor-time vehicle frame.
    selected = sample[mask]
    return np.linalg.lstsq(np.c_[selected[:, :2], np.ones(len(selected))],
                          selected[:, 2], rcond=None)[0]


def order_chain(points, radius=1.1):
    """Longest connected path, including chains that turn or run sideways.

    Sorting on vehicle x can jump back and forth between cone returns on a
    curve. A tree path orders only observed neighbours within the gap limit.
    """
    _, unique = np.unique(points[:, :2], axis=0, return_index=True)
    if len(unique) < len(points):
        return unique[order_chain(points[unique], radius)]
    distances = cdist(points[:, :2], points[:, :2])
    distances[distances > radius] = 0
    tree = minimum_spanning_tree(distances)
    tree = tree + tree.T
    distance = dijkstra(tree, directed=False, indices=0)
    first = int(np.argmax(np.where(np.isfinite(distance), distance, -1)))
    distance, previous = dijkstra(tree, directed=False, indices=first,
                                  return_predecessors=True)
    last = int(np.argmax(np.where(np.isfinite(distance), distance, -1)))
    path = [last]
    while path[-1] != first:
        path.append(int(previous[path[-1]]))
    return np.asarray(path[::-1])


def perceive(xyz, boundary_hint=None):
    """Return observed AABBs and conservative cone-chain boundary segments.

    Assumes locally near-planar ground. Bounds describe visible returns only.
    Small objects are background only when supported by a chain of >=5 cones.
    """
    xyz = np.asarray(xyz, float).reshape(-1, 3)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    xyz = xyz[(xyz[:, 0] > 2) & (np.linalg.norm(xyz[:, :2], axis=1) < 30)]
    plane = ground_plane(xyz)
    if plane is None:
        return [], []
    heights = xyz[:, 2] - (np.c_[xyz[:, :2], np.ones(len(xyz))] @ plane)
    foreground = xyz[(heights > 0.055) & (heights < 3.5)]
    # Voxel reduction bounds clustering cost at the native 32k returns/frame.
    _, unique = np.unique(np.floor(foreground / 0.06), axis=0, return_index=True)
    foreground = foreground[unique]
    boxes, cones, observed_sides = [], [], {}
    # Cluster in XY: distant vertical laser rings can be >0.32m apart on
    # the same object. 3D connectivity would split one person into many boxes.
    for group in components(foreground[:, :2], 0.18):
        points = foreground[group]
        low, high = points.min(axis=0), points.max(axis=0)
        centre = (low+high)/2
        ground = np.dot([centre[0], centre[1], 1], plane)
        box = {'centre': centre, 'size': np.maximum(high-low, 0.08), '_count': len(group)}
        boxes.append(box)
        if max((high-low)[:2]) < 0.40 and high[2]-ground < 0.48:
            cones.append((len(boxes)-1, [centre[0], centre[1], ground]))
            if boundary_hint is not None:
                hint = boundary_hint(centre)
                if hint in (1, 2):
                    observed_sides[len(boxes)-1] = hint
    boundaries, background = [], set(observed_sides)
    if cones:
        candidates = cones
        positions = np.array([p for _, p in candidates]).reshape(-1, 3)
        for group in components(positions[:, :2], 1.1):
            if len(group) < 2:
                continue
            ordered = group[order_chain(positions[group])]
            hints = [observed_sides[candidates[j][0]] for j in ordered
                     if candidates[j][0] in observed_sides]
            colour_supported = len(hints) >= 2 and len(set(hints)) == 1
            if len(ordered) < 5 and not colour_supported:
                continue
            # A bend can carry the right boundary into positive vehicle y.
            # Assign a whole connected chain using its nearest observation,
            # instead of splitting the same boundary at the vehicle x-axis.
            nearest = positions[ordered[np.argmin(np.linalg.norm(positions[ordered, :2], axis=1))]]
            if not colour_supported and abs(nearest[1]) <= 1.0:
                continue  # No reliable lateral evidence: do not invent a side.
            side = hints[0] if colour_supported else (1 if nearest[1] > 0 else 2)
            # Do not invent connections across unobserved sections or hairpins.
            breaks = np.flatnonzero(np.linalg.norm(np.diff(positions[ordered, :2], axis=0), axis=1) > 1.2)+1
            for segment in np.split(ordered, breaks):
                if len(segment) < (2 if colour_supported else 5):
                    continue
                boundaries.append({'side': side, 'points': positions[segment]})
                background.update(candidates[j][0] for j in segment)
    return [b for i, b in enumerate(boxes) if i not in background and b['_count'] >= 3], boundaries
