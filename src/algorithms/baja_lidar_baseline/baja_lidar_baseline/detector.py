"""Geometry-only baseline for the platform's nominal vehicle height."""
import numpy as np
from scipy.ndimage import label, find_objects


def xyz_view(cloud):
    """Read the bridge's packed float32 XYZ fields, respecting row padding."""
    fields = {field.name: field for field in cloud.fields}
    for offset, name in enumerate(("x", "y", "z")):
        field = fields.get(name)
        if field is None or (field.offset, field.datatype, field.count) != (4 * offset, 7, 1):
            raise ValueError("Expected contiguous float32 x/y/z fields at offsets 0/4/8")
    dtype = ">f4" if cloud.is_bigendian else "<f4"
    return np.ndarray((cloud.height, cloud.width, 3), dtype=dtype, buffer=cloud.data,
                      strides=(cloud.row_step, cloud.point_step, 4)).reshape(-1, 3)


def obstacle_boxes(points):
    """Group elevated returns in a forward bird's-eye grid (base_link, metres)."""
    points = points[np.isfinite(points).all(axis=1)]
    x, y, z = points.T
    keep = ((x >= 2) & (x < 30) & (abs(y) < 12) &
            (abs(y) < 3.73 * x) & (z > -0.22) & (z < 2.8))
    points = points[keep]
    if len(points) == 0:
        return []
    cell = np.floor((points[:, :2] - [2., -12.]) / 0.30).astype(int)
    occupied = np.zeros((94, 80), dtype=bool)
    occupied[cell[:, 0], cell[:, 1]] = True
    groups, _ = label(occupied, structure=np.ones((3, 3)))
    ids = groups[cell[:, 0], cell[:, 1]]
    boxes = []
    for group, bounds in enumerate(find_objects(groups), start=1):
        if any((axis.stop - axis.start) * 0.30 > 3.6 for axis in bounds):
            continue
        cluster = points[ids == group]
        if len(cluster) < 4:
            continue
        lower, upper = cluster.min(axis=0), cluster.max(axis=0)
        size = np.maximum(upper - lower, 0.15)
        boxes.append(((lower + upper) / 2, size, min(1., len(cluster) / 12)))
    return boxes
