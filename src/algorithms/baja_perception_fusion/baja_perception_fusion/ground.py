"""Terrain-adaptive ground plane + local residual grid estimation."""
import numpy as np


def extract_xyz(cloud):
    """Extract finite Nx3 float64 XYZ points from a PointCloud2 message."""
    offsets = {f.name: f.offset for f in cloud.fields}
    if not all(name in offsets for name in ('x', 'y', 'z')):
        raise ValueError('PointCloud2 missing x/y/z fields')
    endian = '>' if cloud.is_bigendian else '<'
    dt = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [endian + 'f4'] * 3,
        'offsets': [offsets['x'], offsets['y'], offsets['z']],
        'itemsize': cloud.point_step,
    })
    arr = np.ndarray((cloud.height, cloud.width), dtype=dt, buffer=cloud.data,
                     strides=(cloud.row_step, cloud.point_step))
    pts = np.column_stack([arr['x'].ravel(), arr['y'].ravel(), arr['z'].ravel()]).astype(np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


def estimate_ground(points_base, nominal_z=-0.457, return_plane=False):
    """Estimate local ground elevation for every base_link point.

    1) IRLS plane fit removes vehicle pitch/roll on uneven terrain.
    2) A coarse 2D residual grid (1.2 m cells, 10th-percentile height) adapts to
       local sine waves, craters, and speed bumps without swallowing obstacles.
    Returns (dz, ground_z, non_ground_mask) or (dz, ground_z, non_ground_mask, plane_coeff).
    """
    n = len(points_base)
    if n == 0:
        empty = np.empty(0, dtype=np.float64)
        empty_b = np.empty(0, dtype=bool)
        if return_plane:
            return empty, empty, empty_b, np.array([0.0, 0.0, nominal_z], dtype=np.float64)
        return empty, empty, empty_b

    x = points_base[:, 0]
    y = points_base[:, 1]
    z = points_base[:, 2]
    r_xy = np.hypot(x, y)

    cand = (r_xy >= 2.0) & (r_xy <= 34.0) & (z >= nominal_z - 0.40) & (z <= nominal_z + 0.35)
    coeff = np.array([0.0, 0.0, nominal_z], dtype=np.float64)

    if np.count_nonzero(cand) >= 20:
        cx, cy, cz = x[cand], y[cand], z[cand]
        inliers = np.ones(len(cz), dtype=bool)
        for _ in range(4):
            if np.count_nonzero(inliers) < 15:
                break
            A = np.column_stack([cx[inliers], cy[inliers], np.ones(np.count_nonzero(inliers))])
            sol, *_ = np.linalg.lstsq(A, cz[inliers], rcond=None)
            if abs(sol[0]) < 0.25 and abs(sol[1]) < 0.25 and abs(sol[2] - nominal_z) < 0.35:
                coeff = sol
            res = cz - (coeff[0] * cx + coeff[1] * cy + coeff[2])
            inliers = (res > -0.18) & (res < 0.08)

    plane_z = coeff[0] * x + coeff[1] * y + coeff[2]
    res = z - plane_z

    # Coarse local terrain residual grid covering forward & side road region.
    cell = 1.2
    x0, y0 = -6.0, -24.0
    nx, ny = 36, 40  # x in [-6, 37.2), y in [-24, 24)
    gx = np.floor((x - x0) / cell).astype(np.int32)
    gy = np.floor((y - y0) / cell).astype(np.int32)
    in_grid = (gx >= 0) & (gx < nx) & (gy >= 0) & (gy < ny)
    ground_cand = in_grid & (res > -0.25) & (res < 0.22)

    local_res_grid = np.zeros((nx, ny), dtype=np.float64)
    if np.count_nonzero(ground_cand) >= 12:
        flat_idx = gx[ground_cand] * ny + gy[ground_cand]
        order = np.argsort(flat_idx)
        s_idx = flat_idx[order]
        s_res = res[ground_cand][order]
        uniq, starts, counts = np.unique(s_idx, return_index=True, return_counts=True)
        for u, st, cnt in zip(uniq, starts, counts):
            if cnt >= 4:
                val = float(np.percentile(s_res[st:st + cnt], 12))
                local_res_grid[u // ny, u % ny] = np.clip(val, -0.20, 0.20)

    local_res = np.zeros(n, dtype=np.float64)
    if np.any(in_grid):
        local_res[in_grid] = local_res_grid[gx[in_grid], gy[in_grid]]

    ground_z = plane_z + local_res
    dz = z - ground_z
    non_ground = (dz > 0.070) & (dz < 3.6)
    if return_plane:
        return dz, ground_z, non_ground, coeff
    return dz, ground_z, non_ground
