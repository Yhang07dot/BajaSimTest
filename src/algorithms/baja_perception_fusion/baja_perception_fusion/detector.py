"""3D obstacle detection, boundary filtering, and LiDAR-camera semantic classification."""
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components


def _point_to_polylines_dist(pts_xy, polylines_xy):
    """Minimum horizontal distance from each point in Nx2 to any boundary polyline."""
    n = len(pts_xy)
    if n == 0 or not polylines_xy:
        return np.full(n, np.inf, dtype=np.float64)
    min_d2 = np.full(n, np.inf, dtype=np.float64)
    for line in polylines_xy:
        if len(line) < 2:
            continue
        a = line[:-1]  # M x 2
        b = line[1:]   # M x 2
        ab = b - a
        ab2 = np.sum(ab * ab, axis=1)
        ap = pts_xy[:, None, :] - a[None, :, :]  # N x M x 2
        dot = np.sum(ap * ab[None, :, :], axis=2)
        t = np.where(ab2[None, :] > 1e-9, dot / np.maximum(ab2[None, :], 1e-9), 0.0)
        t = np.clip(t, 0.0, 1.0)
        proj = a[None, :, :] + t[:, :, None] * ab[None, :, :]
        d2 = np.sum((pts_xy[:, None, :] - proj) ** 2, axis=2).min(axis=1)
        min_d2 = np.minimum(min_d2, d2)
    return np.sqrt(min_d2)


def _classify_cluster(dx, dy, h_above, top_dz, n_pts, pts_cluster, dz_cluster, color_fn):
    """Fuse 3D geometry and camera RGB cues into the 7 allowed class_id values."""
    max_xy = max(dx, dy)
    min_xy = min(dx, dy)
    st = color_fn(pts_cluster) if color_fn is not None else {'n_px': 0}
    has_cam = st.get('n_px', 0) >= 9

    # 1. Tall traffic fixtures (height ~2.9m, pole + top housing/sign)
    if h_above >= 2.00:
        upper_mask = dz_cluster >= 1.80
        upper_pts = pts_cluster[upper_mask] if np.count_nonzero(upper_mask) >= 2 else pts_cluster
        u_span = float(max(
            upper_pts[:, 0].max() - upper_pts[:, 0].min(),
            upper_pts[:, 1].max() - upper_pts[:, 1].min(),
        ))
        u_st = color_fn(upper_pts) if color_fn is not None else {'n_px': 0}
        if u_st.get('n_px', 0) >= 6:
            if u_st['white'] >= 0.08 or (u_span >= 0.52 and u_st['dark'] < 0.25):
                return 'speed_limit_20', min(0.98, 0.65 + 0.02 * n_pts)
            if u_st['dark'] >= 0.15 or u_st['red'] >= 0.04:
                return 'traffic_light_red', min(0.98, 0.65 + 0.02 * n_pts)
        if u_span >= 0.56:
            return 'speed_limit_20', min(0.92, 0.55 + 0.02 * n_pts)
        return 'traffic_light_red', min(0.92, 0.55 + 0.02 * n_pts)

    # 2. Pedestrians (~1.7 m tall, compact footprint; distant hits may miss head)
    if h_above >= 1.15 and max_xy <= 1.05:
        conf = 0.72 + 0.02 * min(n_pts, 12)
        if has_cam and (st['blue'] > 0.08 or st['dark'] > 0.08):
            conf = min(0.98, conf + 0.10)
        return 'person', float(min(0.98, conf))
    if 1.02 <= h_above < 1.15 and max_xy <= 0.85 and has_cam and (st['blue'] > 0.12 or st['dark'] > 0.12):
        return 'person', float(min(0.94, 0.68 + 0.02 * n_pts))

    # 3. Low & medium obstacles: cone (0.3-0.5m), barrel (0.65-0.95m), box (0.35-1.0m)
    if has_cam:
        green = st['green']
        orange = st['orange']
        brown = st['brown']
        mean_r = st.get('mean_r', 120.0)
        if green >= 0.10 and green > orange and green > brown:
            return 'barrel', float(min(0.96, 0.65 + 0.02 * n_pts))
        if h_above <= 0.54 and max_xy <= 0.44 and orange >= 0.10 and mean_r >= 130.0:
            return 'cone', float(min(0.96, 0.65 + 0.02 * n_pts))
        if brown >= 0.10 and (max_xy >= 0.36 or h_above >= 0.48 or mean_r < 145.0):
            return 'box', float(min(0.95, 0.62 + 0.02 * n_pts))

    # Pure geometry fallback (outside camera FOV or sparse returns)
    if h_above <= 0.54 and max_xy <= 0.40:
        return 'cone', float(min(0.88, 0.48 + 0.03 * n_pts))
    if 0.58 <= h_above <= 1.00 and 0.30 <= max_xy <= 0.64 and min_xy >= 0.18:
        if max_xy / max(min_xy, 0.22) <= 1.45:
            return 'barrel', float(min(0.85, 0.45 + 0.02 * n_pts))
    return 'box', float(min(0.85, 0.45 + 0.02 * n_pts))


def detect_objects(ng_pts, dz, ground_z, boundary_polylines_xy, color_fn=None):
    """Detect and classify 3D obstacles in base_link, filtering out road boundary cones.

    Returns list of dicts: {'center': [x,y,z], 'size': [sx,sy,sz], 'class_id': str, 'score': float}.
    """
    if len(ng_pts) == 0:
        return []

    x, y = ng_pts[:, 0], ng_pts[:, 1]
    r = np.hypot(x, y)
    roi = (x >= 1.5) & (r <= 31.5) & (np.abs(np.arctan2(y, x)) <= math.radians(78.0))
    pts = ng_pts[roi]
    p_dz = dz[roi]
    p_gz = ground_z[roi]
    if len(pts) < 2:
        return []

    # Remove low points along extracted boundary polylines, while keeping tall traffic poles intact.
    b_dist = None
    if boundary_polylines_xy:
        b_dist = _point_to_polylines_dist(pts[:, :2], boundary_polylines_xy)
        keep = (b_dist > 0.72) | (p_dz >= 0.58)
        pts = pts[keep]
        p_dz = p_dz[keep]
        p_gz = p_gz[keep]
        b_dist = b_dist[keep]
        if len(pts) < 1:
            return []

    # Cluster with XY radius 0.42m (< 0.50m boundary cone spacing) + Z consistency filter
    tree = cKDTree(pts[:, :2])
    pairs = tree.query_pairs(0.42, output_type='ndarray')
    n = len(pts)
    if len(pairs):
        z_diff = np.abs(pts[pairs[:, 0], 2] - pts[pairs[:, 1], 2])
        valid_pairs = pairs[z_diff <= 0.75]
        if len(valid_pairs):
            adj = csr_matrix(
                (np.ones(len(valid_pairs), dtype=np.int8),
                 (valid_pairs[:, 0], valid_pairs[:, 1])),
                shape=(n, n),
            )
            _, labels = connected_components(adj, directed=False)
        else:
            labels = np.arange(n)
    else:
        labels = np.arange(n)

    order = np.argsort(labels)
    s_lbl = labels[order]
    _, starts, counts = np.unique(s_lbl, return_index=True, return_counts=True)

    detections = []
    for st, cnt in zip(starts, counts):
        idx = order[st:st + cnt]
        cl = pts[idx]
        cl_dz = p_dz[idx]
        if cnt < 2:
            # Recover distant single-return orange target cones safely inside the road
            if color_fn is None or float(np.hypot(cl[0, 0], cl[0, 1])) < 10.0:
                continue
            if not (0.16 <= float(cl_dz[0]) <= 0.50):
                continue
            if b_dist is not None and float(b_dist[idx[0]]) < 1.2:
                continue
            cst1 = color_fn(cl)
            if cst1.get('n_px', 0) < 9 or cst1['orange'] < 0.25 or cst1['mean_r'] < 130.0:
                continue
        gz = float(np.median(p_gz[idx]))

        xmin, ymin, zmin = cl.min(axis=0)
        xmax, ymax, zmax = cl.max(axis=0)
        dx = float(xmax - xmin)
        dy = float(ymax - ymin)
        if max(dx, dy) > 3.2:
            continue

        top_dz = float(cl_dz.max())
        h_above = float(zmax - gz)
        if h_above < 0.14:
            continue

        # Stray single boundary cone filter (blue/red small cluster near road edge)
        if h_above < 0.44 and max(dx, dy) < 0.42 and color_fn is not None:
            cst = color_fn(cl)
            if cst.get('n_px', 0) >= 9:
                if (cst['blue'] > 0.22 or cst['red'] > 0.22) and cst['orange'] < 0.15:
                    continue

        # Ground-anchor bottom Z when near ground or tall pole/pedestrian
        bot_z = gz if ((zmin - gz) < 0.55 or h_above > 1.15) else float(zmin)
        cx, cy = float((xmin + xmax) * 0.5), float((ymin + ymax) * 0.5)
        cz = float((bot_z + zmax) * 0.5)

        # Mild radial thickness completion for single-side LiDAR returns
        sx = max(dx, 0.22)
        sy = max(dy, 0.22)
        sz = max(float(zmax - bot_z), 0.24)
        if cnt >= 3 and h_above < 1.2 and min(sx, sy) < 0.28:
            ray_n = max(math.hypot(cx, cy), 1e-6)
            cx += 0.10 * (cx / ray_n)
            cy += 0.10 * (cy / ray_n)
            sx = max(sx, 0.30)
            sy = max(sy, 0.30)

        cls_pts = cl
        cls_dz = cl_dz
        if cnt < 12:
            cls_pts = np.vstack([cl, np.array([[cx, cy, cz], [cx, cy, cz + 0.15 * sz]], dtype=np.float64)])
            cls_dz = np.concatenate([cl_dz, np.array([cz - gz, cz + 0.15 * sz - gz], dtype=np.float64)])
        cls_id, score = _classify_cluster(dx, dy, h_above, top_dz, int(cnt), cls_pts, cls_dz, color_fn)
        detections.append({
            'center': [cx, cy, cz],
            'size': [sx, sy, sz],
            'class_id': cls_id,
            'score': score,
        })

    return detections
