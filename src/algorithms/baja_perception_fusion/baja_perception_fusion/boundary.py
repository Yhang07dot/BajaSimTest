"""Road left/right boundary geometry estimation from LiDAR cone clusters + camera color."""
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components


def _cluster_low_cones(pts, dz, ground_z):
    """Extract small cone-sized clusters from low non-ground points."""
    x, y = pts[:, 0], pts[:, 1]
    r = np.hypot(x, y)
    mask = (x >= 1.0) & (r <= 32.5) & (np.abs(np.arctan2(y, x)) <= math.radians(85.0)) & (dz <= 0.48)
    c_pts = pts[mask]
    c_dz = dz[mask]
    c_gz = ground_z[mask]
    if len(c_pts) < 2:
        return []

    tree = cKDTree(c_pts[:, :2])
    # 0.22 m < 0.26 m gap between 0.5 m-spaced cones, keeping adjacent cones distinct.
    pairs = tree.query_pairs(0.22, output_type='ndarray')
    n = len(c_pts)
    if len(pairs):
        adj = csr_matrix(
            (np.ones(len(pairs), dtype=np.int8), (pairs[:, 0], pairs[:, 1])),
            shape=(n, n),
        )
        n_comp, labels = connected_components(adj, directed=False)
    else:
        n_comp = n
        labels = np.arange(n)

    order = np.argsort(labels)
    s_lbl = labels[order]
    _, starts, counts = np.unique(s_lbl, return_index=True, return_counts=True)

    cones = []
    for st, cnt in zip(starts, counts):
        if cnt > 45:
            continue
        idx = order[st:st + cnt]
        cl = c_pts[idx]
        r_mean = float(np.hypot(cl[:, 0].mean(), cl[:, 1].mean()))
        max_dz = float(c_dz[idx].max())
        if cnt == 1:
            # Distant 0.30m cones often receive only 1 LiDAR return beyond ~8 m
            if r_mean < 8.0 or not (0.08 <= max_dz <= 0.44):
                continue
        elif not (0.08 <= max_dz <= 0.45):
            continue
        span_x = float(cl[:, 0].max() - cl[:, 0].min())
        span_y = float(cl[:, 1].max() - cl[:, 1].min())
        if max(span_x, span_y) > 0.45:
            continue
        cx, cy = float(cl[:, 0].mean()), float(cl[:, 1].mean())
        gz = float(np.median(c_gz[idx]))
        cones.append({
            'xy': np.array([cx, cy], dtype=np.float64),
            'xyz': np.array([cx, cy, gz], dtype=np.float64),
            'pts': cl,
            'color': 'unknown',
        })
    return cones


def _tag_cone_colors(cones, color_fn):
    """Label cone candidates with blue / red / orange / unknown via camera projection."""
    if color_fn is None:
        return
    for c in cones:
        st = color_fn(c['pts'])
        if st.get('n_px', 0) < 9:
            continue
        blue, red, orange = st['blue'], st['red'], st['orange']
        if blue > 0.18 and blue > red * 1.5 and blue > orange * 1.5:
            c['color'] = 'blue'
        elif red > 0.18 and red > blue * 1.5 and red > orange * 1.2:
            c['color'] = 'red'
        elif orange > 0.25 and orange > blue * 2.0 and orange > red * 1.5:
            c['color'] = 'orange'


def _grow_chains(cones):
    """Link regularly spaced boundary cones into smooth geometric chains."""
    # Filter out confirmed orange target cones before boundary chaining
    cand = [c for c in cones if c['color'] != 'orange']
    n = len(cand)
    if n < 2:
        return []

    xy = np.array([c['xy'] for c in cand])
    tree = cKDTree(xy)
    used = np.zeros(n, dtype=bool)
    chains = []

    # Start from nearest unused cones
    dists_origin = np.hypot(xy[:, 0], xy[:, 1])
    seed_order = np.argsort(dists_origin)

    def extend_from(start_idx, dir_vec=None):
        chain = [start_idx]
        cur = start_idx
        prev_dir = dir_vec
        for _ in range(80):
            nbrs = tree.query_ball_point(xy[cur], 4.2)
            best_nxt = None
            best_score = 1e9
            cur_color = cand[cur]['color']
            for nb in nbrs:
                if nb == cur or used[nb] or nb in chain:
                    continue
                nb_color = cand[nb]['color']
                if {cur_color, nb_color} == {'blue', 'red'}:
                    continue
                vec = xy[nb] - xy[cur]
                d = float(np.hypot(vec[0], vec[1]))
                if d < 0.34 or d > 4.2:
                    continue
                uvec = vec / d
                if prev_dir is not None:
                    cos_a = float(np.clip(np.dot(prev_dir, uvec), -1.0, 1.0))
                    ang = math.acos(cos_a)
                    if ang > math.radians(40.0):
                        continue
                    score = d + 1.8 * ang
                else:
                    # Prefer extending roughly forward (+x) along track
                    score = d + 0.4 * abs(math.atan2(uvec[1], uvec[0]))
                if score < best_score:
                    best_score = score
                    best_nxt = nb
            if best_nxt is None:
                break
            vec = xy[best_nxt] - xy[cur]
            prev_dir = vec / np.hypot(vec[0], vec[1])
            chain.append(best_nxt)
            cur = best_nxt
        return chain

    for s in seed_order:
        if used[s]:
            continue
        fwd = extend_from(s)
        if len(fwd) >= 2:
            # Also try extending backward from the seed using opposite direction
            init_vec = xy[fwd[0]] - xy[fwd[1]]
            nrm = float(np.hypot(init_vec[0], init_vec[1]))
            bwd = []
            if nrm > 1e-6:
                cur = s
                prev_dir = init_vec / nrm
                for _ in range(40):
                    nbrs = tree.query_ball_point(xy[cur], 4.2)
                    best_nxt, best_score = None, 1e9
                    for nb in nbrs:
                        if nb == cur or used[nb] or nb in fwd or nb in bwd:
                            continue
                        if {cand[cur]['color'], cand[nb]['color']} == {'blue', 'red'}:
                            continue
                        vec = xy[nb] - xy[cur]
                        d = float(np.hypot(vec[0], vec[1]))
                        if d < 0.34 or d > 4.2:
                            continue
                        cos_a = float(np.clip(np.dot(prev_dir, vec / d), -1.0, 1.0))
                        ang = math.acos(cos_a)
                        if ang <= math.radians(40.0) and d + 1.8 * ang < best_score:
                            best_score = d + 1.8 * ang
                            best_nxt = nb
                    if best_nxt is None:
                        break
                    vec = xy[best_nxt] - xy[cur]
                    prev_dir = vec / np.hypot(vec[0], vec[1])
                    bwd.append(best_nxt)
                    cur = best_nxt
            full = list(reversed(bwd)) + fwd
        else:
            full = fwd

        colors = [cand[i]['color'] for i in full]
        has_cam_edge = (colors.count('blue') >= 2 or colors.count('red') >= 2)
        if len(full) >= 3 or (len(full) >= 2 and has_cam_edge):
            for idx in full:
                used[idx] = True
            chains.append([cand[i] for i in full])

    return chains


def _assign_side(chain):
    """Determine LEFT (1) or RIGHT (2) from camera color vote + geometric side."""
    blue_cnt = sum(1 for c in chain if c['color'] == 'blue')
    red_cnt = sum(1 for c in chain if c['color'] == 'red')
    if blue_cnt >= 2 and blue_cnt > red_cnt:
        return 1
    if red_cnt >= 2 and red_cnt > blue_cnt:
        return 2

    # Geometric fallback: orient by nearest cone's y in base_link
    pts = np.array([c['xy'] for c in chain])
    nearest = pts[np.argmin(np.hypot(pts[:, 0], pts[:, 1]))]
    if nearest[1] > 0.3:
        return 1
    if nearest[1] < -0.3:
        return 2
    return 1 if float(np.median(pts[:, 1])) >= 0.0 else 2


def _smooth_and_split(chain):
    """Lightly smooth interior vertices and split if any gap > 2.5 m."""
    xyz = np.array([c['xyz'] for c in chain], dtype=np.float64)
    if len(xyz) < 2:
        return []
    # Orient from nearest endpoint to farthest
    d0 = np.hypot(xyz[0, 0], xyz[0, 1])
    d1 = np.hypot(xyz[-1, 0], xyz[-1, 1])
    if d1 < d0:
        xyz = xyz[::-1].copy()

    # Split at large gaps
    diffs = np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1)
    split_idx = np.flatnonzero(diffs > 4.5)
    segments = []
    start = 0
    for sp in list(split_idx) + [len(xyz) - 1]:
        seg = xyz[start:sp + 1].copy()
        start = sp + 1
        if len(seg) < 2:
            continue
        if len(seg) >= 3:
            sm = seg.copy()
            sm[1:-1, :2] = 0.25 * seg[:-2, :2] + 0.50 * seg[1:-1, :2] + 0.25 * seg[2:, :2]
            seg = sm
        segments.append(seg)
    return segments


def extract_boundaries(ng_pts, dz, ground_z, color_fn=None, extra_cones=None):
    """Estimate left/right road boundaries from non-ground points + optional camera cones.

    Returns:
        boundaries: list of dicts {'side': 1|2, 'confidence': float, 'points': Nx3 ndarray}
        polylines_xy: list of Nx2 ndarrays (all boundary segments for obstacle filtering)
    """
    cones = _cluster_low_cones(ng_pts, dz, ground_z)
    _tag_cone_colors(cones, color_fn)
    if extra_cones:
        if cones:
            lidar_xy = np.array([c['xy'] for c in cones])
            ltree = cKDTree(lidar_xy)
            for ec in extra_cones:
                d, _ = ltree.query(ec['xy'])
                if d > 0.75:
                    cones.append(ec)
        else:
            cones.extend(extra_cones)
    if len(cones) < 2:
        return [], []
    chains = _grow_chains(cones)

    boundaries = []
    polylines_xy = []
    for chain in chains:
        side = _assign_side(chain)
        segs = _smooth_and_split(chain)
        conf = float(np.clip(0.45 + 0.05 * len(chain), 0.5, 0.98))
        for seg in segs:
            boundaries.append({
                'side': side,
                'confidence': conf,
                'points': seg,
            })
            polylines_xy.append(seg[:, :2])

    return boundaries, polylines_xy
