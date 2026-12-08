"""Pure-LiDAR 2D SLAM with dt-scaled submap ICP, SE(2) Gauss-Newton PGO, and occupancy grid."""
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import lil_matrix
from scipy.sparse.linalg import spsolve


def downsample_2d(points_xy, step=0.15):
    """Voxel-grid downsample Nx2 points."""
    if len(points_xy) == 0:
        return points_xy
    cells = np.floor(points_xy / step).astype(np.int64)
    _, idx = np.unique(cells, axis=0, return_index=True)
    return points_xy[idx]


def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def _se2_matrix(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]], dtype=np.float64)


def _pose_to_xyyaw(T):
    return float(T[0, 2]), float(T[1, 2]), float(math.atan2(T[1, 0], T[0, 0]))


def _relative_se2(T_i, T_j):
    rel = np.linalg.inv(T_i) @ T_j
    return _pose_to_xyyaw(rel)


def optimize_pose_graph(poses_xyyaw, odom_edges, loop_edges, iterations=12):
    """Solve SE(2) pose-graph optimization via sparse Gauss-Newton.

    Args:
        poses_xyyaw: (N, 3) array of [x, y, yaw].
        odom_edges: list of (i, j, dx, dy, dyaw, w_xy, w_yaw).
        loop_edges: list of (i, j, dx, dy, dyaw, w_xy, w_yaw).
    Returns:
        Optimized (N, 3) array.
    """
    poses = np.array(poses_xyyaw, dtype=np.float64, copy=True)
    n = len(poses)
    if n < 2 or not loop_edges:
        return poses

    edges = list(odom_edges) + list(loop_edges)
    dim = 3 * n

    for _ in range(iterations):
        H = lil_matrix((dim, dim), dtype=np.float64)
        b = np.zeros(dim, dtype=np.float64)
        # Anchor pose 0
        for k in range(3):
            H[k, k] += 1e6

        for i, j, mdx, mdy, mdyaw, w_xy, w_yaw in edges:
            xi, yi, yawi = poses[i]
            xj, yj, yawj = poses[j]
            dx = xj - xi
            dy = yj - yi
            c, s = math.cos(yawi), math.sin(yawi)

            e = np.array([
                c * dx + s * dy - mdx,
                -s * dx + c * dy - mdy,
                _wrap_angle(yawj - yawi - mdyaw),
            ], dtype=np.float64)

            A = np.array([
                [-c, -s, -s * dx + c * dy],
                [s, -c, -c * dx - s * dy],
                [0.0, 0.0, -1.0],
            ], dtype=np.float64)
            B = np.array([
                [c, s, 0.0],
                [-s, c, 0.0],
                [0.0, 0.0, 1.0],
            ], dtype=np.float64)
            W = np.diag([w_xy, w_xy, w_yaw])

            Hii = A.T @ W @ A
            Hij = A.T @ W @ B
            Hjj = B.T @ W @ B
            bi = A.T @ W @ e
            bj = B.T @ W @ e

            i0, j0 = 3 * i, 3 * j
            for r in range(3):
                b[i0 + r] += bi[r]
                b[j0 + r] += bj[r]
                for col in range(3):
                    H[i0 + r, i0 + col] += Hii[r, col]
                    H[i0 + r, j0 + col] += Hij[r, col]
                    H[j0 + r, i0 + col] += Hij[col, r]
                    H[j0 + r, j0 + col] += Hjj[r, col]

        delta = spsolve(H.tocsc(), -b)
        if not np.all(np.isfinite(delta)):
            break
        poses += delta.reshape(n, 3)
        for k in range(n):
            poses[k, 2] = _wrap_angle(poses[k, 2])
        if np.max(np.abs(delta)) < 1e-4:
            break

    return poses


def _icp_2d(scan_xy, ref_tree, init_T, max_dist=0.75, max_iter=18, trim_q=0.88):
    """Trimmed point-to-point SVD ICP in SE(2). Returns (T, inlier_ratio, mean_err) or None."""
    T = init_T.copy()
    n_scan = len(scan_xy)
    if n_scan < 15:
        return None
    for _ in range(max_iter):
        transformed = scan_xy @ T[:2, :2].T + T[:2, 2]
        dists, indices = ref_tree.query(transformed, distance_upper_bound=max_dist)
        matched = np.isfinite(dists)
        n_match = int(np.count_nonzero(matched))
        if n_match < max(16, int(0.30 * n_scan)):
            return None
        thresh = max(0.12, float(np.quantile(dists[matched], trim_q)))
        inliers = matched & (dists <= thresh)
        if np.count_nonzero(inliers) < 12:
            return None

        a = transformed[inliers]
        b = ref_tree.data[indices[inliers]]
        ac = a.mean(axis=0)
        bc = b.mean(axis=0)
        u, _, vt = np.linalg.svd((a - ac).T @ (b - bc))
        R = vt.T @ u.T
        if np.linalg.det(R) < 0:
            vt[-1] *= -1
            R = vt.T @ u.T
        step = np.eye(3, dtype=np.float64)
        step[:2, :2] = R
        step[:2, 2] = bc - R @ ac
        T = step @ T
        if np.max(np.abs(step - np.eye(3))) < 2e-4:
            break

    transformed = scan_xy @ T[:2, :2].T + T[:2, 2]
    dists, _ = ref_tree.query(transformed, distance_upper_bound=max_dist)
    valid = dists[np.isfinite(dists)]
    if len(valid) < max(16, int(0.32 * n_scan)):
        return None
    return T, float(len(valid) / n_scan), float(np.mean(valid))


class Slam2D:
    """LiDAR-only 2D scan-to-submap SLAM with Gauss-Newton PGO and OccupancyGrid."""

    def __init__(self, voxel_step=0.15, kf_dist=0.55, kf_angle_deg=6.0, submap_window=65):
        self.voxel_step = voxel_step
        self.kf_dist = kf_dist
        self.kf_angle = math.radians(kf_angle_deg)
        self.submap_window = submap_window

        self.pose = np.eye(3, dtype=np.float64)
        self.last_stamp = None
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        self.keyframes = []     # list of {'pose': 3x3, 'scan': Nx2, 'stamp': float}
        self.odom_edges = []    # (i, j, dx, dy, dyaw, w_xy, w_yaw)
        self.loop_edges = []    # (i, j, dx, dy, dyaw, w_xy, w_yaw)
        self.trajectory = []    # list of [stamp, x, y, yaw]
        self.travel_dist = 0.0
        self.rejected = 0
        self.loop_closed = False
        self.loop_info = None
        self.raw_trajectory = None
        self._last_loop_kf = -10
        self._submap_tree = None

    def _rebuild_submap(self):
        recent = self.keyframes[-self.submap_window:]
        pts = [kf['scan'] @ kf['pose'][:2, :2].T + kf['pose'][:2, 2] for kf in recent]
        merged = downsample_2d(np.vstack(pts), self.voxel_step)
        self._submap_tree = cKDTree(merged)

    def _try_align(self, scan_xy, pred_T):
        res = _icp_2d(scan_xy, self._submap_tree, pred_T, max_dist=0.75, trim_q=0.88)
        if res is not None:
            return res[0]
        px, py, pyaw = _pose_to_xyyaw(pred_T)
        best = None
        for dyaw in (-0.06, 0.06, -0.14, 0.14):
            cand_T = _se2_matrix(px, py, pyaw + dyaw)
            r = _icp_2d(scan_xy, self._submap_tree, cand_T, max_dist=1.05, trim_q=0.88)
            if r is not None and (best is None or r[2] < best[2]):
                best = r
        return best[0] if best is not None else None

    def step(self, stamp, points_base, dz):
        """Process one LiDAR frame (already in base_link) and update pose/map."""
        r = np.hypot(points_base[:, 0], points_base[:, 1])
        keep = (r > 2.0) & (r < 32.0) & (dz > 0.20) & (dz < 3.0)
        scan = downsample_2d(points_base[keep, :2], self.voxel_step)
        if len(scan) < 18:
            self.rejected += 1
            return False

        if not self.keyframes:
            self.keyframes.append({'pose': self.pose.copy(), 'scan': scan, 'stamp': stamp})
            self._rebuild_submap()
            self.trajectory.append([stamp, 0.0, 0.0, 0.0])
            self.last_stamp = stamp
            return True

        dt = float(np.clip(stamp - self.last_stamp, 0.04, 0.60)) if self.last_stamp is not None else 0.1
        pred_T = self.pose @ _se2_matrix(self.vx * dt, self.vy * dt, self.omega * dt)
        new_T = self._try_align(scan, pred_T)
        if new_T is None:
            self.rejected += 1
            self.last_stamp = stamp
            return False

        delta = np.linalg.inv(self.pose) @ new_T
        dx_loc, dy_loc, dyaw_loc = _pose_to_xyyaw(delta)
        step_dist = float(np.hypot(dx_loc, dy_loc))
        if step_dist > 1.8:
            self.rejected += 1
            self.last_stamp = stamp
            return False

        self.vx = 0.6 * (dx_loc / dt) + 0.4 * self.vx
        self.vy = 0.6 * (dy_loc / dt) + 0.4 * self.vy
        self.omega = 0.6 * (dyaw_loc / dt) + 0.4 * self.omega
        self.last_stamp = stamp

        self.travel_dist += step_dist
        self.pose = new_T
        x, y, yaw = _pose_to_xyyaw(self.pose)
        self.trajectory.append([stamp, x, y, yaw])

        last_kf = self.keyframes[-1]['pose']
        rel_dx, rel_dy, rel_dyaw = _relative_se2(last_kf, self.pose)
        kf_d = float(np.hypot(rel_dx, rel_dy))
        if kf_d >= self.kf_dist or abs(rel_dyaw) >= self.kf_angle:
            prev_idx = len(self.keyframes) - 1
            self.keyframes.append({'pose': self.pose.copy(), 'scan': scan, 'stamp': stamp})
            self.odom_edges.append((prev_idx, prev_idx + 1, rel_dx, rel_dy, rel_dyaw, 10.0, 25.0))
            self._rebuild_submap()
            if (self.travel_dist > 115.0 and len(self.keyframes) > 60
                    and len(self.loop_edges) < 8
                    and (prev_idx + 1 - self._last_loop_kf) >= 3):
                self._check_loop_closure()
        return True

    def _check_loop_closure(self):
        """Detect return near early keyframes and run SE(2) Gauss-Newton PGO."""
        cur_idx = len(self.keyframes) - 1
        cur_kf = self.keyframes[cur_idx]
        cur_xy = cur_kf['pose'][:2, 2]
        anchor_window = self.keyframes[:min(20, len(self.keyframes) // 3)]
        anchor_pts = [kf['scan'] @ kf['pose'][:2, :2].T + kf['pose'][:2, 2] for kf in anchor_window]
        anchor_tree = cKDTree(downsample_2d(np.vstack(anchor_pts), self.voxel_step))

        dists_a = [float(np.hypot(cur_xy[0] - kf['pose'][0, 2], cur_xy[1] - kf['pose'][1, 2]))
                   for kf in anchor_window]
        best_a_idx = int(np.argmin(dists_a))
        if dists_a[best_a_idx] > 12.0:
            return
        best_akf = anchor_window[best_a_idx]

        best = None
        cx, cy, cyaw = _pose_to_xyyaw(cur_kf['pose'])
        ax, ay, ayaw = _pose_to_xyyaw(best_akf['pose'])
        for bx, by, byaw in ((cx, cy, cyaw), (ax, ay, ayaw)):
            for ddx in (-1.0, 0.0, 1.0):
                for ddy in (-1.0, 0.0, 1.0):
                    for ddyaw in (-0.15, 0.0, 0.15):
                        cand = _se2_matrix(bx + ddx, by + ddy, byaw + ddyaw)
                        r = _icp_2d(cur_kf['scan'], anchor_tree, cand, max_dist=1.5, max_iter=25, trim_q=0.78)
                        if r is not None and r[1] >= 0.48 and r[2] <= 0.22:
                            if best is None or r[2] < best[2]:
                                best = r
        if best is None:
            return

        closed_T, inlier_ratio, mean_err = best
        if self.raw_trajectory is None:
            self.raw_trajectory = np.array(self.trajectory, dtype=np.float64)

        # Edge from anchor keyframe best_a_idx to cur_idx
        mdx, mdy, mdyaw = _relative_se2(best_akf['pose'], closed_T)
        self.loop_edges.append((best_a_idx, cur_idx, mdx, mdy, mdyaw, 60.0, 120.0))
        self._last_loop_kf = cur_idx

        init_poses = np.array([_pose_to_xyyaw(kf['pose']) for kf in self.keyframes], dtype=np.float64)
        opt_poses = optimize_pose_graph(init_poses, self.odom_edges, self.loop_edges, iterations=12)

        for k, kf in enumerate(self.keyframes):
            kf['pose'] = _se2_matrix(opt_poses[k, 0], opt_poses[k, 1], opt_poses[k, 2])

        # Re-interpolate dense trajectory timestamps cleanly from optimized keyframes
        kf_stamps = np.array([kf['stamp'] for kf in self.keyframes], dtype=np.float64)
        kf_sin = np.sin(opt_poses[:, 2])
        kf_cos = np.cos(opt_poses[:, 2])
        for row in self.trajectory:
            t = row[0]
            row[1] = float(np.interp(t, kf_stamps, opt_poses[:, 0]))
            row[2] = float(np.interp(t, kf_stamps, opt_poses[:, 1]))
            row[3] = float(math.atan2(
                np.interp(t, kf_stamps, kf_sin),
                np.interp(t, kf_stamps, kf_cos),
            ))

        self.pose = self.keyframes[-1]['pose'].copy()
        self._rebuild_submap()
        dx_raw = float(opt_poses[-1, 0] - cx)
        dy_raw = float(opt_poses[-1, 1] - cy)
        dyaw = _wrap_angle(float(opt_poses[-1, 2]) - cyaw)
        self.loop_closed = True
        self.loop_info = {
            'kf_index': cur_idx,
            'loop_edges': len(self.loop_edges),
            'dx': dx_raw,
            'dy': dy_raw,
            'dyaw_deg': math.degrees(dyaw),
            'inlier_ratio': inlier_ratio,
            'mean_err': mean_err,
        }

    def build_map(self):
        """Return globally aligned 2D landmark points from all keyframes."""
        if not self.keyframes:
            return np.empty((0, 2), dtype=np.float64)
        pts = [kf['scan'] @ kf['pose'][:2, :2].T + kf['pose'][:2, 2] for kf in self.keyframes]
        return downsample_2d(np.vstack(pts), self.voxel_step)

    def build_occupancy_grid(self, resolution=0.20, padding=4.0):
        """Build 2D OccupancyGrid (-1=unknown, 0=free, 100=occupied) from keyframes."""
        if not self.keyframes:
            return np.empty((0, 0), dtype=np.int8), (0.0, 0.0), resolution

        kf_xy = np.array([kf['pose'][:2, 2] for kf in self.keyframes], dtype=np.float64)
        hit_list = [kf['scan'] @ kf['pose'][:2, :2].T + kf['pose'][:2, 2] for kf in self.keyframes]
        all_hits = np.vstack(hit_list)
        all_pts = np.vstack([kf_xy, all_hits])

        xmin, ymin = all_pts.min(axis=0) - padding
        xmax, ymax = all_pts.max(axis=0) + padding
        w = max(int(math.ceil((xmax - xmin) / resolution)), 1)
        h = max(int(math.ceil((ymax - ymin) / resolution)), 1)
        grid = np.full((h, w), -1, dtype=np.int8)

        # Ray-carve free space from keyframe poses to hit points
        ts = np.linspace(0.0, 0.94, 48, dtype=np.float64)[None, :, None]
        for kf, hits in zip(self.keyframes, hit_list):
            if len(hits) == 0:
                continue
            sub = hits[::2]
            ox, oy = kf['pose'][0, 2], kf['pose'][1, 2]
            orig = np.array([ox, oy], dtype=np.float64)
            rays = orig[None, None, :] + ts * (sub[:, None, :] - orig[None, None, :])
            flat = rays.reshape(-1, 2)
            gx = np.floor((flat[:, 0] - xmin) / resolution).astype(np.int32)
            gy = np.floor((flat[:, 1] - ymin) / resolution).astype(np.int32)
            valid = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            grid[gy[valid], gx[valid]] = 0

        # Mark occupied cells last so hits overwrite free cells cleanly
        hx = np.floor((all_hits[:, 0] - xmin) / resolution).astype(np.int32)
        hy = np.floor((all_hits[:, 1] - ymin) / resolution).astype(np.int32)
        hvalid = (hx >= 0) & (hx < w) & (hy >= 0) & (hy < h)
        grid[hy[hvalid], hx[hvalid]] = 100
        return grid, (float(xmin), float(ymin)), float(resolution)
