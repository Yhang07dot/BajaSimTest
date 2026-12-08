"""Pure-LiDAR 2D SLAM with dt-scaled submap ICP, keyframe management, and SE(2) loop closure."""
import math
import numpy as np
from scipy.spatial import cKDTree


def downsample_2d(points_xy, step=0.15):
    """Voxel-grid downsample Nx2 points."""
    if len(points_xy) == 0:
        return points_xy
    cells = np.floor(points_xy / step).astype(np.int64)
    _, idx = np.unique(cells, axis=0, return_index=True)
    return points_xy[idx]


def _se2_matrix(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]], dtype=np.float64)


def _pose_to_xyyaw(T):
    return float(T[0, 2]), float(T[1, 2]), float(math.atan2(T[1, 0], T[0, 0]))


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
    """LiDAR-only 2D scan-to-submap SLAM with dt-scaled prediction and SE(2) loop closure."""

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
        self.trajectory = []    # list of [stamp, x, y, yaw]
        self.travel_dist = 0.0
        self.rejected = 0
        self.loop_closed = False
        self.loop_info = None
        self.raw_trajectory = None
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

        # Exponential moving average of body-frame velocity
        self.vx = 0.6 * (dx_loc / dt) + 0.4 * self.vx
        self.vy = 0.6 * (dy_loc / dt) + 0.4 * self.vy
        self.omega = 0.6 * (dyaw_loc / dt) + 0.4 * self.omega
        self.last_stamp = stamp

        self.travel_dist += step_dist
        self.pose = new_T
        x, y, yaw = _pose_to_xyyaw(self.pose)
        self.trajectory.append([stamp, x, y, yaw])

        last_kf = self.keyframes[-1]['pose']
        rel_kf = np.linalg.inv(last_kf) @ self.pose
        kf_d = float(np.hypot(rel_kf[0, 2], rel_kf[1, 2]))
        kf_a = abs(math.atan2(rel_kf[1, 0], rel_kf[0, 0]))
        if kf_d >= self.kf_dist or kf_a >= self.kf_angle:
            self.keyframes.append({'pose': self.pose.copy(), 'scan': scan, 'stamp': stamp})
            self._rebuild_submap()
            if not self.loop_closed and self.travel_dist > 115.0 and len(self.keyframes) > 60:
                self._check_loop_closure()
        return True

    def _check_loop_closure(self):
        """Detect return near initial keyframes and distribute SE(2) drift across the loop."""
        cur_kf = self.keyframes[-1]
        cur_xy = cur_kf['pose'][:2, 2]
        anchor_window = self.keyframes[:min(15, len(self.keyframes) // 3)]
        anchor_pts = [kf['scan'] @ kf['pose'][:2, :2].T + kf['pose'][:2, 2] for kf in anchor_window]
        anchor_tree = cKDTree(downsample_2d(np.vstack(anchor_pts), self.voxel_step))

        dists_a = [float(np.hypot(cur_xy[0] - kf['pose'][0, 2], cur_xy[1] - kf['pose'][1, 2]))
                   for kf in anchor_window]
        best_a_idx = int(np.argmin(dists_a))
        if dists_a[best_a_idx] > 12.0:
            return
        best_akf = anchor_window[best_a_idx]

        # Multi-hypothesis ICP around both current pose and nearest anchor pose
        best = None
        cx, cy, cyaw = _pose_to_xyyaw(cur_kf['pose'])
        ax, ay, ayaw = _pose_to_xyyaw(best_akf['pose'])
        seeds = [(cx, cy, cyaw), (ax, ay, ayaw)]
        for bx, by, byaw in seeds:
            for ddx in (-1.0, 0.0, 1.0):
                for ddy in (-1.0, 0.0, 1.0):
                    for ddyaw in (-0.15, 0.0, 0.15):
                        cand = _se2_matrix(bx + ddx, by + ddy, byaw + ddyaw)
                        r = _icp_2d(cur_kf['scan'], anchor_tree, cand, max_dist=1.5, max_iter=25, trim_q=0.75)
                        if r is not None and r[1] >= 0.45 and r[2] <= 0.25:
                            if best is None or r[2] < best[2]:
                                best = r
        if best is None:
            return

        closed_T, inlier_ratio, mean_err = best
        self.raw_trajectory = np.array(self.trajectory, dtype=np.float64)

        dx_raw = float(closed_T[0, 2] - cx)
        dy_raw = float(closed_T[1, 2] - cy)
        yaw_closed = math.atan2(closed_T[1, 0], closed_T[0, 0])
        dyaw = math.atan2(math.sin(yaw_closed - cyaw), math.cos(yaw_closed - cyaw))

        # SE(2) re-integration: distribute yaw drift evenly across odometry steps, then linear XY residual
        tr = np.array(self.trajectory, dtype=np.float64)
        n_tr = len(tr)
        if n_tr >= 2:
            rel_steps = []
            for i in range(n_tr - 1):
                c0, s0 = math.cos(tr[i, 3]), math.sin(tr[i, 3])
                dp = tr[i + 1, 1:3] - tr[i, 1:3]
                d_loc = np.array([c0 * dp[0] + s0 * dp[1], -s0 * dp[0] + c0 * dp[1]])
                d_y = math.atan2(math.sin(tr[i + 1, 3] - tr[i, 3]),
                                 math.cos(tr[i + 1, 3] - tr[i, 3]))
                rel_steps.append((d_loc, d_y))

            new_tr = np.zeros_like(tr)
            new_tr[0] = tr[0]
            dy_step = dyaw / (n_tr - 1)
            for i, (d_loc, d_y) in enumerate(rel_steps):
                yaw_i = new_tr[i, 3]
                ci, si = math.cos(yaw_i), math.sin(yaw_i)
                new_tr[i + 1, 0] = tr[i + 1, 0]
                new_tr[i + 1, 1] = new_tr[i, 1] + ci * d_loc[0] - si * d_loc[1]
                new_tr[i + 1, 2] = new_tr[i, 2] + si * d_loc[0] + ci * d_loc[1]
                new_tr[i + 1, 3] = yaw_i + d_y + dy_step

            res_x = float(closed_T[0, 2] - new_tr[-1, 1])
            res_y = float(closed_T[1, 2] - new_tr[-1, 2])
            alphas = np.linspace(0.0, 1.0, n_tr)
            new_tr[:, 1] += alphas * res_x
            new_tr[:, 2] += alphas * res_y
            self.trajectory = new_tr.tolist()

            # Interpolate corrected keyframe poses from corrected trajectory
            tr_t = new_tr[:, 0]
            for kf in self.keyframes:
                kt = kf['stamp']
                kx = float(np.interp(kt, tr_t, new_tr[:, 1]))
                ky = float(np.interp(kt, tr_t, new_tr[:, 2]))
                kyaw = float(np.interp(kt, tr_t, new_tr[:, 3]))
                kf['pose'] = _se2_matrix(kx, ky, kyaw)

        self.pose = self.keyframes[-1]['pose'].copy()
        self.loop_closed = True
        self.loop_info = {
            'kf_index': len(self.keyframes) - 1,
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
