#!/usr/bin/env python3
"""Run full-lap headless perception + 2D LiDAR SLAM demo and render docs/media visuals."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
from PIL import Image as PilImage, ImageDraw, ImageFont
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray
from baja_sim_interfaces.msg import RoadBoundaryArray

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'algorithms' / 'baja_perception_fusion'))

from baja_perception_fusion.camera_fusion import decode_image
from baja_perception_fusion.ground import estimate_ground, extract_xyz
from baja_perception_fusion.slam_2d import Slam2D


CLASS_COLORS = {
    'box': (255, 175, 65),
    'barrel': (50, 220, 150),
    'cone': (255, 115, 45),
    'person': (80, 175, 255),
    'traffic_light_red': (255, 70, 85),
    'speed_limit_20': (235, 235, 245),
    'unknown_obstacle': (190, 190, 200),
}


def _load_font(size):
    for p in (
        '/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
    ):
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def _stamp_sec(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def _interp_gt_xy(gt_poses, stamps):
    """Interpolate ground-truth XY at given timestamps."""
    gt = np.array(gt_poses, dtype=np.float64)
    if len(gt) < 2:
        return np.zeros((len(stamps), 2), dtype=np.float64)
    gx = np.interp(stamps, gt[:, 0], gt[:, 1])
    gy = np.interp(stamps, gt[:, 0], gt[:, 2])
    return np.column_stack([gx, gy])


def _align_to_world(traj_txyyaw, gt_poses):
    """Transform SLAM local-origin trajectory into world frame using initial GT pose."""
    if len(traj_txyyaw) == 0 or len(gt_poses) == 0:
        return np.empty((0, 4), dtype=np.float64)
    tr = np.array(traj_txyyaw, dtype=np.float64)
    gt0 = gt_poses[0]  # [t, x, y, yaw]
    c, s = math.cos(gt0[3]), math.sin(gt0[3])
    R = np.array([[c, -s], [s, c]], dtype=np.float64)
    xy_w = tr[:, 1:3] @ R.T + np.array([gt0[1], gt0[2]])
    yaw_w = tr[:, 3] + gt0[3]
    return np.column_stack([tr[:, 0], xy_w, yaw_w])


def _compute_ate(aligned_traj, gt_poses):
    if len(aligned_traj) < 2 or len(gt_poses) < 2:
        return np.zeros(0), None, None
    gt_xy = _interp_gt_xy(gt_poses, aligned_traj[:, 0])
    errs = np.linalg.norm(aligned_traj[:, 1:3] - gt_xy, axis=1)
    return errs, float(np.sqrt(np.mean(errs ** 2))), float(np.max(errs))


class DemoCollector(Node):
    def __init__(self, capture_interval=3.4):
        super().__init__('baja_perception_slam_demo')
        self.slam = Slam2D(voxel_step=0.15, kf_dist=0.55, kf_angle_deg=6.0, submap_window=65)
        self.capture_interval = capture_interval
        self.last_capture_t = -10.0

        self.gt_poses = []
        self.latest_img = None
        self.K = None
        self.latest_pred = None
        self.latest_truth = None
        self.latest_bnd_pred = None
        self.latest_bnd_truth = None
        self.latest_summary = None
        self.frames = []
        self.sim_time = 0.0

        # Nominal extrinsics matching scenario.yaml (for sensor-only SLAM & visualization)
        self.t_lidar = np.array([0.0, 0.0, 1.043], dtype=np.float64)
        self.rot_cb = Rotation.from_euler('xyz', [-math.pi / 2, 0.0, -math.pi / 2]).as_matrix().T
        self.t_cb = -self.rot_cb @ np.array([1.25, 0.0, 0.743], dtype=np.float64)

        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Image, '/sensors/front_camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/sensors/front_camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        self.create_subscription(Detection3DArray, '/perception/objects_3d', self.on_pred, 10)
        self.create_subscription(Detection3DArray, '/ground_truth/eligible_objects', self.on_truth, 10)
        self.create_subscription(RoadBoundaryArray, '/perception/road_boundaries', self.on_bnd_pred, 10)
        self.create_subscription(RoadBoundaryArray, '/ground_truth/road_boundaries', self.on_bnd_truth, 10)
        self.create_subscription(String, '/evaluation/summary', self.on_summary, 10)

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def on_image(self, msg):
        img = decode_image(msg)
        if img is not None:
            self.latest_img = img

    def on_odom(self, msg):
        t = _stamp_sec(msg)
        self.sim_time = max(self.sim_time, t)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
        self.gt_poses.append([t, float(p.x), float(p.y), float(yaw)])

    def on_pred(self, msg):
        self.latest_pred = msg

    def on_truth(self, msg):
        self.latest_truth = msg

    def on_bnd_pred(self, msg):
        self.latest_bnd_pred = msg

    def on_bnd_truth(self, msg):
        self.latest_bnd_truth = msg

    def on_summary(self, msg):
        try:
            self.latest_summary = json.loads(msg.data)
        except Exception:
            pass

    def on_cloud(self, msg):
        t = _stamp_sec(msg)
        self.sim_time = max(self.sim_time, t)
        pts_base = extract_xyz(msg) + self.t_lidar
        if len(pts_base) == 0:
            return
        dz, _, _ = estimate_ground(pts_base)
        self.slam.step(t, pts_base, dz)

        if t - self.last_capture_t >= self.capture_interval and self.latest_img is not None:
            self.last_capture_t = t
            self._capture_frame(t, pts_base)

    def _capture_frame(self, t, pts_base):
        preds = []
        if self.latest_pred is not None:
            for d in self.latest_pred.detections:
                c = d.bbox.center.position
                s = d.bbox.size
                cls_id = d.results[0].hypothesis.class_id if d.results else 'unknown_obstacle'
                preds.append(([c.x, c.y, c.z], [s.x, s.y, s.z], cls_id))
        truths = []
        if self.latest_truth is not None:
            for d in self.latest_truth.detections:
                c = d.bbox.center.position
                s = d.bbox.size
                cls_id = d.results[0].hypothesis.class_id if d.results else 'unknown_obstacle'
                truths.append(([c.x, c.y, c.z], [s.x, s.y, s.z], cls_id))
        b_pred = []
        if self.latest_bnd_pred is not None:
            for b in self.latest_bnd_pred.boundaries:
                b_pred.append((b.side, [[p.x, p.y] for p in b.points]))
        b_truth = []
        if self.latest_bnd_truth is not None:
            for b in self.latest_bnd_truth.boundaries:
                b_truth.append((b.side, [[p.x, p.y] for p in b.points]))

        r = np.hypot(pts_base[:, 0], pts_base[:, 1])
        bev_pts = pts_base[(r <= 32.0) & (pts_base[:, 2] > -0.45), :2][::3].copy()
        self.frames.append({
            't': t,
            'img': self.latest_img.copy(),
            'bev_pts': bev_pts,
            'preds': preds,
            'truths': truths,
            'b_pred': b_pred,
            'b_truth': b_truth,
            'summary': json.loads(json.dumps(self.latest_summary)) if self.latest_summary else None,
        })


def _project_pt(pt_base, rot_cb, t_cb, K):
    p_cam = rot_cb @ np.array(pt_base, dtype=np.float64) + t_cb
    if p_cam[2] <= 0.6:
        return None
    u = float(K[0, 0] * p_cam[0] / p_cam[2] + K[0, 2])
    v = float(K[1, 1] * p_cam[1] / p_cam[2] + K[1, 2])
    return u, v


def _render_frame_pair(frame, rot_cb, t_cb, K, fonts):
    f_lg, f_sm = fonts
    W, H = 1080, 420
    canvas = PilImage.new('RGB', (W, H), (16, 20, 28))
    draw = ImageDraw.Draw(canvas)

    # Left panel: Front camera 600x338
    cam_w, cam_h = 600, 338
    cam_im = PilImage.fromarray(frame['img']).resize((cam_w, cam_h), PilImage.BILINEAR)
    canvas.paste(cam_im, (14, 52))
    sx_im, sy_im = cam_w / 1280.0, cam_h / 720.0

    # Overlay predicted boundaries & 3D boxes projected onto camera
    for side, pts in frame['b_pred']:
        col = (65, 165, 255) if side == 1 else (255, 95, 95)
        proj = []
        for x, y in pts:
            uv = _project_pt([x, y, -0.457], rot_cb, t_cb, K)
            if uv is not None:
                px, py = 14 + uv[0] * sx_im, 52 + uv[1] * sy_im
                if 14 <= px <= 14 + cam_w and 52 <= py <= 52 + cam_h:
                    proj.append((px, py))
        if len(proj) >= 2:
            draw.line(proj, fill=col, width=3)

    for ctr, sz, cls_id in frame['preds']:
        cx, cy, cz = ctr
        dx, dy, dz = sz[0] * 0.5, sz[1] * 0.5, sz[2] * 0.5
        corners = [
            [cx - dx, cy - dy, cz - dz], [cx + dx, cy - dy, cz - dz],
            [cx + dx, cy + dy, cz - dz], [cx - dx, cy + dy, cz - dz],
            [cx - dx, cy - dy, cz + dz], [cx + dx, cy - dy, cz + dz],
            [cx + dx, cy + dy, cz + dz], [cx - dx, cy + dy, cz + dz],
        ]
        uvs = [_project_pt(c, rot_cb, t_cb, K) for c in corners]
        valid = [u for u in uvs if u is not None]
        if len(valid) < 4:
            continue
        xs = [14 + u[0] * sx_im for u in valid]
        ys = [52 + u[1] * sy_im for u in valid]
        x0, x1 = max(14, min(xs)), min(14 + cam_w, max(xs))
        y0, y1 = max(52, min(ys)), min(52 + cam_h, max(ys))
        if x1 - x0 < 4 or y1 - y0 < 4:
            continue
        col = CLASS_COLORS.get(cls_id, (255, 180, 60))
        draw.rectangle([x0, y0, x1, y1], outline=col, width=2)
        draw.rectangle([x0, max(52, y0 - 14), min(14 + cam_w, x0 + len(cls_id) * 7 + 8), max(52, y0)], fill=col)
        draw.text((x0 + 3, max(52, y0 - 13)), cls_id, fill=(10, 14, 20), font=f_sm)

    # Right panel: BEV 438x338 (x in [-2, 32], y in [-16, 16])
    bx0, by0, bw, bh = 628, 52, 438, 338
    draw.rectangle([bx0, by0, bx0 + bw, by0 + bh], fill=(22, 27, 37), outline=(55, 65, 85), width=1)

    def to_bev(x, y):
        # x forward -> up, y left -> left
        px = bx0 + bw * 0.5 - (y / 32.0) * bw
        py = by0 + bh - ((x + 2.0) / 34.0) * bh
        return px, py

    # Grid circles (clipped to BEV panel)
    for rad in (10, 20, 30):
        pts_arc = [to_bev(rad * math.cos(a), rad * math.sin(a)) for a in np.linspace(-1.3, 1.3, 30)]
        pts_arc = [p for p in pts_arc if bx0 + 2 <= p[0] <= bx0 + bw - 2 and by0 + 2 <= p[1] <= by0 + bh - 2]
        if len(pts_arc) >= 2:
            draw.line(pts_arc, fill=(40, 48, 62), width=1)

    for px, py in frame['bev_pts']:
        u, v = to_bev(px, py)
        if bx0 <= u < bx0 + bw and by0 <= v < by0 + bh:
            draw.point((u, v), fill=(115, 130, 155))

    for side, pts in frame['b_truth']:
        col = (35, 95, 155) if side == 1 else (155, 55, 55)
        bpts = [to_bev(p[0], p[1]) for p in pts]
        bpts = [p for p in bpts if bx0 + 2 <= p[0] <= bx0 + bw - 2 and by0 + 2 <= p[1] <= by0 + bh - 2]
        if len(bpts) >= 2:
            draw.line(bpts, fill=col, width=2)
    for side, pts in frame['b_pred']:
        col = (65, 185, 255) if side == 1 else (255, 90, 90)
        bpts = [to_bev(p[0], p[1]) for p in pts]
        bpts = [p for p in bpts if bx0 + 2 <= p[0] <= bx0 + bw - 2 and by0 + 2 <= p[1] <= by0 + bh - 2]
        if len(bpts) >= 2:
            draw.line(bpts, fill=col, width=3)

    for ctr, sz, _ in frame['truths']:
        p0 = to_bev(ctr[0] + sz[0] * 0.5, ctr[1] + sz[1] * 0.5)
        p1 = to_bev(ctr[0] - sz[0] * 0.5, ctr[1] - sz[1] * 0.5)
        x0, x1 = max(bx0 + 2, min(p0[0], p1[0])), min(bx0 + bw - 2, max(p0[0], p1[0]))
        y0, y1 = max(by0 + 2, min(p0[1], p1[1])), min(by0 + bh - 2, max(p0[1], p1[1]))
        if x1 > x0 and y1 > y0:
            draw.rectangle([x0, y0, x1, y1], outline=(70, 225, 115), width=2)
    for ctr, sz, _ in frame['preds']:
        p0 = to_bev(ctr[0] + sz[0] * 0.5, ctr[1] + sz[1] * 0.5)
        p1 = to_bev(ctr[0] - sz[0] * 0.5, ctr[1] - sz[1] * 0.5)
        x0, x1 = max(bx0 + 2, min(p0[0], p1[0])), min(bx0 + bw - 2, max(p0[0], p1[0]))
        y0, y1 = max(by0 + 2, min(p0[1], p1[1])), min(by0 + bh - 2, max(p0[1], p1[1]))
        if x1 > x0 and y1 > y0:
            draw.rectangle([x0, y0, x1, y1], outline=(255, 165, 45), width=2)

    # Vehicle ego marker
    vx, vy = to_bev(0.0, 0.0)
    draw.polygon([(vx, vy - 8), (vx - 6, vy + 6), (vx + 6, vy + 6)], fill=(255, 235, 85))

    # Header & HUD
    s = frame['summary'] or {}
    obj_f1 = (s.get('objectness') or {}).get('score_100') or 0.0
    sem_f1 = (s.get('semantic') or {}).get('score_100') or 0.0
    bnd_f1 = (s.get('boundary') or {}).get('score_100') or 0.0
    hud = (f"BajaSimTest | Sensor Fusion Perception (t={frame['t']:.1f}s)   "
           f"Obj F1: {obj_f1:.1f}   Cls F1: {sem_f1:.1f}   Bnd F1: {bnd_f1:.1f}")
    draw.text((16, 14), hud, fill=(235, 242, 255), font=f_lg)
    draw.text((16, 396), "Camera + 3D Projection + Boundaries", fill=(160, 175, 195), font=f_sm)
    draw.text((630, 396), "BEV: Green=GT  Orange=Pred  Blue/Red=L/R Boundary", fill=(160, 175, 195), font=f_sm)
    return canvas


def _render_eval_overview(summary, best_frame, out_path, fonts):
    f_lg, f_sm = fonts
    W, H = 1200, 680
    im = PilImage.new('RGB', (W, H), (16, 20, 28))
    d = ImageDraw.Draw(im)

    d.text((28, 20), "BajaSimTest Full-Lap Perception Benchmark (Seed 42, 2.0 m/s, 152.8 m Loop)",
           fill=(240, 246, 255), font=f_lg)

    # Top-left: Core F1 bars
    d.rectangle([28, 62, 580, 295], fill=(22, 27, 37), outline=(55, 65, 85))
    d.text((44, 74), "Task F1 Scores (0 - 100)", fill=(200, 215, 235), font=f_lg)
    metrics = [
        ("3D Objectness", summary['objectness']['score_100'] or 0.0, (255, 165, 55)),
        ("Semantic Class", summary['semantic']['score_100'] or 0.0, (80, 185, 255)),
        ("Road Boundary", summary['boundary']['score_100'] or 0.0, (70, 225, 130)),
    ]
    for i, (label, val, col) in enumerate(metrics):
        y = 115 + i * 54
        d.text((44, y), label, fill=(220, 230, 245), font=f_sm)
        d.rectangle([190, y - 2, 510, y + 20], fill=(35, 42, 55))
        bar_w = int(320 * min(max(val, 0.0), 100.0) / 100.0)
        d.rectangle([190, y - 2, 190 + bar_w, y + 20], fill=col)
        d.text((520, y), f"{val:.1f}", fill=col, font=f_lg)

    # Bottom-left: Per-class F1 breakdown
    d.rectangle([28, 315, 580, 652], fill=(22, 27, 37), outline=(55, 65, 85))
    d.text((44, 327), "Per-Class Semantic F1 & Key Error Metrics", fill=(200, 215, 235), font=f_lg)
    classes = ['traffic_light_red', 'speed_limit_20', 'person', 'box', 'barrel', 'cone']
    per_cls = summary.get('per_class', {})
    for i, c in enumerate(classes):
        y = 365 + i * 36
        val = (per_cls.get(c) or {}).get('score_100') or 0.0
        col = CLASS_COLORS.get(c, (200, 200, 200))
        d.text((44, y), c, fill=(220, 230, 245), font=f_sm)
        d.rectangle([205, y - 2, 505, y + 16], fill=(35, 42, 55))
        d.rectangle([205, y - 2, 205 + int(300 * val / 100.0), y + 16], fill=col)
        d.text((515, y), f"{val:.1f}", fill=col, font=f_sm)

    ce = summary.get('mean_center_error_m') or 0.0
    se = summary.get('mean_size_absolute_error_m') or 0.0
    be = (summary.get('boundary') or {}).get('mean_error_on_covered_points_m') or 0.0
    lat = (summary.get('mean_simulation_latency_s') or 0.0) * 1000.0
    d.text((44, 595), f"Center Err: {ce:.3f} m   Size Err: {se:.3f} m   Bnd Err: {be:.3f} m",
           fill=(170, 215, 255), font=f_sm)
    d.text((44, 620), f"Frames: {summary['frames']}   Invalid Msgs: {summary['invalid_messages']}   Sim Latency: {lat:.1f} ms",
           fill=(170, 215, 255), font=f_sm)

    # Right: Best BEV + Camera snapshot
    d.rectangle([600, 62, 1172, 652], fill=(22, 27, 37), outline=(55, 65, 85))
    d.text((616, 74), f"Representative Scene Snapshot (t={best_frame['t']:.1f}s)", fill=(200, 215, 235), font=f_lg)
    cam_im = PilImage.fromarray(best_frame['img']).resize((540, 304), PilImage.BILINEAR)
    im.paste(cam_im, (616, 108))

    # Mini BEV below camera
    bx0, by0, bw, bh = 616, 428, 540, 206
    d.rectangle([bx0, by0, bx0 + bw, by0 + bh], fill=(15, 19, 27), outline=(50, 60, 78))
    for px, py in best_frame['bev_pts']:
        u = bx0 + bw * (px + 2.0) / 34.0
        v = by0 + bh * 0.5 - (py / 28.0) * bh
        if bx0 <= u < bx0 + bw and by0 <= v < by0 + bh:
            d.point((u, v), fill=(120, 135, 160))
    for side, pts in best_frame['b_pred']:
        col = (65, 185, 255) if side == 1 else (255, 90, 90)
        bpts = [(bx0 + bw * (p[0] + 2.0) / 34.0, by0 + bh * 0.5 - (p[1] / 28.0) * bh) for p in pts]
        bpts = [p for p in bpts if bx0 + 2 <= p[0] <= bx0 + bw - 2 and by0 + 2 <= p[1] <= by0 + bh - 2]
        if len(bpts) >= 2:
            d.line(bpts, fill=col, width=3)
    for ctr, sz, _ in best_frame['truths']:
        u, v = bx0 + bw * (ctr[0] + 2.0) / 34.0, by0 + bh * 0.5 - (ctr[1] / 28.0) * bh
        if bx0 + 8 <= u <= bx0 + bw - 8 and by0 + 8 <= v <= by0 + bh - 8:
            d.rectangle([u - 7, v - 7, u + 7, v + 7], outline=(70, 225, 115), width=2)
    for ctr, sz, _ in best_frame['preds']:
        u, v = bx0 + bw * (ctr[0] + 2.0) / 34.0, by0 + bh * 0.5 - (ctr[1] / 28.0) * bh
        if bx0 + 8 <= u <= bx0 + bw - 8 and by0 + 8 <= v <= by0 + bh - 8:
            d.rectangle([u - 5, v - 5, u + 5, v + 5], outline=(255, 165, 45), width=2)
    d.text((624, 434), "Forward BEV (Left->Right): Green=GT, Orange=Pred, Blue/Red=Boundaries", fill=(165, 180, 200), font=f_sm)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    im.save(out_path, optimize=True)


def _render_slam_plot(map_world, raw_world, closed_world, gt_poses, ate_errs, rmse_raw, rmse_closed, loop_info, occ_grid_world, out_path, fonts):
    f_lg, f_sm = fonts
    W, H = 1200, 620
    im = PilImage.new('RGB', (W, H), (16, 20, 28))
    d = ImageDraw.Draw(im)

    d.text((28, 20), "Full-Lap 2D LiDAR SLAM (Sensor-Only Scan-to-Submap ICP + SE(2) PGO + Occupancy Grid)",
           fill=(240, 246, 255), font=f_lg)

    # Left: 2D Map & Trajectory (720x520)
    mx0, my0, mw, mh = 28, 62, 720, 530
    d.rectangle([mx0, my0, mx0 + mw, my0 + mh], fill=(22, 27, 37), outline=(55, 65, 85))

    gt = np.array(gt_poses, dtype=np.float64)
    all_pts = [gt[:, 1:3], closed_world[:, 1:3]]
    if len(map_world):
        all_pts.append(map_world)
    cat = np.vstack(all_pts)
    xmin, ymin = cat.min(axis=0) - 4.0
    xmax, ymax = cat.max(axis=0) + 4.0
    scale = min((mw - 40) / max(xmax - xmin, 1.0), (mh - 40) / max(ymax - ymin, 1.0))
    ox = mx0 + (mw - (xmax - xmin) * scale) * 0.5
    oy = my0 + (mh - (ymax - ymin) * scale) * 0.5

    def to_px(x, y):
        return ox + (x - xmin) * scale, oy + (ymax - y) * scale

    # Draw 2D Occupancy Grid cells (free corridor + occupied walls)
    if occ_grid_world is not None:
        free_xy, occ_xy = occ_grid_world
        for x, y in free_xy:
            u, v = to_px(x, y)
            if mx0 + 2 <= u < mx0 + mw - 2 and my0 + 2 <= v < my0 + mh - 2:
                d.rectangle([u - 1, v - 1, u + 1, v + 1], fill=(32, 42, 58))
        for x, y in occ_xy:
            u, v = to_px(x, y)
            if mx0 + 2 <= u < mx0 + mw - 2 and my0 + 2 <= v < my0 + mh - 2:
                d.rectangle([u - 1, v - 1, u + 1, v + 1], fill=(135, 165, 200))
    else:
        for x, y in map_world:
            u, v = to_px(x, y)
            if mx0 <= u < mx0 + mw and my0 <= v < my0 + mh:
                d.point((u, v), fill=(95, 115, 145))

    d.line([to_px(r[1], r[2]) for r in gt[::4]], fill=(70, 225, 125), width=3)
    if len(raw_world):
        d.line([to_px(r[1], r[2]) for r in raw_world], fill=(255, 165, 55), width=2)
    d.line([to_px(r[1], r[2]) for r in closed_world], fill=(80, 185, 255), width=3)

    sx, sy = to_px(gt[0, 1], gt[0, 2])
    d.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], fill=(255, 235, 85))
    d.text((44, 74), "Green: Ground Truth   Orange: Raw Odometry   Blue: Loop-Closed SLAM   Dots: 2D Map",
           fill=(195, 210, 230), font=f_sm)

    # Right: ATE Error over time & stats
    px0, py0, pw, ph = 770, 62, 402, 530
    d.rectangle([px0, py0, px0 + pw, py0 + ph], fill=(22, 27, 37), outline=(55, 65, 85))
    d.text((px0 + 16, py0 + 14), "Absolute Trajectory Error (ATE)", fill=(200, 215, 235), font=f_lg)

    gx0, gy0, gw, gh = px0 + 42, py0 + 60, pw - 62, 240
    d.rectangle([gx0, gy0, gx0 + gw, gy0 + gh], fill=(15, 19, 27), outline=(50, 60, 78))
    max_e = max(float(np.max(ate_errs)) if len(ate_errs) else 1.0, 0.5)
    t_arr = closed_world[:, 0]
    t0, t1 = float(t_arr[0]), max(float(t_arr[-1]), float(t_arr[0]) + 1.0)
    curve = [
        (gx0 + (t - t0) / (t1 - t0) * gw, gy0 + gh - (e / (max_e * 1.1)) * gh)
        for t, e in zip(t_arr, ate_errs)
    ]
    if len(curve) >= 2:
        d.line(curve, fill=(80, 185, 255), width=2)
    d.text((gx0, gy0 + gh + 8), f"Time: 0 -> {t1:.1f}s (max ATE {max_e:.2f} m)", fill=(165, 180, 200), font=f_sm)

    lines = [
        f"Map Landmarks : {len(map_world)} pts",
        f"Tracked Poses : {len(closed_world)}",
        f"Raw ATE RMSE  : {rmse_raw:.3f} m" if rmse_raw is not None else "Raw ATE RMSE  : N/A",
        f"Closed RMSE   : {rmse_closed:.3f} m" if rmse_closed is not None else "Closed RMSE   : N/A",
        f"Loop Closure  : {'YES' if loop_info else 'NO'}",
    ]
    if loop_info:
        lines.append(f"Loop Shift    : dx={loop_info['dx']:+.2f}m dy={loop_info['dy']:+.2f}m")
        lines.append(f"Loop Yaw Fix  : {loop_info['dyaw_deg']:+.2f} deg")
    for idx, line in enumerate(lines):
        d.text((px0 + 18, py0 + 340 + idx * 24), line, fill=(225, 235, 248), font=f_sm)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    im.save(out_path, optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--speed', type=float, default=2.0)
    parser.add_argument('--sim-seconds', type=float, default=82.0)
    parser.add_argument('--wall-timeout', type=float, default=380.0)
    parser.add_argument('--output', type=Path, default=ROOT / 'generated' / 'demo_run')
    parser.add_argument('--no-media', action='store_true')
    args = parser.parse_args()

    out_dir = args.output.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, GZ_PARTITION='baja_demo', ROS_DOMAIN_ID='73')
    os.environ.update(GZ_PARTITION='baja_demo', ROS_DOMAIN_ID='73')

    log_f = (out_dir / 'demo_sim.log').open('w')
    cmd = [
        str(ROOT / 'run.sh'), '--headless', '--algorithm', 'baja_perception_fusion',
        '--seed', str(args.seed), '--speed', str(args.speed), '--run-dir', str(out_dir),
    ]
    proc = subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=log_f, stderr=subprocess.STDOUT, start_new_session=True)

    rclpy.init()
    node = DemoCollector(capture_interval=max(2.0, args.sim_seconds / 24.0))
    t_start = time.monotonic()
    try:
        while time.monotonic() - t_start < args.wall_timeout and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.sim_time >= args.sim_seconds:
                break
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=10)
        log_f.close()

    # Load final summary from disk if available
    summary_path = out_dir / 'results' / 'summary.json'
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else (node.latest_summary or {})

    closed_world = _align_to_world(node.slam.trajectory, node.gt_poses)
    raw_src = node.slam.raw_trajectory if node.slam.raw_trajectory is not None else node.slam.trajectory
    raw_world = _align_to_world(raw_src, node.gt_poses)
    errs_closed, rmse_closed, max_closed = _compute_ate(closed_world, node.gt_poses)
    _, rmse_raw, _ = _compute_ate(raw_world, node.gt_poses)

    map_pts = node.slam.build_map()
    if len(map_pts) and len(node.gt_poses):
        gt0 = node.gt_poses[0]
        c, s = math.cos(gt0[3]), math.sin(gt0[3])
        R = np.array([[c, -s], [s, c]], dtype=np.float64)
        map_world = map_pts @ R.T + np.array([gt0[1], gt0[2]])
    else:
        map_world = map_pts

    metrics = {
        'seed': args.seed,
        'speed_mps': args.speed,
        'sim_seconds': node.sim_time,
        'slam': {
            'poses': len(closed_world),
            'keyframes': len(node.slam.keyframes),
            'map_points': len(map_world),
            'rejected': node.slam.rejected,
            'loop_closed': node.slam.loop_closed,
            'loop_info': node.slam.loop_info,
            'raw_ate_rmse_m': rmse_raw,
            'closed_ate_rmse_m': rmse_closed,
            'closed_ate_max_m': max_closed,
        },
        'evaluation': summary,
    }
    (out_dir / 'demo_metrics.json').write_text(json.dumps(metrics, indent=2))

    if not args.no_media and node.frames and node.K is not None:
        fonts = (_load_font(15), _load_font(12))
        media_dir = ROOT / 'docs' / 'media'
        media_dir.mkdir(parents=True, exist_ok=True)

        gif_frames = [
            _render_frame_pair(fr, node.rot_cb, node.t_cb, node.K, fonts).quantize(colors=128)
            for fr in node.frames[:24]
        ]
        gif_frames[0].save(
            media_dir / 'perception_demo.gif',
            save_all=True,
            append_images=gif_frames[1:],
            duration=240,
            loop=0,
            optimize=True,
        )

        best_fr = max(node.frames, key=lambda fr: len(fr['preds']))
        if summary:
            _render_eval_overview(summary, best_fr, media_dir / 'evaluation_overview.png', fonts)

        occ_grid_world = None
        grid, (gx0, gy0), gres = node.slam.build_occupancy_grid(resolution=0.25)
        if grid.size and len(node.gt_poses):
            gt0 = node.gt_poses[0]
            c, s = math.cos(gt0[3]), math.sin(gt0[3])
            R = np.array([[c, -s], [s, c]], dtype=np.float64)
            t0 = np.array([gt0[1], gt0[2]])
            fy, fx = np.nonzero(grid == 0)
            oy_i, ox_i = np.nonzero(grid == 100)
            free_l = np.column_stack([gx0 + (fx + 0.5) * gres, gy0 + (fy + 0.5) * gres])[::2]
            occ_l = np.column_stack([gx0 + (ox_i + 0.5) * gres, gy0 + (oy_i + 0.5) * gres])
            occ_grid_world = (free_l @ R.T + t0, occ_l @ R.T + t0)

        _render_slam_plot(
            map_world, raw_world, closed_world, node.gt_poses,
            errs_closed, rmse_raw, rmse_closed, node.slam.loop_info, occ_grid_world,
            media_dir / 'slam_full_lap.png', fonts,
        )

    print(json.dumps(metrics, indent=2))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
