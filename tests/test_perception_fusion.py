"""Unit tests for baja_perception_fusion modules and 2D SLAM loop closure."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'algorithms' / 'baja_perception_fusion'))

from baja_perception_fusion.ground import estimate_ground
from baja_perception_fusion.camera_fusion import extract_camera_boundary_cones
from baja_perception_fusion.boundary import extract_boundaries
from baja_perception_fusion.detector import detect_objects
from baja_perception_fusion.slam_2d import Slam2D, optimize_pose_graph


def test_ground_estimation_uneven_terrain():
    gx, gy = np.meshgrid(np.linspace(3.0, 20.0, 40), np.linspace(-6.0, 6.0, 20))
    gz = -0.457 + 0.07 * np.sin((gx - 8.0) * 1.2)
    g_pts = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])
    obs_pts = np.array([
        [10.0, 2.0, -0.457 + 0.3],
        [10.1, 2.0, -0.457 + 0.5],
        [10.0, 2.1, -0.457 + 0.7],
    ])
    pts = np.vstack([g_pts, obs_pts])
    dz, _, ng = estimate_ground(pts)
    assert ng[-3:].all()
    assert np.mean(ng[:-3]) < 0.05
    assert np.all(dz[-3:] > 0.2)


def test_boundary_extraction_and_filtering_with_tall_fixture():
    # Generate left (y=+6) and right (y=-6) cones every 0.6 m from x=3..18
    pts_list = []
    for x in np.arange(3.0, 18.0, 0.6):
        for y in (6.0, -6.0):
            pts_list.append([x, y, -0.457 + 0.15])
            pts_list.append([x + 0.04, y, -0.457 + 0.26])
    # Add a tall traffic light right next to left boundary
    for z in np.linspace(-0.4, 2.4, 15):
        pts_list.append([12.0, 6.2, z])
    pts_list.extend([[12.0, 6.2, 2.45], [12.15, 6.2, 2.45]])
    # Add an on-road box
    for dx in (0.0, 0.25):
        for dy in (0.0, 0.25):
            for z in (-0.3, 0.1, 0.35):
                pts_list.append([10.0 + dx, -1.5 + dy, z])

    pts = np.array(pts_list, dtype=np.float64)
    gz = np.full(len(pts), -0.457)
    dz = pts[:, 2] - gz

    def fake_color(cl):
        cy = float(cl[:, 1].mean())
        if float(cl[:, 2].max()) > 1.5:
            return {'n_px': 20, 'blue': 0.0, 'red': 0.2, 'orange': 0.0, 'brown': 0.0,
                    'green': 0.0, 'white': 0.0, 'dark': 0.6, 'mean_r': 40.0}
        if abs(cy - 6.0) < 0.5:
            return {'n_px': 20, 'blue': 0.7, 'red': 0.0, 'orange': 0.0, 'brown': 0.0,
                    'green': 0.0, 'white': 0.0, 'dark': 0.0, 'mean_r': 20.0}
        if abs(cy + 6.0) < 0.5:
            return {'n_px': 20, 'blue': 0.0, 'red': 0.7, 'orange': 0.0, 'brown': 0.0,
                    'green': 0.0, 'white': 0.0, 'dark': 0.0, 'mean_r': 200.0}
        return {'n_px': 20, 'blue': 0.0, 'red': 0.0, 'orange': 0.0, 'brown': 0.7,
                'green': 0.0, 'white': 0.0, 'dark': 0.0, 'mean_r': 120.0}

    bnds, polys = extract_boundaries(pts, dz, gz, color_fn=fake_color)
    sides = {b['side'] for b in bnds}
    assert sides == {1, 2}

    dets = detect_objects(pts, dz, gz, polys, color_fn=fake_color)
    classes = {d['class_id'] for d in dets}
    assert 'box' in classes
    assert 'traffic_light_red' in classes
    # Boundary cones must not leak into obstacle detections
    assert len(dets) == 2


def test_slam_2d_tracks_and_closes_loop():
    rng = np.random.default_rng(7)
    # Create fixed 2D landmarks around a 40m x 20m oval at 0.5m spacing
    landmarks = []
    for x in np.arange(-5.0, 45.1, 0.5):
        landmarks.append([x, -6.0])
        landmarks.append([x, 26.0])
    for y in np.arange(-6.0, 26.1, 0.5):
        landmarks.append([-5.0, y])
        landmarks.append([45.0, y])
    for _ in range(45):
        landmarks.append([rng.uniform(0, 40), rng.uniform(-4, 24)])
    landmarks = np.array(landmarks, dtype=np.float64)

    # Smooth closed loop path (>110 m perimeter, ~0.2m step matching 10Hz @ 2m/s)
    poses = []
    for x in np.arange(0.0, 32.0, 0.2):
        poses.append((x, 0.0, 0.0))
    for a in np.linspace(-math.pi / 2, math.pi / 2, 150, endpoint=False):
        poses.append((32.0 + 10.0 * math.cos(a), 10.0 + 10.0 * math.sin(a), a + math.pi / 2))
    for x in np.arange(32.0, 0.0, -0.2):
        poses.append((x, 20.0, math.pi))
    for a in np.linspace(math.pi / 2, 3 * math.pi / 2, 150, endpoint=False):
        poses.append((0.0 + 10.0 * math.cos(a), 10.0 + 10.0 * math.sin(a), a + math.pi / 2))
    poses.append((0.0, 0.0, 0.0))

    slam = Slam2D(voxel_step=0.15, kf_dist=0.55, kf_angle_deg=6.0)
    for idx, (px, py, pyaw) in enumerate(poses):
        c, s = math.cos(pyaw), math.sin(pyaw)
        R = np.array([[c, -s], [s, c]])
        local_xy = (landmarks - np.array([px, py])) @ R
        r = np.hypot(local_xy[:, 0], local_xy[:, 1])
        vis = local_xy[(r > 2.0) & (r < 30.0)]
        pts3 = np.column_stack([vis, np.full(len(vis), 0.2)])
        dz = np.full(len(vis), 0.65)
        slam.step(idx * 0.4, pts3, dz)

    assert len(slam.trajectory) >= len(poses) - 5
    assert slam.rejected <= 5
    final_xy = np.array(slam.trajectory[-1][1:3])
    assert np.linalg.norm(final_xy) < 2.0


def test_column_wise_camera_boundary_cones_resolves_perspective_stripe():
    # Simulate distant blue (left, y=+6) & red (right, y=-6) cones forming continuous diagonal stripes
    h, w = 720, 1280
    img = np.full((h, w, 3), 100, dtype=np.uint8)
    K = np.array([[640.0, 0.0, 640.0], [0.0, 640.0, 360.0], [0.0, 0.0, 1.0]])
    from scipy.spatial.transform import Rotation
    rot_cb = Rotation.from_euler('xyz', [-math.pi / 2, 0.0, -math.pi / 2]).as_matrix().T
    t_cb = -rot_cb @ np.array([1.25, 0.0, 0.743])
    plane = np.array([0.0, 0.0, -0.457])

    for x in np.linspace(8.0, 26.0, 60):
        for y, col in ((6.0, (10, 40, 240)), (-6.0, (240, 15, 10))):
            p_cam = rot_cb @ np.array([x, y, -0.457]) + t_cb
            u = int(round(640.0 * p_cam[0] / p_cam[2] + 640.0))
            v = int(round(640.0 * p_cam[1] / p_cam[2] + 360.0))
            if 2 <= u < w - 2 and 10 <= v < h - 2:
                img[v - 8:v + 1, u - 2:u + 3] = col

    cones = extract_camera_boundary_cones(img, rot_cb, t_cb, K, plane)
    blues = [c for c in cones if c['color'] == 'blue']
    reds = [c for c in cones if c['color'] == 'red']
    assert len(blues) >= 12
    assert len(reds) >= 12
    assert max(c['xy'][0] for c in blues) >= 22.0
    assert all(abs(c['xy'][1] - 6.0) < 0.6 for c in blues)
    assert all(abs(c['xy'][1] + 6.0) < 0.6 for c in reds)


def test_sparse_tall_fixture_with_color_augmentation():
    # Regression test: cnt < 12 tall fixture must not raise IndexError
    pts = np.array([
        [15.0, 7.0, 0.5],
        [15.0, 7.0, 1.1],
        [15.0, 7.0, 1.7],
        [15.0, 7.2, 2.3],
    ], dtype=np.float64)
    gz = np.full(4, -0.457)
    dz = pts[:, 2] - gz

    def fake_cam(cl):
        return {'n_px': 15, 'blue': 0.0, 'red': 0.05, 'orange': 0.0, 'brown': 0.0,
                'green': 0.0, 'white': 0.5, 'dark': 0.1, 'mean_r': 200.0}

    dets = detect_objects(pts, dz, gz, [], color_fn=fake_cam)
    assert len(dets) == 1
    assert dets[0]['class_id'] == 'speed_limit_20'


def test_pose_graph_optimization_reduces_loop_error():
    # Build a 4-node square loop with accumulated drift on node 3, plus a loop edge 0->3
    poses = np.array([
        [0.0, 0.0, 0.0],
        [10.0, 0.2, 0.04],
        [9.8, 10.4, math.pi / 2 + 0.08],
        [-0.4, 10.6, math.pi + 0.12],
    ], dtype=np.float64)
    odom_edges = [
        (0, 1, 10.0, 0.0, 0.0, 10.0, 25.0),
        (1, 2, 10.0, 0.0, math.pi / 2, 10.0, 25.0),
        (2, 3, 10.0, 0.0, math.pi / 2, 10.0, 25.0),
    ]
    # True loop closure says node 3 is at (0, 10, pi) relative to node 0
    loop_edges = [(0, 3, 0.0, 10.0, math.pi, 100.0, 200.0)]
    opt = optimize_pose_graph(poses, odom_edges, loop_edges, iterations=12)
    err_before = math.hypot(poses[3, 0] - 0.0, poses[3, 1] - 10.0)
    err_after = math.hypot(opt[3, 0] - 0.0, opt[3, 1] - 10.0)
    assert err_after < 0.35 * err_before


def test_occupancy_grid_values_and_shape():
    slam = Slam2D()
    pts = np.array([[8.0 + 0.3 * i, 5.0, 0.3] for i in range(12)] +
                   [[8.0 + 0.3 * i, -5.0, 0.3] for i in range(12)], dtype=np.float64)
    dz = np.full(len(pts), 0.7)
    assert slam.step(0.1, pts, dz)
    grid, origin, res = slam.build_occupancy_grid(resolution=0.25)
    assert grid.ndim == 2 and grid.dtype == np.int8
    vals = set(np.unique(grid).tolist())
    assert vals.issubset({-1, 0, 100})
    assert 100 in vals and 0 in vals


def test_opposite_boundary_completion():
    # Left boundary from x=3..24, right boundary only x=3..11 -> right should extend cleanly
    pts_list = []
    for x in np.arange(3.0, 24.1, 0.8):
        pts_list.append([x, 6.0, -0.25])
        pts_list.append([x + 0.04, 6.0, -0.20])
    for x in np.arange(3.0, 11.1, 0.8):
        pts_list.append([x, -6.0, -0.25])
        pts_list.append([x + 0.04, -6.0, -0.20])
    pts = np.array(pts_list, dtype=np.float64)
    gz = np.full(len(pts), -0.457)
    dz = pts[:, 2] - gz
    bnds, _ = extract_boundaries(pts, dz, gz)
    right_max_x = max(float(b['points'][:, 0].max()) for b in bnds if b['side'] == 2)
    assert right_max_x >= 20.0
