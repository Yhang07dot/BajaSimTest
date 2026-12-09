"""Front-camera decoding, 3D-to-2D projection, and perceptual color cue extraction."""
import numpy as np


def decode_image(msg):
    """Convert ROS Image (rgb8/bgr8/rgba8/bgra8) into HxWx3 uint8 RGB array."""
    enc = msg.encoding.lower()
    if enc in ('rgb8', 'bgr8'):
        ch = 3
    elif enc in ('rgba8', 'bgra8'):
        ch = 4
    else:
        return None
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    expected = msg.height * msg.step
    if len(raw) < expected or msg.step < msg.width * ch:
        return None
    rows = raw[:expected].reshape((msg.height, msg.step))
    img = rows[:, :msg.width * ch].reshape((msg.height, msg.width, ch))
    if enc.startswith('bgr'):
        return img[:, :, [2, 1, 0]]
    return img[:, :, :3]


def project_points(points_base, rot_cb, t_cb, K, width, height):
    """Project Nx3 base_link points into camera image coordinates (u, v) and valid mask."""
    if len(points_base) == 0:
        return np.empty((0, 2), dtype=np.int32), np.empty(0, dtype=bool)
    pts_cam = points_base @ rot_cb.T + t_cb
    zc = pts_cam[:, 2]
    in_front = zc > 0.5
    u = np.full(len(points_base), -1, dtype=np.int32)
    v = np.full(len(points_base), -1, dtype=np.int32)
    if np.any(in_front):
        fx, fy = K[0, 0], K[1, 1]
        cx, cy = K[0, 2], K[1, 2]
        u_f = np.round(fx * pts_cam[in_front, 0] / zc[in_front] + cx).astype(np.int32)
        v_f = np.round(fy * pts_cam[in_front, 1] / zc[in_front] + cy).astype(np.int32)
        u[in_front] = u_f
        v[in_front] = v_f
    valid = in_front & (u >= 1) & (u < width - 1) & (v >= 1) & (v < height - 1)
    return np.column_stack([u, v]), valid


def sample_color_stats(rgb_img, uv_valid):
    """Return color fractions and mean brightness for a set of valid (u, v) pixels."""
    if rgb_img is None or len(uv_valid) == 0:
        return {'n_px': 0}
    h, w, _ = rgb_img.shape
    # Sample 3x3 neighborhood around each projected point
    offsets = [(-1, -1), (0, -1), (1, -1), (-1, 0), (0, 0), (1, 0), (-1, 1), (0, 1), (1, 1)]
    samples = []
    us = uv_valid[:, 0]
    vs = uv_valid[:, 1]
    for du, dv in offsets:
        uu = np.clip(us + du, 0, w - 1)
        vv = np.clip(vs + dv, 0, h - 1)
        samples.append(rgb_img[vv, uu])
    px = np.concatenate(samples, axis=0).astype(np.float32)
    n_px = len(px)
    if n_px == 0:
        return {'n_px': 0}

    r, g, b = px[:, 0], px[:, 1], px[:, 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)

    # Color predicates tuned to Gazebo unlit/sunlit surface reflectance (ignoring road gray & sky)
    blue = (b > 80) & (b > 1.35 * r + 18) & (b > 1.15 * g + 12)
    red = (r > 95) & (r > 1.65 * g + 18) & (r > 1.65 * b + 18)
    orange_cone = (r > 135) & (g >= 0.25 * r) & (g <= 0.72 * r) & (b < 0.35 * r) & (r > b + 75)
    brown_box = (r > 65) & (r <= 170) & (g >= 0.30 * r) & (g <= 0.75 * r) & (b < 0.45 * r) & (r > b + 28)
    green = (g > 55) & (g > 1.25 * r + 10) & (g > 1.05 * b) & (b >= 0.30 * g)
    white = (r > 165) & (g > 165) & (b > 165) & ((cmax - cmin) < 35)
    dark = (r < 68) & (g < 68) & (b < 68)

    return {
        'n_px': n_px,
        'blue': float(np.mean(blue)),
        'red': float(np.mean(red)),
        'orange': float(np.mean(orange_cone)),
        'brown': float(np.mean(brown_box)),
        'green': float(np.mean(green)),
        'white': float(np.mean(white)),
        'dark': float(np.mean(dark)),
        'mean_r': float(np.mean(r)),
    }


def make_color_classifier(rgb_img, rot_cb, t_cb, K):
    """Build a lightweight closure that classifies a base_link point cluster's camera color."""
    if rgb_img is None or rot_cb is None or K is None:
        return None
    h, w, _ = rgb_img.shape

    def classify(cluster_pts):
        uv, valid = project_points(cluster_pts, rot_cb, t_cb, K, w, h)
        if np.count_nonzero(valid) == 0:
            return {'n_px': 0}
        return sample_color_stats(rgb_img, uv[valid])

    return classify


def extract_camera_boundary_cones(rgb_img, rot_cb, t_cb, K, plane_coeff):
    """Project blue (left) and red (right) lower-image cone columns onto the ground plane.

    Uses a column-wise bottom-pixel scan (stride 4 px) so distant cones touching in
    perspective view stay resolved along the road rather than collapsing into one blob.
    """
    if rgb_img is None or rot_cb is None or K is None:
        return []

    h, w, _ = rgb_img.shape
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    v_start = max(int(cy) - 6, 0)

    col_step = 4
    cols = np.arange(0, w, col_step, dtype=np.int32)
    sub = rgb_img[v_start:h, cols].astype(np.float32)  # (H_low, W_sub, 3)
    r, g, b = sub[:, :, 0], sub[:, :, 1], sub[:, :, 2]

    blue_mask = (b > 75) & (b > 1.35 * r + 18) & (b > 1.15 * g + 12)
    red_mask = (r > 90) & (r > 1.65 * g + 18) & (r > 1.65 * b + 18)

    rot_bc = rot_cb.T
    cam_origin = -rot_bc @ t_cb
    a = float(np.clip(plane_coeff[0], -0.02, 0.02))
    bp = float(np.clip(plane_coeff[1], -0.02, 0.02))
    c = float(np.clip(plane_coeff[2], -0.50, -0.41))
    n_plane = np.array([a, bp, -1.0], dtype=np.float64)
    num = -(float(np.dot(n_plane, cam_origin)) + c)

    cones = []
    for color_name, mask in (('blue', blue_mask), ('red', red_mask)):
        has_any = np.any(mask, axis=0)
        raw_pts = []
        for j in np.flatnonzero(has_any):
            col_m = mask[:, j]
            rows = np.flatnonzero(col_m)
            # Find lowest contiguous vertical run in this column
            breaks = np.flatnonzero(np.diff(rows) > 2)
            start_idx = breaks[-1] + 1 if len(breaks) else 0
            run_rows = rows[start_idx:]
            run_h = int(run_rows[-1] - run_rows[0] + 1)
            # Reject 1-px speckles and tall non-cone objects (e.g. person torso / signs)
            if run_h < 2 or run_h > 42:
                continue
            u = float(cols[j])
            v = float(v_start + run_rows[-1])
            ray_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0], dtype=np.float64)
            d_base = rot_bc @ ray_cam
            denom = float(np.dot(n_plane, d_base))
            if abs(denom) < 1e-4:
                continue
            t = num / denom
            if t <= 0.0:
                continue
            pt = cam_origin + t * d_base
            if 5.0 <= pt[0] <= 29.8 and np.hypot(pt[0], pt[1]) <= 30.2:
                raw_pts.append(pt)

        if not raw_pts:
            continue
        arr = np.array(raw_pts, dtype=np.float64)
        # Voxel-subsample per color to 0.6 m spacing
        cells = np.floor(arr[:, :2] / 0.60).astype(np.int64)
        _, uniq_idx = np.unique(cells, axis=0, return_index=True)
        for idx in uniq_idx:
            pt = arr[idx]
            cones.append({
                'xy': pt[:2].copy(),
                'xyz': pt.copy(),
                'pts': pt.reshape(1, 3),
                'color': color_name,
                'source': 'camera',
            })
    return cones
