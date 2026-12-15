#!/usr/bin/env python3
"""Save sensor-only classification previews; never subscribe to scene truth."""
import argparse
from collections import Counter, deque
import json
from pathlib import Path
import signal
import time

import numpy as np
from PIL import Image as PILImage, ImageDraw
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection3DArray
from tf2_ros import Buffer, TransformListener, TransformException
from baja_demo_perception.fusion import image_rgb, aligned_image
from baja_demo_perception.geometry import transform_xyz


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--wall-timeout', type=float, default=900)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('semantic_preview')
    tf = Buffer()
    listener = TransformListener(tf, node)
    images = deque(maxlen=20)
    infos = []
    counts, best = Counter(), {}
    frames = [0]
    def on_image(msg):
        try:
            images.append((msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
                           image_rgb(msg), msg.header.frame_id))
        except ValueError:
            pass
    def on_info(msg):
        infos[:] = [msg]
    def on_objects(msg):
        frames[0] += 1
        counts.update(d.results[0].hypothesis.class_id for d in msg.detections if d.results)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        image = aligned_image(images, stamp)
        if image is None or not infos or infos[0].header.frame_id != image[2]:
            return
        try:
            t = tf.lookup_transform(image[2], msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
        except TransformException:
            return
        k = np.asarray(infos[0].k).reshape(3, 3)
        canvas = PILImage.fromarray(image[1].copy())
        draw = ImageDraw.Draw(canvas)
        candidates = []
        for d in msg.detections:
            if not d.results:
                continue
            label = d.results[0].hypothesis.class_id
            score = float(d.results[0].hypothesis.score)
            c, s = d.bbox.center.position, d.bbox.size
            # This baseline emits axis-aligned boxes in base_link.
            corners = np.array([[c.x+x*s.x/2, c.y+y*s.y/2, c.z+z*s.z/2]
                                for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
            q, v = t.rotation, t.translation
            p = transform_xyz(corners, [v.x, v.y, v.z], [q.x, q.y, q.z, q.w])
            if (p[:, 2] <= .1).any():
                continue
            pixel = p @ k.T
            uv = pixel[:, :2] / pixel[:, 2:3]
            lo = np.maximum(uv.min(axis=0), [0, 0])
            hi = np.minimum(uv.max(axis=0), [canvas.width-1, canvas.height-1])
            if (hi-lo < 2).any():
                continue
            colour = '#ffb000' if label == 'unknown_obstacle' else '#00ff80'
            draw.rectangle([*lo, *hi], outline=colour, width=2)
            text = f'{label} {score:.2f}'
            draw.text((lo[0], max(0, lo[1]-12)), text, fill=colour, stroke_width=1, stroke_fill='black')
            if label != 'unknown_obstacle':
                # Prefer larger, readable targets over distant tiny patches.
                quality = float(np.prod(hi-lo)) * score
                if quality > best.get(label, {}).get('quality', 0)*1.15:
                    candidates.append((label, quality, score))
        draw.text((12, 12), f'SENSOR PREDICTIONS | simulation {stamp:.2f}s', fill='white',
                  stroke_width=1, stroke_fill='black')
        for label, quality, score in candidates:
            canvas.save(args.output / f'{label}.jpg', quality=92)
            best[label] = {'stamp': stamp, 'quality': quality, 'score': score,
                           'image_stamp': image[0], 'file': f'{label}.jpg'}
        (args.output / 'predictions.json').write_text(json.dumps(
            {'frames': frames[0], 'detection_counts': dict(counts), 'previews': best}, indent=2))
    node.create_subscription(Image, '/sensors/front_camera/image_raw', on_image, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/sensors/front_camera/camera_info', on_info, qos_profile_sensor_data)
    node.create_subscription(Detection3DArray, '/perception/objects_3d', on_objects, 10)
    running = [True]
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    started = time.monotonic()
    try:
        while running[0] and time.monotonic()-started < args.wall_timeout:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
