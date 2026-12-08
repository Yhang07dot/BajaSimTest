#!/usr/bin/env python3
"""Bounded evaluation dataset: sensor inputs and separately stored scoring truth.

Use in the simulator's ROS domain. Algorithms receive only xyz/RGB/calibration;
truth is saved exclusively for the offline scorer. No rosbag or full-rate video.
"""
import argparse
from collections import OrderedDict, deque
import json
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, Image, CameraInfo
from vision_msgs.msg import Detection3DArray
from baja_sim_interfaces.msg import RoadBoundaryArray
from tf2_ros import Buffer, TransformListener, TransformException
from baja_demo_perception.geometry import decode_xyz, transform_xyz
from baja_demo_perception.fusion import image_rgb, aligned_image
from baja_perception_sim.evaluation import unpack, boundary_records
from baja_perception_sim.ros_utils import stamp_key


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--interval', type=float, default=.5)
    parser.add_argument('--wall-timeout', type=float, default=900)
    parser.add_argument('--max-frames', type=int, default=150)
    args = parser.parse_args()
    if args.interval < .1 or not 1 <= args.max_frames <= 1000:
        parser.error('interval >= .1 and max-frames in [1,1000] required')
    args.output.mkdir(parents=True, exist_ok=True)
    if list(args.output.glob('frame_*.npz')):
        parser.error('Use a new output directory; existing samples are immutable')
    rclpy.init()
    node = Node('record_perception_samples')
    tf = Buffer()
    listener = TransformListener(tf, node)
    frames, images, infos = OrderedDict(), deque(maxlen=15), []
    selected, saved, errors = set(), [], []
    next_stamp = [0.]

    def transform(target, source, stamp):
        t = tf.lookup_transform(target, source, Time.from_msg(stamp)).transform
        return [t.translation.x, t.translation.y, t.translation.z], [
            t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]

    def flush():
        for key, frame in list(frames.items()):
            if len(saved) >= args.max_frames or not all(k in frame for k in ('cloud','truth','roi','lines')):
                continue
            cloud = frame['cloud']
            stamp = key*1e-9
            image = aligned_image(images, stamp)
            if image is None or not infos or infos[0].header.frame_id != image[2]:
                continue
            info = infos[0]
            if (info.height, info.width) != image[1].shape[:2]:
                continue
            try:
                xyz = decode_xyz(cloud)
                if cloud.header.frame_id != 'base_link':
                    xyz = transform_xyz(xyz, *transform('base_link', cloud.header.frame_id, cloud.header.stamp))
                translation, quaternion = transform(image[2], 'base_link', cloud.header.stamp)
            except (TransformException, ValueError, KeyError):
                continue
            meta = {'stamp_ns': key, 'image_stamp': image[0],
                    'truth': unpack(frame['truth']), 'roi': unpack(frame['roi']),
                    'lines': boundary_records(frame['lines'])}
            name = f'frame_{key:014d}.npz'
            np.savez_compressed(args.output/name, xyz=xyz, rgb=image[1], k=info.k,
                                translation=translation, quaternion=quaternion,
                                metadata=json.dumps(meta))
            saved.append({'file': name, 'stamp': stamp})
            frames.pop(key, None)
            (args.output/'manifest.json').write_text(json.dumps({
                'scope': 'Sampled sensor inputs; truth for evaluator only',
                'interval': args.interval, 'frames': saved}, indent=2))

    def receive(msg, kind):
        key = stamp_key(msg.header.stamp)
        if kind == 'cloud':
            if key*1e-9 + 1e-8 < next_stamp[0] or len(saved) >= args.max_frames:
                return
            next_stamp[0] = key*1e-9 + args.interval
            selected.add(key)
        frame = frames.setdefault(key, {})
        frame[kind] = msg
        while len(frames) > 100:
            frames.popitem(last=False)
        flush()

    def on_image(msg):
        try:
            images.append((stamp_key(msg.header.stamp)*1e-9, image_rgb(msg), msg.header.frame_id))
            flush()
        except ValueError as exc:
            errors.append(str(exc))

    node.create_subscription(PointCloud2, '/sensors/lidar/points',
                             lambda m: receive(m, 'cloud'), qos_profile_sensor_data)
    node.create_subscription(Image, '/sensors/front_camera/image_raw', on_image, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/sensors/front_camera/camera_info', lambda m: infos.__setitem__(slice(None), [m]), qos_profile_sensor_data)
    for kind, topic, cls in [('truth','eligible_objects',Detection3DArray),
                             ('roi','roi_objects',Detection3DArray),
                             ('lines','road_boundaries',RoadBoundaryArray)]:
        node.create_subscription(cls, '/ground_truth/'+topic, lambda m,k=kind: receive(m,k), 10)
    running = [True]
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    start = time.monotonic()
    try:
        while running[0] and time.monotonic()-start < args.wall_timeout:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        (args.output/'capture_summary.json').write_text(json.dumps({
            'selected_frames':len(selected), 'saved_frames':len(saved), 'image_errors':errors,
            'first_stamp':saved[0]['stamp'] if saved else None,
            'last_stamp':saved[-1]['stamp'] if saved else None}, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
