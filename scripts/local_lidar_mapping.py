#!/usr/bin/env python3
"""Build a local 2-D landmark map from LiDAR only. No odometry or truth TF."""
import argparse
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2
from baja_perception_sim.ros_utils import cloud_xyz


def downsample(points, step=0.12):
    cells = np.floor(points / step).astype(int)
    _, indices = np.unique(cells, axis=0, return_index=True)
    return points[indices]


def align(scan, reference, initial):
    pose = initial.copy()
    for _ in range(15):
        transformed = scan @ pose[:2, :2].T + pose[:2, 2]
        distances, indices = reference.query(transformed, distance_upper_bound=0.75)
        matched = np.isfinite(distances)
        if matched.sum() < max(25, 0.4 * len(scan)):
            return None
        matched &= distances <= max(0.12, np.quantile(distances[matched], 0.80))
        if matched.sum() < 15:
            return None
        a, b = transformed[matched], reference.data[indices[matched]]
        ac, bc = a.mean(axis=0), b.mean(axis=0)
        u, _, vt = np.linalg.svd((a - ac).T @ (b - bc))
        rotation = vt.T @ u.T
        if np.linalg.det(rotation) < 0:
            vt[-1] *= -1
            rotation = vt.T @ u.T
        step = np.eye(3)
        step[:2, :2], step[:2, 2] = rotation, bc - rotation @ ac
        pose = step @ pose
        if np.max(np.abs(step - np.eye(3))) < 0.0002:
            break
    return pose


class Mapper(Node):
    def __init__(self):
        super().__init__('baja_local_lidar_mapper')
        self.pose = np.eye(3)
        self.motion = np.eye(3)
        self.landmarks = np.empty((0, 2))
        self.track = []
        self.rejected = 0
        self.start = None
        self.elapsed = 0.
        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.cloud,
                                 qos_profile_sensor_data)

    def cloud(self, msg):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.start is None:
            self.start = stamp
        self.elapsed = stamp - self.start
        xyz = cloud_xyz(msg)
        radius = np.linalg.norm(xyz[:, :2], axis=1)
        keep = (radius > 2.) & (radius < 32.) & (xyz[:, 2] > -1.24) & (xyz[:, 2] < 1.5)
        scan = downsample(xyz[keep, :2])
        if len(scan) < 30:
            self.rejected += 1
            return
        if len(self.landmarks):
            pose = align(scan, self.tree, self.pose @ self.motion)
            if pose is None:
                self.rejected += 1
                self.motion = np.eye(3)
                return
            self.motion = np.linalg.inv(self.pose) @ pose
            self.pose = pose
        aligned = scan @ self.pose[:2, :2].T + self.pose[:2, 2]
        self.landmarks = downsample(np.vstack((self.landmarks, aligned)))
        self.tree = cKDTree(self.landmarks)
        self.track.append([stamp, *self.pose[:2, 2], np.arctan2(self.pose[1, 0], self.pose[0, 0])])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=20., help='sensor time to collect')
    parser.add_argument('--timeout', type=float, default=240., help='wall time limit')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Mapper()
    try:
        deadline = time.monotonic() + args.timeout
        while node.elapsed < args.seconds and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.3)
        if node.elapsed < args.seconds or len(node.track) < 2:
            raise SystemExit('Insufficient point-cloud data for the requested collection.')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.output, landmarks_xy=node.landmarks,
                            trajectory_txyyaw=node.track, rejected=node.rejected)
        print(f'{len(node.track)} poses, {len(node.landmarks)} map points, {node.rejected} rejected')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
