"""Standalone sensor-only 2D LiDAR SLAM ROS 2 node publishing /map, /slam/odom, and /slam/path."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from .ground import estimate_ground, extract_xyz
from .slam_2d import Slam2D, _pose_to_xyyaw


class Slam2DNode(Node):
    """LiDAR-only 2D SLAM node (zero ground-truth or scene.json subscriptions)."""

    def __init__(self):
        super().__init__('baja_slam_2d')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self._lidar_tf = None
        self.slam = Slam2D(voxel_step=0.15, kf_dist=0.55, kf_angle_deg=6.0, submap_window=65)
        self._last_map_t = -10.0

        lidar_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.odom_pub = self.create_publisher(Odometry, '/slam/odom', 10)
        self.path_pub = self.create_publisher(Path, '/slam/path', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.on_cloud, lidar_qos)
        self.get_logger().info('baja_slam_2d ready (LiDAR-only, publishing /map, /slam/odom, /slam/path).')

    def _get_lidar_tf(self, source_frame, stamp_msg):
        try:
            tf = self.tf.lookup_transform('base_link', source_frame, Time()).transform
        except TransformException:
            try:
                tf = self.tf.lookup_transform('base_link', source_frame, Time.from_msg(stamp_msg)).transform
            except TransformException:
                return None
        q, t = tf.rotation, tf.translation
        rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        return rot, np.array([t.x, t.y, t.z], dtype=np.float64)

    def on_cloud(self, msg):
        if self._lidar_tf is None:
            self._lidar_tf = self._get_lidar_tf(msg.header.frame_id, msg.header.stamp)
        if self._lidar_tf is None:
            return

        rot_bl, t_bl = self._lidar_tf
        pts_base = extract_xyz(msg) @ rot_bl.T + t_bl
        if len(pts_base) == 0:
            return

        dz, _, _ = estimate_ground(pts_base)
        stamp_s = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if not self.slam.step(stamp_s, pts_base, dz):
            return

        x, y, yaw = _pose_to_xyyaw(self.slam.pose)
        q = Rotation.from_euler('z', yaw).as_quat()

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'slam_map'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.x = float(q[0])
        odom.pose.pose.orientation.y = float(q[1])
        odom.pose.pose.orientation.z = float(q[2])
        odom.pose.pose.orientation.w = float(q[3])
        self.odom_pub.publish(odom)

        path_msg = Path()
        path_msg.header.stamp = msg.header.stamp
        path_msg.header.frame_id = 'slam_map'
        for _, px, py, pyaw in self.slam.trajectory[::2]:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            pq = Rotation.from_euler('z', pyaw).as_quat()
            ps.pose.orientation.z = float(pq[2])
            ps.pose.orientation.w = float(pq[3])
            path_msg.poses.append(ps)
        self.path_pub.publish(path_msg)

        if stamp_s - self._last_map_t >= 1.0:
            self._last_map_t = stamp_s
            grid, (ox, oy), res = self.slam.build_occupancy_grid(resolution=0.20)
            if grid.size:
                og = OccupancyGrid()
                og.header.stamp = msg.header.stamp
                og.header.frame_id = 'slam_map'
                og.info.resolution = float(res)
                og.info.width = int(grid.shape[1])
                og.info.height = int(grid.shape[0])
                og.info.origin.position.x = float(ox)
                og.info.origin.position.y = float(oy)
                og.info.origin.orientation.w = 1.0
                og.data = grid.ravel().tolist()
                self.map_pub.publish(og)


def main(args=None):
    rclpy.init(args=args)
    node = Slam2DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
