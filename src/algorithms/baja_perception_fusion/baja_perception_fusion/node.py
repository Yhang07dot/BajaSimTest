"""ROS 2 perception node: LiDAR + front-camera fusion for 3D objects & road boundaries."""
from collections import deque
from copy import deepcopy
import threading

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Point
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from baja_sim_interfaces.msg import RoadBoundary, RoadBoundaryArray

from .boundary import extract_boundaries
from .camera_fusion import decode_image, extract_camera_boundary_cones, make_color_classifier
from .detector import detect_objects
from .ground import estimate_ground, extract_xyz


class PerceptionFusionNode(Node):
    """Sensor-only 3D obstacle detection and road boundary estimation node."""

    def __init__(self):
        super().__init__('baja_perception_fusion')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

        self.objects_pub = self.create_publisher(Detection3DArray, '/perception/objects_3d', 10)
        self.boundaries_pub = self.create_publisher(RoadBoundaryArray, '/perception/road_boundaries', 10)

        self._img_buf = deque(maxlen=12)
        self._img_lock = threading.Lock()
        self._cam_info = None
        self._K = None
        self._lidar_tf = None
        self._cam_tf = None

        lidar_cb = MutuallyExclusiveCallbackGroup()
        cam_cb = MutuallyExclusiveCallbackGroup()

        lidar_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        cam_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.create_subscription(
            PointCloud2, '/sensors/lidar/points', self.on_cloud, lidar_qos, callback_group=lidar_cb
        )
        self.create_subscription(
            Image, '/sensors/front_camera/image_raw', self.on_image, cam_qos, callback_group=cam_cb
        )
        self.create_subscription(
            CameraInfo, '/sensors/front_camera/camera_info', self.on_info,
            qos_profile_sensor_data, callback_group=cam_cb
        )
        self.get_logger().info('baja_perception_fusion ready (sensor inputs only, no ground truth).')

    def on_info(self, msg):
        if self._K is None:
            self._cam_info = msg
            self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def on_image(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self._img_lock:
            self._img_buf.append((stamp, msg))

    def _get_static_tf(self, target_frame, source_frame, stamp_msg):
        try:
            tf = self.tf.lookup_transform(target_frame, source_frame, Time()).transform
            q = tf.rotation
            t = tf.translation
            rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            trans = np.array([t.x, t.y, t.z], dtype=np.float64)
            return rot, trans
        except TransformException:
            try:
                tf = self.tf.lookup_transform(target_frame, source_frame, Time.from_msg(stamp_msg)).transform
                q = tf.rotation
                t = tf.translation
                rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                trans = np.array([t.x, t.y, t.z], dtype=np.float64)
                return rot, trans
            except TransformException:
                return None

    def _closest_image(self, cloud_stamp_ns):
        with self._img_lock:
            if not self._img_buf:
                return None, None
            best_dt = 800_000_000  # 800 ms tolerance for llvmpipe 4Hz camera stream
            best_msg = None
            for st, msg in self._img_buf:
                dt = abs(st - cloud_stamp_ns)
                if dt < best_dt:
                    best_dt = dt
                    best_msg = msg
        if best_msg is None:
            return None, None
        return decode_image(best_msg), best_dt * 1e-9

    def on_cloud(self, cloud):
        if self._lidar_tf is None:
            self._lidar_tf = self._get_static_tf('base_link', cloud.header.frame_id, cloud.header.stamp)
        if self._lidar_tf is None:
            self.get_logger().warning('Waiting for base_link<-lidar_link TF', throttle_duration_sec=2.0)
            return

        xyz = extract_xyz(cloud)
        rot_bl, t_bl = self._lidar_tf
        pts_base = xyz @ rot_bl.T + t_bl

        header = deepcopy(cloud.header)
        header.frame_id = 'base_link'

        if len(pts_base) == 0:
            self.objects_pub.publish(Detection3DArray(header=header))
            self.boundaries_pub.publish(RoadBoundaryArray(header=header))
            return

        # Camera fusion setup (optional if camera not yet ready)
        color_fn = None
        rgb_img = None
        cam_dt = None
        if self._K is not None and self._cam_info is not None:
            if self._cam_tf is None:
                self._cam_tf = self._get_static_tf(
                    self._cam_info.header.frame_id, 'base_link', cloud.header.stamp
                )
            if self._cam_tf is not None:
                stamp_ns = cloud.header.stamp.sec * 1_000_000_000 + cloud.header.stamp.nanosec
                rgb_img, cam_dt = self._closest_image(stamp_ns)
                if rgb_img is not None:
                    rot_cb, t_cb = self._cam_tf
                    color_fn = make_color_classifier(rgb_img, rot_cb, t_cb, self._K)

        dz, ground_z, ng_mask, plane_coeff = estimate_ground(pts_base, return_plane=True)
        ng_pts = pts_base[ng_mask]
        ng_dz = dz[ng_mask]
        ng_gz = ground_z[ng_mask]

        extra_cones = None
        if rgb_img is not None and cam_dt is not None and cam_dt <= 0.45 and self._cam_tf is not None and self._K is not None:
            rot_cb, t_cb = self._cam_tf
            extra_cones = extract_camera_boundary_cones(rgb_img, rot_cb, t_cb, self._K, plane_coeff)

        boundaries, polylines_xy = extract_boundaries(
            ng_pts, ng_dz, ng_gz, color_fn=color_fn, extra_cones=extra_cones
        )
        detections = detect_objects(ng_pts, ng_dz, ng_gz, polylines_xy, color_fn=color_fn)

        obj_msg = Detection3DArray(header=header)
        for d in detections:
            det = Detection3D(header=header)
            pose = det.bbox.center
            pose.position.x, pose.position.y, pose.position.z = d['center']
            pose.orientation.w = 1.0
            det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = d['size']
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = d['class_id']
            hyp.hypothesis.score = float(d['score'])
            hyp.pose.pose = deepcopy(pose)
            det.results.append(hyp)
            obj_msg.detections.append(det)

        bnd_msg = RoadBoundaryArray(header=header)
        for b in boundaries:
            rb = RoadBoundary(side=int(b['side']), confidence=float(b['confidence']))
            rb.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in b['points']]
            bnd_msg.boundaries.append(rb)

        self.objects_pub.publish(obj_msg)
        self.boundaries_pub.publish(bnd_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionFusionNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
