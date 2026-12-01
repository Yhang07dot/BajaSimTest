"""Publish geometric obstacles using only sensor input and the sensor extrinsic."""
from copy import deepcopy

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from baja_sim_interfaces.msg import RoadBoundaryArray

from .detector import obstacle_boxes, xyz_view


class Perception(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_baseline')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.objects = self.create_publisher(Detection3DArray, '/perception/objects_3d', 10)
        self.boundaries = self.create_publisher(RoadBoundaryArray, '/perception/road_boundaries', 10)
        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.on_cloud,
                                 qos_profile_sensor_data)

    def on_cloud(self, cloud):
        try:
            tf = self.tf.lookup_transform('base_link', cloud.header.frame_id,
                                          Time.from_msg(cloud.header.stamp)).transform
            xyz = xyz_view(cloud)
        except (TransformException, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.)
            return
        q, t = tf.rotation, tf.translation
        rot = Rotation.from_quat([q.x, q.y, q.z, q.w])
        points = rot.apply(xyz[np.isfinite(xyz).all(axis=1)]) + [t.x, t.y, t.z]
        header = deepcopy(cloud.header)
        header.frame_id = 'base_link'
        objects = Detection3DArray(header=header)
        for center, size, score in obstacle_boxes(points):
            det = Detection3D(header=header)
            pose = det.bbox.center
            pose.position.x, pose.position.y, pose.position.z = map(float, center)
            pose.orientation.w = 1.
            det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = map(float, size)
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = 'unknown_obstacle'
            result.hypothesis.score = score
            result.pose.pose = deepcopy(pose)
            det.results.append(result)
            objects.detections.append(det)
        self.objects.publish(objects)
        self.boundaries.publish(RoadBoundaryArray(header=header))


def main(args=None):
    rclpy.init(args=args)
    node = Perception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
