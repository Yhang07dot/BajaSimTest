"""Geometry-only demo perception for the Baja benchmark.

The node only uses sensor messages and TF.  It deliberately does not read the
scene manifest or any ground-truth topic.

Pipeline
--------
* decode the organized XYZ cloud and move it into ``base_link`` at the cloud
  timestamp with TF (the static mount is only a last-resort fallback);
* estimate the local road height, then group the low returns into chains of
  boundary cones (they are spaced ~0.5 m apart and form long thin chains);
* remove returns close to those chains, cluster the remaining above-ground
  points into 3-D boxes and label them with simple size heuristics;
* publish one result per input frame, including empty arrays.

This is a demonstrator, not a tuned production detector.  Boundary cone
classification is intentionally not attempted: the scenario definition treats
the blue/red cones as background.
"""
from copy import deepcopy

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from baja_sim_interfaces.msg import RoadBoundary, RoadBoundaryArray

from .detector import (GROUND_Z, LIDAR_MOUNT_Z, boundary_chains, decode_cloud,
                       detect_objects, estimate_ground)

RELIABLE_CLOUD_QOS = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                                reliability=ReliabilityPolicy.RELIABLE)


class DemoPerception(Node):
    def __init__(self):
        super().__init__('demo_perception')
        self.declare_parameter('cloud_qos', 'best_effort')
        self.objects = self.create_publisher(Detection3DArray, '/perception/objects_3d', 10)
        self.boundaries = self.create_publisher(RoadBoundaryArray, '/perception/road_boundaries', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = RELIABLE_CLOUD_QOS if self.get_parameter(
            'cloud_qos').value == 'reliable' else qos_profile_sensor_data
        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.on_cloud, qos)
        self.fallback_warned = 0.0
        self.get_logger().info('Geometry demo active: boundary chains + 3-D clustering; no ground truth.')

    def to_base_link(self, msg, points):
        frame = msg.header.frame_id or 'lidar_link'
        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link', frame, msg.header.stamp, timeout=Duration(seconds=0.05))
            t = transform.transform.translation
            q = transform.transform.rotation
            matrix = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            return points @ matrix.T + np.array([t.x, t.y, t.z])
        except Exception:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.fallback_warned > 5.0:
                self.fallback_warned = now
                self.get_logger().warn('base_link TF unavailable; using static lidar mount')
            return points + np.array([0.0, 0.0, LIDAR_MOUNT_Z])

    def on_cloud(self, msg):
        cloud = decode_cloud(msg)
        if len(cloud) == 0:
            self.publish(msg.header, [], [])
            return
        points = self.to_base_link(msg, cloud)
        ground = estimate_ground(points)
        chains = boundary_chains(points, ground)
        detections = detect_objects(points, ground, chains)
        self.publish(msg.header, detections, chains, ground)

    def publish(self, source_header, detections, chains, ground=GROUND_Z):
        header = deepcopy(source_header)
        header.frame_id = 'base_link'
        objects = Detection3DArray(header=header)
        for index, item in enumerate(detections):
            det = Detection3D(header=deepcopy(header), id=f'demo_{index}')
            p = item['center']
            det.bbox.center.position.x = float(p[0])
            det.bbox.center.position.y = float(p[1])
            det.bbox.center.position.z = float(p[2])
            det.bbox.center.orientation.w = 1.0
            det.bbox.size.x = float(item['size'][0])
            det.bbox.size.y = float(item['size'][1])
            det.bbox.size.z = float(item['size'][2])
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = item['class_id']
            hypothesis.hypothesis.score = 0.6
            hypothesis.pose.pose = deepcopy(det.bbox.center)
            det.results = [hypothesis]
            objects.detections.append(det)
        self.objects.publish(objects)

        boundaries = RoadBoundaryArray(header=deepcopy(header))
        for chain in chains:
            if len(chain) < 2:
                continue
            boundary = RoadBoundary()
            boundary.side = 1 if float(np.mean(chain[:, 1])) > 0.0 else 2
            boundary.confidence = 0.8
            for point in chain:
                msg_point = Point()
                msg_point.x = float(point[0])
                msg_point.y = float(point[1])
                msg_point.z = float(ground)
                boundary.points.append(msg_point)
            boundaries.boundaries.append(boundary)
        self.boundaries.publish(boundaries)


def main(args=None):
    rclpy.init(args=args)
    node = DemoPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
