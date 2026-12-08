"""Algorithm team's editable entry point. No ground-truth subscriptions."""
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from vision_msgs.msg import Detection3DArray, Detection3D, ObjectHypothesisWithPose
from geometry_msgs.msg import Point
from baja_sim_interfaces.msg import RoadBoundaryArray, RoadBoundary

from .detector import detect
from .boundary import extract_boundaries, GROUND_Z_BASE


class Perception(Node):
    def __init__(self):
        super().__init__('team_perception')
        self.objects = self.create_publisher(Detection3DArray, '/perception/objects_3d', 10)
        self.boundaries = self.create_publisher(RoadBoundaryArray, '/perception/road_boundaries', 10)
        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.on_cloud,
                                 qos_profile_sensor_data)
        self.get_logger().info('Detector active: lidar clustering obstacle detection.')

    def process_cloud(self, cloud):
        header = deepcopy(cloud.header)
        header.frame_id = 'base_link'
        objects = Detection3DArray(header=header)

        for det in detect(cloud):
            d = Detection3D()
            d.header = deepcopy(header)
            cx, cy, cz = det['center']
            sx, sy, sz = det['size']
            d.bbox.center.position.x = cx
            d.bbox.center.position.y = cy
            d.bbox.center.position.z = cz
            d.bbox.center.orientation.w = 1.0
            d.bbox.size.x = sx
            d.bbox.size.y = sy
            d.bbox.size.z = sz
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = det['class_id']
            hyp.hypothesis.score = det['score']
            hyp.pose.pose.position.x = cx
            hyp.pose.pose.position.y = cy
            hyp.pose.pose.position.z = cz
            hyp.pose.pose.orientation.w = 1.0
            d.results.append(hyp)
            objects.detections.append(d)

        # Road boundaries from lidar low points (cone-base lines).
        boundaries = RoadBoundaryArray(header=deepcopy(header))
        left_segs, right_segs = extract_boundaries(cloud)
        for seg in left_segs:
            b = RoadBoundary()
            b.side = RoadBoundary.LEFT
            b.confidence = 0.7
            for x, y in seg:
                b.points.append(Point(x=float(x), y=float(y), z=float(GROUND_Z_BASE)))
            boundaries.boundaries.append(b)
        for seg in right_segs:
            b = RoadBoundary()
            b.side = RoadBoundary.RIGHT
            b.confidence = 0.7
            for x, y in seg:
                b.points.append(Point(x=float(x), y=float(y), z=float(GROUND_Z_BASE)))
            boundaries.boundaries.append(b)
        return objects, boundaries

    def on_cloud(self, cloud):
        objects, boundaries = self.process_cloud(cloud)
        self.objects.publish(objects)
        self.boundaries.publish(boundaries)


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
