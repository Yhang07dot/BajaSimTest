"""ROS adapter for geometric detection and optional camera class evidence."""
from copy import deepcopy
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_msgs.msg import PointCloud2, Image, CameraInfo
from geometry_msgs.msg import Point
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from baja_sim_interfaces.msg import RoadBoundary, RoadBoundaryArray

from .geometry import decode_xyz, transform_xyz, perceive
from .fusion import BoundaryColour, image_rgb, aligned_image


class Perception(Node):
    def __init__(self):
        super().__init__('baja_demo_perception')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.use_camera = self.declare_parameter('use_camera', True).value
        self.images = deque(maxlen=10)
        self.camera_info = None
        self.objects = self.create_publisher(Detection3DArray, '/perception/objects_3d', 10)
        self.boundaries = self.create_publisher(RoadBoundaryArray, '/perception/road_boundaries', 10)
        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.on_cloud,
                                 qos_profile_sensor_data)
        if self.use_camera:
            self.create_subscription(Image, '/sensors/front_camera/image_raw', self.on_image,
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, '/sensors/front_camera/camera_info',
                                     self.on_info, qos_profile_sensor_data)

    def on_info(self, msg):
        self.camera_info = msg

    def on_image(self, msg):
        try:
            rgb = image_rgb(msg)
        except ValueError:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        self.images.append((stamp, rgb, msg.header.frame_id))

    def camera_hint(self, stamp):
        image = aligned_image(self.images, stamp.sec + stamp.nanosec*1e-9)
        info = self.camera_info
        if image is None or info is None or info.header.frame_id != image[2]:
            return None
        if (info.height, info.width) != image[1].shape[:2] or info.k[0] <= 0 or info.k[4] <= 0:
            return None
        try:
            tf = self.tf.lookup_transform(image[2], 'base_link', Time.from_msg(stamp)).transform
        except TransformException:
            return None
        t, q = tf.translation, tf.rotation
        self.get_logger().info('Using time-aligned camera boundary and object-class evidence',
                               throttle_duration_sec=30.0)
        return BoundaryColour(image[1], info.k, [t.x, t.y, t.z], [q.x, q.y, q.z, q.w])

    def on_cloud(self, cloud):
        header = deepcopy(cloud.header)
        header.frame_id = 'base_link'
        try:
            xyz = decode_xyz(cloud)
            if cloud.header.frame_id != 'base_link':
                tf = self.tf.lookup_transform('base_link', cloud.header.frame_id,
                                              Time.from_msg(cloud.header.stamp)).transform
                t, q = tf.translation, tf.rotation
                xyz = transform_xyz(xyz, [t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        except (TransformException, ValueError, KeyError) as exc:
            # Missing transforms must not become a plausible but wrongly located result.
            self.get_logger().warning(f'Skipping cloud: {exc}', throttle_duration_sec=5.0)
            return
        camera = self.camera_hint(cloud.header.stamp) if self.use_camera else None
        boxes, lines = perceive(xyz, camera)
        objects = Detection3DArray(header=header)
        boundaries = RoadBoundaryArray(header=header)
        for box in boxes:
            detection = Detection3D(header=header)
            detection.bbox.center.position = Point(**dict(zip(('x', 'y', 'z'), map(float, box['centre']))))
            detection.bbox.center.orientation.w = 1.0
            detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z = map(float, box['size'])
            result = ObjectHypothesisWithPose()
            label, score = box.get('_classification', ('unknown_obstacle', 0.5))
            result.hypothesis.class_id = label
            result.hypothesis.score = score
            result.pose.pose = deepcopy(detection.bbox.center)
            detection.results.append(result)
            objects.detections.append(detection)
        for line in lines:
            boundary = RoadBoundary(side=line['side'], confidence=0.5)
            boundary.points = [Point(**dict(zip(('x', 'y', 'z'), map(float, p)))) for p in line['points']]
            boundaries.boundaries.append(boundary)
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
