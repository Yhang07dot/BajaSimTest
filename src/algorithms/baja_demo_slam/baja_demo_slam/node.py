from copy import deepcopy
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from baja_demo_perception.geometry import decode_xyz, transform_xyz
from .scan import laser_ranges, ground_level_returns


class SlamInputs(Node):
    def __init__(self):
        super().__init__('baja_slam_inputs')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.tf = TransformBroadcaster(self)
        self.level_ground = self.declare_parameter('level_ground', False).value
        self.frame_prefix = self.declare_parameter('frame_prefix', '').value
        output = self.declare_parameter('output_prefix', '/slam').value.rstrip('/')
        self.odom_pub = self.create_publisher(Odometry, output+'/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, output+'/scan', qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sensors/wheel/odom', self.on_odom, 10)
        self.create_subscription(PointCloud2, '/sensors/lidar/points', self.on_cloud,
                                 qos_profile_sensor_data)

    def on_odom(self, msg):
        # This pose comes from the Ackermann wheel integrator, never the
        # independent OdometryPublisher used by platform ground truth.
        odom = deepcopy(msg)
        odom.header.frame_id = self.frame_prefix+'wheel_odom'
        odom.child_frame_id = self.frame_prefix+'slam_base_link'
        odom.pose.pose.position.z = 0.
        self.odom_pub.publish(odom)
        t = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
        t.transform.translation.x = odom.pose.pose.position.x
        t.transform.translation.y = odom.pose.pose.position.y
        t.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(t)

    def on_cloud(self, msg):
        try:
            tf = self.buffer.lookup_transform('base_link', msg.header.frame_id,
                                              Time.from_msg(msg.header.stamp)).transform
        except TransformException:
            return
        t, q = tf.translation, tf.rotation
        # This lookup is only the rigid sensor mount, not map->base_link.
        points = transform_xyz(decode_xyz(msg), [t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        scan = LaserScan()
        scan.header = deepcopy(msg.header)
        scan.header.frame_id = self.frame_prefix+'slam_base_link'
        scan.angle_min = -math.pi
        scan.angle_increment = 2*math.pi/720
        scan.angle_max = scan.angle_min+719*scan.angle_increment
        scan.range_min, scan.range_max = 2., 30.
        scan.scan_time = .1
        scan.time_increment = 0.  # Instantaneous simulated cloud, no deskew implied.
        leveled = ground_level_returns(points) if self.level_ground else None
        ranges = laser_ranges(points) if leveled is None else laser_ranges(
            leveled, min_height=-float('inf'), max_height=float('inf'))
        scan.ranges = ranges.astype('float32').tolist()
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = SlamInputs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
