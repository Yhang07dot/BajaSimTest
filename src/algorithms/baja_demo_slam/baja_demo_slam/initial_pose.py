"""Give AMCL a manual pose prior with explicit uncertainty, never pose truth."""
import math

import rclpy
from rclpy.node import Node
from nav2_msgs.srv import SetInitialPose


def main(args=None):
    rclpy.init(args=args)
    node = Node('amcl_initial_pose')
    try:
        x = float(node.declare_parameter('x', 0.).value)
        y = float(node.declare_parameter('y', 0.).value)
        yaw = float(node.declare_parameter('yaw', 0.).value)
        frame = node.declare_parameter('map_frame', 'slam_map').value
        service = node.declare_parameter('service', '/slam/set_initial_pose').value
        client = node.create_client(SetInitialPose, service)
        if not client.wait_for_service(timeout_sec=30.):
            raise RuntimeError('AMCL initial-pose service unavailable: '+service)
        request = SetInitialPose.Request()
        request.pose.header.frame_id = frame
        request.pose.header.stamp = node.get_clock().now().to_msg()
        request.pose.pose.pose.position.x = x
        request.pose.pose.pose.position.y = y
        request.pose.pose.pose.orientation.z = math.sin(yaw/2)
        request.pose.pose.pose.orientation.w = math.cos(yaw/2)
        request.pose.pose.covariance[0] = .25
        request.pose.pose.covariance[7] = .25
        request.pose.pose.covariance[35] = math.radians(15.)**2
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
        if not future.done() or future.exception() is not None:
            raise RuntimeError('AMCL initial-pose request failed')
        node.get_logger().info('Sent pose prior with stddev 0.5 m, 0.5 m, 15 deg')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
