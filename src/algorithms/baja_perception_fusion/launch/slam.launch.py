from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='baja_perception_fusion',
            executable='slam_2d',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
