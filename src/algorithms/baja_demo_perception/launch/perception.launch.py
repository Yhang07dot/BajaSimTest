from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='baja_demo_perception', executable='perception',
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
