from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cloud_qos', default_value='best_effort',
                              description='best_effort matches the current platform; '
                                          'reliable requires a reliable cloud publisher'),
        Node(package='baja_demo_perception', executable='perception',
             parameters=[{'use_sim_time': True,
                          'cloud_qos': LaunchConfiguration('cloud_qos')}],
             output='screen'),
    ])
