from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def slam_node(context):
    localize = LaunchConfiguration('localization').perform(context).lower() == 'true'
    backend = LaunchConfiguration('localizer').perform(context)
    prefix = LaunchConfiguration('frame_prefix').perform(context)
    output = LaunchConfiguration('output_prefix').perform(context).rstrip('/')
    share = Path(get_package_share_directory('slam_toolbox'))
    defaults = share/'config'/('mapper_params_localization.yaml' if localize else 'mapper_params_online_async.yaml')
    params = {'use_sim_time': True, 'map_frame': prefix+'slam_map',
              'odom_frame': prefix+'wheel_odom', 'base_frame': prefix+'slam_base_link',
              'scan_topic': output+'/scan', 'resolution': .1, 'map_update_interval': 1.,
              'max_laser_range': 30., 'min_laser_range': 2.,
              'minimum_travel_distance': .3, 'minimum_time_interval': .1}
    if localize:
        filename = LaunchConfiguration('map_file').perform(context)
        initial = [float(LaunchConfiguration('initial_'+axis).perform(context))
                   for axis in ('x', 'y', 'yaw')]
        if backend == 'amcl':
            map_yaml = Path(filename).resolve().parent/'occupancy.yaml'
            if not filename or not map_yaml.is_file():
                raise RuntimeError('AMCL requires occupancy.yaml alongside map_file pose graph prefix')
            namespace = output.strip('/')
            amcl = {'use_sim_time':True, 'global_frame_id':prefix+'slam_map',
                    'odom_frame_id':prefix+'wheel_odom', 'base_frame_id':prefix+'slam_base_link',
                    'scan_topic':output+'/scan', 'map_topic':output+'/map',
                    'set_initial_pose':False,
                    'robot_model_type':'nav2_amcl::DifferentialMotionModel',
                    'alpha1':.2, 'alpha2':.2, 'alpha3':.2, 'alpha4':.2,
                    'laser_model_type':'likelihood_field', 'laser_min_range':2., 'laser_max_range':30.,
                    'laser_likelihood_max_dist':2., 'sigma_hit':.2, 'z_hit':.9, 'z_rand':.1,
                    'max_beams':120, 'min_particles':500, 'max_particles':2000,
                    'update_min_d':.1, 'update_min_a':.05, 'resample_interval':1,
                    'transform_tolerance':.2, 'tf_broadcast':True}
            return [
                Node(package='nav2_map_server',executable='map_server',name='map_server',namespace=namespace,
                     parameters=[{'use_sim_time':True,'yaml_filename':str(map_yaml),
                                  'frame_id':prefix+'slam_map','topic_name':output+'/map'}],output='screen'),
                Node(package='nav2_amcl',executable='amcl',name='amcl',namespace=namespace,
                     parameters=[amcl],output='screen'),
                Node(package='baja_demo_slam',executable='initial_pose',name='initial_pose',namespace=namespace,
                     parameters=[{'use_sim_time':True,'x':initial[0],'y':initial[1],'yaw':initial[2],
                                  'map_frame':prefix+'slam_map','service':output+'/set_initial_pose'}],output='screen'),
                Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='localization_lifecycle',
                     namespace=namespace,parameters=[{'use_sim_time':True,'autostart':True,
                        'node_names':['map_server','amcl']}],output='screen')]
        if not filename or not all(Path(filename+suffix).is_file() for suffix in ('.posegraph', '.data')):
            raise RuntimeError('localization requires map_file:=/absolute/path/pose_graph (without suffix), with .posegraph and .data files')
        params.update(mode='localization', map_file_name=str(Path(filename).resolve()),
                      map_start_pose=initial)
    return [Node(package='slam_toolbox',
                 executable='localization_slam_toolbox_node' if localize else 'async_slam_toolbox_node',
                 name='slam_toolbox', parameters=[str(defaults), params],
                 remappings=[('map', output+'/map'), ('map_metadata', output+'/map_metadata')], output='screen')]


def generate_launch_description():
    rviz = Path(get_package_share_directory('baja_demo_slam'))/'config/slam.rviz'
    simulation = Path(get_package_share_directory('baja_perception_sim'))/'launch/simulation.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('start_simulation', default_value='false'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('level_ground', default_value='false'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('localizer', default_value='slam_toolbox', choices=['slam_toolbox','amcl']),
        DeclareLaunchArgument('frame_prefix', default_value=''),
        DeclareLaunchArgument('output_prefix', default_value='/slam'),
        DeclareLaunchArgument('start_bridge', default_value='true'),
        DeclareLaunchArgument('map_file', default_value=''),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('run_dir', default_value=str(Path.cwd()/'generated/slam_live')),
        GroupAction(actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={'headless':'true', 'rviz':'false', 'algorithm':'baja_demo_perception',
                'speed':LaunchConfiguration('speed'), 'run_dir':LaunchConfiguration('run_dir')}.items(),
            condition=IfCondition(LaunchConfiguration('start_simulation')))], scoped=True),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/model/test_vehicle/wheel_odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
             remappings=[('/model/test_vehicle/wheel_odometry', '/sensors/wheel/odom')],
             parameters=[{'use_sim_time': True}], output='screen',
             condition=IfCondition(LaunchConfiguration('start_bridge'))),
        Node(package='baja_demo_slam', executable='inputs', name=[LaunchConfiguration('frame_prefix'),'slam_inputs'],
             parameters=[{'use_sim_time': True, 'level_ground':LaunchConfiguration('level_ground'),
                          'frame_prefix':LaunchConfiguration('frame_prefix'),
                          'output_prefix':LaunchConfiguration('output_prefix')}], output='screen'),
        OpaqueFunction(function=slam_node),
        Node(package='rviz2', executable='rviz2', name='slam_rviz', arguments=['-d', str(rviz)],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
