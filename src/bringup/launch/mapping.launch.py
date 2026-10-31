"""Build maps from Adaptive-LIO clouds without a ground-segmentation node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_dir = get_package_share_directory('bringup')
    adaptive_lio_dir = get_package_share_directory('adaptive_lio')
    params_file = os.path.join(bringup_dir, 'params', 'mapper_params_online_async.yaml')

    scan_min_height = LaunchConfiguration('scan_min_height')
    scan_max_height = LaunchConfiguration('scan_max_height')
    rviz = LaunchConfiguration('rviz')
    adaptive_lio_cfg_dir = LaunchConfiguration('adaptive_lio_cfg_dir')

    livox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('livox_ros_driver2'),
            'launch', 'msg_MID360_launch.py')),
    )
    adaptive_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            adaptive_lio_dir, 'launch', 'run.launch.py')),
        launch_arguments={
            'adaptive_lio_cfg_dir': adaptive_lio_cfg_dir,
            'rviz': 'false',
        }.items(),
    )
    tf_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'tf.launch.py')),
    )

    # Project a configurable height band in base_link into a 2D scan.
    # This is a geometric height cutoff, not terrain classification.
    pointcloud_to_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan_node',
        output='screen',
        parameters=[{
            'target_frame': 'base_link',
            'transform_tolerance': 0.1,
            'min_height': ParameterValue(scan_min_height, value_type=float),
            'max_height': ParameterValue(scan_max_height, value_type=float),
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0043,
            'scan_time': 0.3333,
            'range_min': 0.4,
            'range_max': 15.0,
            'use_inf': True,
            'inf_epsilon': 1.0,
        }],
        remappings=[('cloud_in', '/livox/scan'), ('scan', '/scan')],
    )
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': params_file,
            'use_sim_time': 'false',
        }.items(),
    )
    start_rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(bringup_dir, 'rviz', 'mapping.rviz')],
        output='screen',
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'adaptive_lio_cfg_dir',
            default_value=os.path.join(adaptive_lio_dir, 'config', 'mapping_m.yaml'),
            description='Adaptive-LIO configuration file'),
        DeclareLaunchArgument(
            'scan_min_height', default_value='0.2',
            description='Minimum point height in base_link for /scan (meters)'),
        DeclareLaunchArgument(
            'scan_max_height', default_value='1.0',
            description='Maximum point height in base_link for /scan (meters)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch mapping RViz'),
        tf_bringup,
        livox,
        adaptive_lio,
        pointcloud_to_scan,
        slam_toolbox,
        start_rviz,
    ])
