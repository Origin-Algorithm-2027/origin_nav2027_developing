import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('cmd_vel_speed_test'),
        'params',
        'cmd_vel_speed_test.yaml'
    )

    return LaunchDescription([
        Node(
            package='cmd_vel_speed_test',
            executable='cmd_vel_speed_test_node',
            name='cmd_vel_speed_test',
            output='screen',
            parameters=[params_file],
        )
    ])
