from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    enemy_base_x = LaunchConfiguration('enemy_base_x')
    enemy_base_y = LaunchConfiguration('enemy_base_y')

    enemy_base_x_cmd = DeclareLaunchArgument(
        'enemy_base_x',
        default_value='0.0',
        description='Enemy Base X'
    )

    enemy_base_y_cmd = DeclareLaunchArgument(
        'enemy_base_y',
        default_value='0.0',
        description='Enemy Base Y'
    )

    base_link_to_livox_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_livox',
        arguments=[
            '-0.04', '-0.155', '-0.33',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'aft_mapped', 'base_link'    # ?? 连到kf mppi会规划错误
        ]
    )

    aft_mapped_to_base_link_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='aft_mapped_to_base_link',
        arguments=[
            '0.0', '0.0', '0.0',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'aft_mapped', 'livox_frame'
        ]
    )

    map_to_odom_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        arguments=[
            '0.88', '-0.816', '0.0',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'map', 'odom'
        ]
    )

    map_to_enemy_base_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_enemy_base',
        arguments=[
            enemy_base_x, enemy_base_y, '0.0',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'map', 'enemy_base'
        ]
    )

    return LaunchDescription([
        enemy_base_x_cmd,
        enemy_base_y_cmd,
        # base_link_to_livox_node,
        aft_mapped_to_base_link_node,
        # map_to_odom_node,
        map_to_enemy_base_node,
    ])