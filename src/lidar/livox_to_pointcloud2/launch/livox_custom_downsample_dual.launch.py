from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_param_file = PathJoinSubstitution(
        [
            FindPackageShare("livox_to_pointcloud2"),
            "config",
            "dual_livox_custom_downsample.yaml",
        ]
    )

    param_file_arg = DeclareLaunchArgument(
        "param_file",
        default_value=default_param_file,
        description="YAML file for two downsample nodes",
    )

    node_1 = Node(
        package="livox_to_pointcloud2",
        executable="livox_custom_downsample_node",
        name="livox_custom_downsample_node_1",
        output="screen",
        parameters=[LaunchConfiguration("param_file")],
    )

    node_2 = Node(
        package="livox_to_pointcloud2",
        executable="livox_custom_downsample_node",
        name="livox_custom_downsample_node_2",
        output="screen",
        parameters=[LaunchConfiguration("param_file")],
    )

    return LaunchDescription(
        [
            param_file_arg,
            node_1,
            node_2,
        ]
    )
