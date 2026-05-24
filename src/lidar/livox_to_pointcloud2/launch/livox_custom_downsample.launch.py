from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    input_topic_arg = DeclareLaunchArgument(
        "input_topic",
        default_value="/livox/lidar",
        description="Input livox CustomMsg topic",
    )
    output_topic_arg = DeclareLaunchArgument(
        "output_topic",
        default_value="/livox/custom",
        description="Output downsampled CustomMsg topic",
    )
    downsample_step_arg = DeclareLaunchArgument(
        "downsample_step",
        default_value="2",
        description="Keep one point every N points",
    )

    downsample_node = Node(
        package="livox_to_pointcloud2",
        executable="livox_custom_downsample_node",
        name="livox_custom_downsample_node",
        output="screen",
        parameters=[
            {
                "input_topic": LaunchConfiguration("input_topic"),
                "output_topic": LaunchConfiguration("output_topic"),
                "downsample_step": LaunchConfiguration("downsample_step"),
            }
        ],
    )

    return LaunchDescription(
        [
            input_topic_arg,
            output_topic_arg,
            downsample_step_arg,
            downsample_node,
        ]
    )
