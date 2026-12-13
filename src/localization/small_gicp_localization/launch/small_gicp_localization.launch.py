from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("small_gicp_localization"), "config", "localization.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
            DeclareLaunchArgument(
                "pcd_file",
                description="Absolute path of the target PCD map",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("bringup"), "map", "rmuc_2027.pcd"]
                ),
            ),
            DeclareLaunchArgument(
                "cloud_topic",
                default_value="/livox/scan",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(
                package="small_gicp_localization",
                executable="small_gicp_localization_node",
                name="small_gicp_localization_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("config_file"),
                    {
                        "pcd_file": LaunchConfiguration("pcd_file"),
                        "cloud_registered_topic": LaunchConfiguration("cloud_topic"),
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                    },
                ],
            ),
        ]
    )
