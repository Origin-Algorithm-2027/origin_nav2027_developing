import launch
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    pw_livox_node = Node(
        package='pw_for_livox',
        executable='pw_for_livox_simu_node',
        name='pw_for_livox_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'accumulate_frames': 1,
                     'lidar_frame':'livox_frame',
                     'odom_frame':'livox_frame',
                     'lidar_topic':'/pc_data',
                     'output_topic':'/lidar/accumulated_cloud'}],
    )

    patchworkpp_node = Node(
        package='patchworkpp',
        executable='demo',
        name='ground_segmentation',
        output='screen',
        parameters=[
            {'cloud_topic': '/lidar/accumulated_cloud'}, # Input pointcloud
            # {'cloud_topic': '/pc_data'},
            {'frame_id': 'livox_frame'},
            {'sensor_height': 0.33},
            {'num_iter': 4},             # Number of iterations for ground plane estimation using PCA.
            {'num_lpr': 100},             # Maximum number of points to be selected as lowest points representative.
            {'num_min_pts': 5},          # Minimum number of points to be estimated as ground plane in each patch.
            {'th_seeds': 0.1},           # threshold for lowest point representatives using in initial seeds selection of ground points.
            {'th_dist': 0.15},          # threshold for thickenss of ground.
            {'th_seeds_v': 0.1},        # threshold for lowest point representatives using in initial seeds selection of vertical structural points.
            {'th_dist_v': 0.2},          # threshold for thickenss of vertical structure.
            {'max_r': 100.0},             # max_range of ground estimation area
            {'min_r': 0.1},              # min_range of ground estimation area
            {'uprightness_thr': 0.5},  # threshold of uprightness using in Ground Likelihood Estimation(GLE). Please refer paper for more information about GLE.
            {'verbose': True},          # display verbose info
            {'display_time': True},     # display running_time and pointcloud sizes
            {'use_sim_time': use_sim_time}
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',),
        pw_livox_node,
        patchworkpp_node
    ])
 


