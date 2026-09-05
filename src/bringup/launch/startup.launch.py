from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription,TimerAction,DeclareLaunchArgument,GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import LoadComposableNodes,ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
import yaml
from launch.substitutions import PythonExpression
import os

def generate_launch_description():
    bringup_dir = get_package_share_directory('bringup')
    region_behavior_dir = get_package_share_directory('region_behavior')
    nav_params_file = os.path.join(bringup_dir, 'params', 'nav2_params.yaml')
    globol_config = os.path.join(bringup_dir, 'params', 'global_config.yaml')

    with open(globol_config,'r') as f:
        global_params = yaml.safe_load(f)
    use_fake_referee_yaml = global_params.get('use_fake_referee',True)
    self_color_yaml = str(global_params.get('self_color','red')).lower()
    map_cfg = global_params.get('map', {})

    map_red_name = map_cfg.get('red')
    map_blue_name = map_cfg.get('blue')
    map_red_path = os.path.join(bringup_dir, 'map', map_red_name)
    map_blue_path = os.path.join(bringup_dir, 'map', map_blue_name)

    pcd_map_config = global_params.get('pcd_map', {})
    pcd_map_red_name = pcd_map_config.get('red')
    pcd_map_blue_name = pcd_map_config.get('blue')
    pcd_map_red_path = os.path.join(bringup_dir, 'pcd_map', pcd_map_red_name)
    pcd_map_blue_path = os.path.join(bringup_dir, 'pcd_map', pcd_map_blue_name)

    region_map_config = global_params.get('region_map', {})
    region_map_red_name = region_map_config.get('red')
    region_map_blue_name = region_map_config.get('blue')
    region_map_red_path = os.path.join(region_behavior_dir, 'config', region_map_red_name)
    region_map_blue_path = os.path.join(region_behavior_dir, 'config', region_map_blue_name)

    rviz_cfg = global_params.get('rviz', {})
    rviz_red_name = rviz_cfg.get('red', 'nav2_red.rviz')
    rviz_blue_name = rviz_cfg.get('blue', 'nav2_blue.rviz')
    rviz_red_path = os.path.join(bringup_dir, 'rviz', rviz_red_name)
    rviz_blue_path = os.path.join(bringup_dir, 'rviz', rviz_blue_name)

    buff_cfg = global_params.get('buff', {})
    buff_red = buff_cfg.get('red',{})
    buff_blue = buff_cfg.get('blue',{})
    buff_red_x = buff_red.get('x',0.0)
    buff_red_y = buff_red.get('y',0.0)
    buff_blue_x = buff_blue.get('x',0.0)
    buff_blue_y = buff_blue.get('y',0.0)

    outpost_cfg = global_params.get('outpost', {})
    outpost_red = outpost_cfg.get('red', {})
    outpost_blue = outpost_cfg.get('blue', {})
    outpost_red_x = outpost_red.get('x', 0.0)
    outpost_red_y = outpost_red.get('y', 0.0)
    outpost_blue_x = outpost_blue.get('x', 0.0)
    outpost_blue_y = outpost_blue.get('y', 0.0)



    use_fake_referee = LaunchConfiguration('use_fake_referee', default='false')
    use_fake_referee_cmd = DeclareLaunchArgument(
        'use_fake_referee',
        default_value=str(use_fake_referee_yaml).lower(),
        description='Whether to use fake referee'
    )

    self_color = LaunchConfiguration('self_color', default='red')
    self_color_yaml_cmd = DeclareLaunchArgument(
        'self_color',
        default_value=str(self_color_yaml).lower(),
        description='Self Color'
    )

    container = ComposableNodeContainer(
        name='container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        output='screen',
        parameters=[nav_params_file, {'autostart': True}],
    )
    
    tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('bringup')+"/launch/tf.launch.py"
        ),
        launch_arguments = {
            'buff_x': str(buff_red_x) if self_color_yaml == 'red' else str(buff_blue_x),
            'buff_y': str(buff_red_y) if self_color_yaml == 'red' else str(buff_blue_y),
            'outpost_x': str(outpost_red_x) if self_color_yaml == 'red' else str(outpost_blue_x),
            'outpost_y': str(outpost_red_y) if self_color_yaml == 'red' else str(outpost_blue_y),
        }.items()
    )

    livox_ros_driver2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('livox_ros_driver2')+"/launch/msg_MID360_launch.py"
        )
    )

    pointlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('point_lio_with_grid_map')+"/launch/point_lio.launch.py"
        ),
        #  launch_arguments={
        #                 'preprocess.blind':'2.0',
        #                   'point_filter_num': '4',  
        #                 #   'space_down_sample': 'True',
        #                   'filter_size_surf': '0.3',  
        #                   'filter_size_map': '0.3',
        #                   'pcd_save.pcd_save_en': 'True', 
        #                   }.items()
    )


    ada_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('adaptive_lio')+"/launch/run.launch.py"
        )
    )


    point_lio_rviz = Node(
        package="rviz2",
        executable="rviz2",
        namespace='',
        arguments=["-d", os.path.join(bringup_dir, 'rviz', 'loam_livox.rviz')],
        output="screen",
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )

    start_nav2_rviz_red = Node(
        package="rviz2",
        executable="rviz2",
        namespace='',
        arguments=["-d", rviz_red_path],
        output="screen",
        condition=IfCondition(PythonExpression(["'", self_color, "' == 'red'"])),
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )

    start_nav2_rviz_blue = Node(
        package="rviz2",
        executable="rviz2",
        namespace='',
        arguments=["-d", rviz_blue_path],
        output="screen",
        condition=IfCondition(PythonExpression(["'", self_color, "' == 'blue'"])),
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )


    referee_fake = Node(
            package="dec_tree",
            executable="referee_fake",
            namespace='',
            output="screen",
            condition=IfCondition(use_fake_referee),
    )

    dec = Node(
            package="dec_tree",
            executable="root",
            namespace='',
            output="both",
            parameters=[{'self_color': self_color}]
    )
    
    dec_radical = Node(
            package="dec_tree",
            executable="root_radical",
            namespace='',
            output="both",
            parameters=[{'self_color': self_color}]
        )
    
    dec_simple = Node(
            package="dec_tree",
            executable="root_simple",
            namespace='',
            output="both",
            parameters=[{'self_color': self_color}]
        )
    
    seg = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('linefit_ground_segmentation_ros')+"/launch/segmentation.launch.py"
        )
    )

    # load_map_server = LoadComposableNodes(
    #     target_container='container',
    #     composable_node_descriptions=[
    #         ComposableNode(
    #             package='nav2_map_server',
    #             plugin='nav2_map_server::MapServer',
    #             #parameters=[{'yaml_filename': os.path.join(bringup_dir, 'map', 'eight_corner.yaml')}],
    #             # parameters=[{'yaml_filename': os.path.join(bringup_dir, 'map', '0417.yaml')}],
    #             parameters=[{'yaml_filename': os.path.join(bringup_dir, 'map', '0507.yaml')}],
    #             # parameters=[{'yaml_filename': os.path.join(bringup_dir, 'map', 'rmul.yaml')}],
    #             # parameters=[{'yaml_filename': os.path.join(bringup_dir, 'map', 'gym2.yaml')}],
    #             # parameters=[{'yaml_filename': os.path.join(bringup_dir, 'map', 'blank.yaml')}],
    #             # parameters=[{'yaml_filename': os.path.join(bringup_dir, 'map', 'rmuc_2025_normalized.yaml')}],
    #             name='map_server',),
    #         ComposableNode(
    #             package='nav2_lifecycle_manager',
    #             plugin='nav2_lifecycle_manager::LifecycleManager',
    #             name='lifecycle_manager_localization',
    #             parameters=[{'autostart': True,
    #                          'node_names': ['map_server']}]),
    #      ],
    # )

    def make_map_server_loader(map_path, condition_expr):
        return LoadComposableNodes(
            target_container='container',
            condition=IfCondition(PythonExpression(condition_expr)),
            composable_node_descriptions=[
                ComposableNode(
                    package='nav2_map_server',
                    plugin='nav2_map_server::MapServer',
                    parameters=[{'yaml_filename': map_path}],
                    name='map_server',
                ),
                ComposableNode(
                    package='nav2_lifecycle_manager',
                    plugin='nav2_lifecycle_manager::LifecycleManager',
                    name='lifecycle_manager_localization',
                    parameters=[{
                        'autostart': True,
                        'node_names': ['map_server']
                    }],
                ),
            ],
        )

    load_map_server_red = make_map_server_loader(
        map_red_path,
        ["'", self_color, "' == 'red'"]
    )

    load_map_server_blue = make_map_server_loader(
        map_blue_path,
        ["'", self_color, "' == 'blue'"]
    )


    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('nav')+"/launch/bringup_launch.py"        
        )
    )



    selected_pcd_map_path = (
        pcd_map_red_path if self_color_yaml == 'red' else pcd_map_blue_path
    )

    selected_region_map_path = (
        region_map_red_path if self_color_yaml == 'red' else region_map_blue_path
    )


    sc_loc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('sc_relocalization')+"/launch/run.launch.py"
        ),
        launch_arguments={'map_path': selected_pcd_map_path}.items()
    )

    fake_baselink = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('fake_baselink')+"/launch/fake_baselink.launch.py"
        )
    )

    # cmd_vel_speed_test = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         get_package_share_directory('cmd_vel_speed_test') + "/launch/cmd_vel_speed_test.launch.py"
    #     )
    # )
    p_to_l = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        namespace='',
        output="screen",
        parameters=[{
            'target_frame': 'base_link',
            'transform_tolerance': 0.1,
            'min_height': 0.63,
            'max_height': 0.8,
            'angle_min': -3.14159,  # -M_PI/2
            'angle_max': 3.14159,  # M_PI/2
            'angle_increment': 0.0043,  # M_PI/360.0
            'scan_time': 0.3333,
            'range_min': 0.4,
            'range_max': 15.0,
            'use_inf': True,
            'inf_epsilon': 1.0
        }],
        remappings=[('cloud_in',  ['/nonground']),
                ('scan',  ['/scan'])],
    )

    plan_checker = Node(
        package="local_plan_region_checker",
        executable="local_plan_region_checker_node",
        namespace='',
        output="screen",
    )

    pw=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('pw_for_livox')+"/launch/pw.launch.py"
        )
    )

    rm_serial = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('rm_serial')+"/launch/rm_serial.launch.py"
        ),
        launch_arguments={'use_fake_referee': use_fake_referee , 'self_color' : self_color}.items()
    )

    icp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            
            get_package_share_directory('icp_registration')+'/launch/icp.launch.py'
        )
    )
    gicp = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                
                get_package_share_directory('small_gicp_localization')+'/launch/small_gicp_localization.launch.py'
            )
        )


    state = Node(
        package="Sentry_state",
        executable="sentry_state",
        namespace='',
        output="both",
    )

    modify=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('modify_map_to_odom')+"/launch/modify.launch.py"
        )
    )

    calculatepose = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('calculate_attack_pose_if_available')+"/launch/calculatepose.launch.py"
        ),
        launch_arguments={'our_color': self_color}.items()
    )
   


    region = Node(
        package="region_behavior",
        executable="region_behavior_node",
        namespace='',
        output="screen",
        parameters=[
            {'self_color': self_color},
            {'yaml_path': selected_region_map_path},
        ]
    )
    check_invincible = Node(
        package="check_invincible",
        executable="check_invincible",
        namespace='',
        output="screen",
       
    )


    
    return LaunchDescription(
        [
            use_fake_referee_cmd,
            self_color_yaml_cmd ,
            # modify,
            livox_ros_driver2,
            gicp,
            rm_serial,
            # pointlio,
            ada_lio,
            container,
            referee_fake,
            tf,
            start_nav2_rviz_red,
            start_nav2_rviz_blue,   
            # seg,
            pw,
            load_map_server_red,
            load_map_server_blue,
            p_to_l,
            fake_baselink,
            # cmd_vel_speed_test,
            region,
            plan_checker,
            # TimerAction(period=4.0, actions=[gicp]),
            # TimerAction(period=4.0, actions=[nav2]),
            # TimerAction(period=4.0, actions=[dec]),
            # TimerAction(period=8.0, actions=[dec_simple]),
            TimerAction(period=8.0, actions=[check_invincible]),
            TimerAction(period=8.0, actions=[calculatepose]),
            TimerAction(period=8.0, actions=[state]),

        ]
    )
    
