import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node

def generate_launch_description():

    ROBOT_MODEL = os.environ['ROBOT_MODEL']

    pkg_rosrider_gz_bringup = get_package_share_directory('rosrider_gz_bringup')
    pkg_rosrider_gz_gazebo = get_package_share_directory('rosrider_gz_gazebo')
    pkg_rosrider_description = get_package_share_directory('rosrider_description')
    pkg_rosrider_node = get_package_share_directory('rosrider_node')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_rosrider_image = get_package_share_directory('rosrider_image')

    use_ukf = LaunchConfiguration('use_ukf')
    launch_rviz = LaunchConfiguration('launch_rviz')

    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')
    custom_joy_config = os.path.join(pkg_rosrider_node, 'param', 'f710.config.yaml')

    ekf_local_config_path = os.path.join(pkg_rosrider_gz_bringup, 'config', 'ekf_gazebo_odom_imu.yaml')
    ekf_global_config_path = os.path.join(pkg_rosrider_gz_bringup, 'config', 'ekf_gazebo_odom_imu_optical.yaml')
    ukf_local_config_path = os.path.join(pkg_rosrider_gz_bringup, 'config', 'ukf_gazebo_odom_imu.yaml')
    ukf_global_config_path = os.path.join(pkg_rosrider_gz_bringup, 'config', 'ukf_gazebo_odom_imu_optical.yaml')

    urdf_file = os.path.join(pkg_rosrider_description, 'urdf', f'{ROBOT_MODEL}.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    robot_sdf_path = os.path.join(pkg_rosrider_gz_gazebo, 'worlds', f'robot_{ROBOT_MODEL}.sdf')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': f'-r {os.path.join(pkg_rosrider_gz_gazebo, "worlds", "world_april.sdf")}'
            }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_rosrider_gz_bringup, 'bridge', f'{ROBOT_MODEL}_gz_ekf_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
            'use_sim_time': True
        }],
        output='screen'
    )

    spawn_robot_cmd = ExecuteProcess(
        cmd=[
            'gz', 'service', '-s', '/world/default/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', f'sdf_filename: "{robot_sdf_path}", name: "{ROBOT_MODEL}"'
        ],
        output='screen'
    )

    spawn_robot_after_bridge = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=bridge,
            on_start=[spawn_robot_cmd],
        )
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            {'use_sim_time': True},
            {'robot_description': robot_description},
            {'frame_prefix': ''},
            {'publish_frequency': 30.0}
        ]
    )

    static_transform_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_optical_frame', 'duckiebot/camera_optical_frame/robot_camera'],
        name='static_transform_publisher',
        output='screen'
    )

    ekf_node_local = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_node',
        output='screen',
        parameters=[
            ekf_local_config_path,
            {'use_sim_time': True}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        condition=UnlessCondition(use_ukf)
    )

    ukf_node_local = Node(
        package='robot_localization',
        executable='ukf_node',
        name='ukf_local_node',
        output='screen',
        parameters=[
            ukf_local_config_path,
            {'use_sim_time': True}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        condition=IfCondition(use_ukf)
    )

    ekf_node_global = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global_node',
        output='screen',
        parameters=[
            ekf_global_config_path,
            {'use_sim_time': True}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_global')],
        condition=UnlessCondition(use_ukf)
    )

    ukf_node_global = Node(
        package='robot_localization',
        executable='ukf_node',
        name='ukf_global_node',
        output='screen',
        parameters=[
            ukf_global_config_path,
            {'use_sim_time': True}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_global')],
        condition=IfCondition(use_ukf)
    )

    apriltag_localization = Node(
        package='rosrider_gz_bringup',
        executable='apriltag_localization.py',
        name='apriltag_localization',
        parameters=[
            {'map_frame': 'map'},
            {'use_sim_time': True},
        ],
        output='screen'
    )

    apriltag_navigation = Node(
        package='rosrider_gz_bringup',
        executable='apriltag_navigation.py',
        name='apriltag_navigation',
        parameters=[
            {'odom_topic': '/odometry/filtered_global'},
            {'cmd_topic': '/cmd_vel_stack'},
            {'use_sim_time': True}
        ],
        output='screen'
    )

    racetrack_navigation = Node(
        package='rosrider_image',
        executable='racetrack.py',
        name='racetrack',
        parameters=[{
            'ekf_topic': '/odometry/filtered_global',
            'pose_topic': '/robot_pose_leveled',
            'cmd_topic': '/cmd_vel_stack',
            'use_sim_time': True,
            # speed
            'v_max': 0.25,
            'v_entry': 0.2,
            'linear_accel': 0.5,
            'linear_decel': 0.5,
            # steering
            'pose_latency_sec': 0.1,
            'k_heading': 5.0,
            'k_lateral': 6.0,
        }],
        output='screen',
        emulate_tty=True,
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_world_april_ekf',
        arguments=['-d', os.path.join(pkg_rosrider_gz_bringup, 'rviz', 'april_localization_ekf_map.rviz'), '--fullscreen'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(launch_rviz)
    )

    fix_p_matrix_node = Node(
        package='rosrider_gz_bringup',
        executable='fix_p_matrix.py',
        name='fix_p_matrix',
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ]
    )

    odom_covariance_injector = Node(
        package='rosrider_gz_bringup',
        executable='odom_covariance_injector.py',
        name='odom_covariance_injector',
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ]
    )

    imu_covariance_injector = Node(
        package='rosrider_gz_bringup',
        executable='imu_covariance_injector.py',
        name='imu_covariance_injector',
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ]
    )

    rectify_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node',
        output='screen',
        parameters=[
            {'use_sim_time': True}
        ],
        remappings=[
            ('image', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
            ('image_rect', '/image_rect')
        ]
    )

    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        remappings=[
            ('image_rect', '/image_rect'),
            ('camera_info', '/camera_info')
        ],
        parameters=[
            os.path.join(pkg_rosrider_image, 'param', 'apriltag.yaml'),
            {'use_sim_time': True}
        ],
        output='screen'
    )

    apriltag_overlay = Node(
        package='rosrider_image',
        executable='apriltag_overlay.py',
        name='apriltag_overlay',
        parameters=[
            {'image_topic': '/image_rect'},
            {'use_sim_time': True},
        ],
        output='screen'
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'device_id': 0,
            'deadzone': 0.3,
            'autorepeat_rate': 20.0,
            'use_sim_time': True,
        }, custom_joy_config]
    )

    teleop_twist_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[
            custom_joy_config,
            {'publish_stamped_twist': False},
            {'use_sim_time': True}
        ],
        remappings=[
            ('/cmd_vel', '/cmd_vel_joy')
        ]
    )

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[
            twist_mux_config,
            {'use_sim_time': True}
        ],
        remappings=[
            ('cmd_vel_out', 'cmd_vel')
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('use_ukf', default_value='false'),
        gz_sim,
        bridge,
        spawn_robot_after_bridge,
        odom_covariance_injector,
        imu_covariance_injector,
        robot_state_publisher,
        static_transform_publisher,
        fix_p_matrix_node,
        rectify_node,
        ekf_node_local,
        ukf_node_local,
        ekf_node_global,
        ukf_node_global,
        apriltag_node,
        apriltag_overlay,
        apriltag_localization,
        apriltag_navigation,
        joy_node,
        teleop_twist_joy_node,
        twist_mux_node,
        rviz
    ])