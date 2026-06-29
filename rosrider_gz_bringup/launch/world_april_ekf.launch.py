import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression

from launch_ros.actions import Node

def generate_launch_description():

    ROBOT_MODEL = os.environ['ROBOT_MODEL']

    pkg_rosrider_gz_bringup = get_package_share_directory('rosrider_gz_bringup')
    pkg_rosrider_gz_gazebo = get_package_share_directory('rosrider_gz_gazebo')
    pkg_rosrider_description = get_package_share_directory('rosrider_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_rosrider_image = get_package_share_directory('rosrider_image')

    launch_rviz = LaunchConfiguration('launch_rviz')
    use_ukf = LaunchConfiguration('use_ukf')

    imu = LaunchConfiguration('imu')
    optical = LaunchConfiguration('optical')

    full_config_path = PythonExpression([
        f"'{pkg_rosrider_gz_bringup}/config/' + ",
        "('ukf_' if '", use_ukf, "' == 'true' else 'ekf_') + ",
        "'gazebo_odom_' + ",
        "'_'.join(filter(None, [",
        "    'imu' if '", imu, "' == 'true' else '',",
        "    'optical' if ('", optical, "' == 'true' or ('", imu, "' != 'true' and '", optical, "' != 'true')) else ''",
        "])) + '.yaml'"
    ])

    print_path_action = LogInfo(
        msg=['robot_localization config file path is: ', full_config_path]
    )

    urdf_file = os.path.join(pkg_rosrider_description, 'urdf', f'{ROBOT_MODEL}.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    robot_sdf_path = os.path.join(pkg_rosrider_gz_gazebo, 'worlds', f'robot_{ROBOT_MODEL}.sdf')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r {os.path.join(pkg_rosrider_gz_gazebo, 'worlds', 'world_april.sdf')}'
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_rosrider_gz_bringup, 'bridge', f'{ROBOT_MODEL}_gz_ekf_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local'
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
            {'publish_frequency': 20.0}
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_rosrider_gz_bringup, 'rviz', 'april_localization_ekf.rviz'), '--fullscreen'],
        condition=IfCondition(launch_rviz)
    )

    static_transform_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_optical_frame', 'duckiebot/camera_optical_frame/robot_camera'],
        name='static_transform_publisher',
        output='screen'
    )

    ukf_node = Node(
        package='robot_localization',
        executable='ukf_node',
        name='ukf_filter_node',
        output='screen',
        parameters=[
            full_config_path,
            {'use_sim_time': True}
        ],
        condition=IfCondition(use_ukf)
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            full_config_path,
            {'use_sim_time': True}
        ],
        condition=UnlessCondition(use_ukf)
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

    covariance_injector = Node(
        package='rosrider_gz_bringup',
        executable='odom_covariance_injector.py',
        name='odom_covariance_injector',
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

    apriltag_localization = Node(
        package='rosrider_gz_bringup',
        executable='apriltag_localization.py',
        name='apriltag_localization',
        parameters=[
            {'use_sim_time': True},
        ],
        output='screen'
    )

    apriltag_navigation = Node(
        package='rosrider_gz_bringup',
        executable='apriltag_navigation.py',
        name='apriltag_navigation',
        parameters=[
            {'use_sim_time': True},
            {'odom_topic': '/odometry/filtered'},
            {'optical_routing': False}
        ],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('use_ukf', default_value='false'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('optical', default_value='true'),
        gz_sim,
        bridge,
        spawn_robot_after_bridge,
        covariance_injector,
        robot_state_publisher,
        static_transform_publisher,
        fix_p_matrix_node,
        rectify_node,
        ukf_node,
        ekf_node,
        apriltag_node,
        apriltag_overlay,
        apriltag_localization,
        apriltag_navigation,
        rviz,
        print_path_action
    ])