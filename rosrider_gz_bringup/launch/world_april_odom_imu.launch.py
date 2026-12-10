"""
world_april_odom_imu: as world_april_odom_imu_optical without the tags in the estimate:
the local EKF (encoders + IMU) alone, it drifts. carpet_localization still runs, to SEE the
drift: /carpet_pose against the EKF; map -> odom is fixed (identity, the robot starts at
the mat's origin), no carpet_fusion.

The four april worlds: the old AprilTag mat (world_april.sdf, 16 x 4 tags, 0.25 m apart,
id = row * 16 + column), one robot ($ROBOT_MODEL, no namespace), joystick through
twist_mux, the IMU bridged in all. Localization only, nothing drives. They differ only in
the odometry under the localization:
  world_april                    perfect: gazebo's true pose (no noise, no slip)
  world_april_odom_optical       wheel encoders (slip), + tags
  world_april_odom_imu_optical   wheel encoders + IMU in an EKF, + tags
  world_april_odom_imu           wheel encoders + IMU in an EKF, no tags in the estimate
Tags: carpet_localization (the corners of all tags in view fitted together) -> /carpet_pose;
carpet_fusion: /carpet_pose + odometry -> /carpet/fused_pose and map -> odom (the same
fusion as carpet_driver.py on the loop). rviz: april.rviz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    ROBOT_MODEL = os.environ['ROBOT_MODEL']

    pkg_rosrider_gz_bringup = get_package_share_directory('rosrider_gz_bringup')
    pkg_rosrider_gz_gazebo = get_package_share_directory('rosrider_gz_gazebo')
    pkg_rosrider_description = get_package_share_directory('rosrider_description')
    pkg_rosrider_node = get_package_share_directory('rosrider_node')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_rosrider_image = get_package_share_directory('rosrider_image')

    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')
    custom_joy_config = os.path.join(pkg_rosrider_node, 'param', 'f710.config.yaml')
    use_ukf = LaunchConfiguration('use_ukf')
    ekf_config = os.path.join(pkg_rosrider_gz_bringup, 'config', 'ekf_gazebo_odom_imu.yaml')
    ukf_config = os.path.join(pkg_rosrider_gz_bringup, 'config', 'ukf_gazebo_odom_imu.yaml')

    urdf_file = os.path.join(pkg_rosrider_description, 'urdf', f'{ROBOT_MODEL}.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    robot_sdf_path = os.path.join(pkg_rosrider_gz_gazebo, 'worlds', f'robot_{ROBOT_MODEL}.sdf')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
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
        event_handler=OnProcessStart(target_action=bridge, on_start=[spawn_robot_cmd])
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

    camera_frame = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_optical_frame', 'duckiebot/camera_optical_frame/robot_camera'],
        name='camera_frame_publisher',
        output='screen'
    )

    # gazebo's odometry has no useful covariance: /odom_gz -> /odom with ours
    odom_covariance_injector = Node(
        package='rosrider_gz_bringup',
        executable='odom_covariance_injector.py',
        name='odom_covariance_injector',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    imu_covariance_injector = Node(
        package='rosrider_gz_bringup',
        executable='imu_covariance_injector.py',
        name='imu_covariance_injector',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # local filter: encoders + IMU -> /odometry/filtered_local, odom -> base_footprint
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_node',
        output='screen',
        parameters=[ekf_config, {'use_sim_time': True}],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        condition=UnlessCondition(use_ukf)
    )

    ukf_node = Node(
        package='robot_localization',
        executable='ukf_node',
        name='ukf_local_node',
        output='screen',
        parameters=[ukf_config, {'use_sim_time': True}],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        condition=IfCondition(use_ukf)
    )

    fix_p_matrix_node = Node(
        package='rosrider_gz_bringup',
        executable='fix_p_matrix.py',
        name='fix_p_matrix',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    rectify_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        remappings=[
            ('image', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
            ('image_rect', '/image_rect')
        ]
    )

    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag',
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

    # the old mat: 16 x 4 tags, 0.25 m apart, black squares 0.12 m, tag 0 at the origin
    carpet_localization = Node(
        package='rosrider_gz_bringup',
        executable='carpet_localization.py',
        name='carpet_localization',
        parameters=[{
            'nx': 16, 'ny': 4, 'pitch': 0.25, 'tag_size': 0.12,
            'use_sim_time': True,
        }],
        output='screen'
    )

    # no fusion here: map -> odom fixed, so /carpet_pose (map) and the EKF (odom) can be compared
    map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        name='map_odom_publisher',
        parameters=[{'use_sim_time': True}],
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
        remappings=[('/cmd_vel', '/cmd_vel_joy')]
    )

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[twist_mux_config, {'use_sim_time': True}],
        remappings=[('cmd_vel_out', 'cmd_vel')]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_world_april_odom_imu',
        arguments=['-d', os.path.join(pkg_rosrider_gz_bringup, 'rviz', 'april.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('launch_rviz'))
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('use_ukf', default_value='false'),
        gz_sim,
        bridge,
        spawn_robot_after_bridge,
        robot_state_publisher,
        camera_frame,
        odom_covariance_injector,
        imu_covariance_injector,
        ekf_node,
        ukf_node,
        fix_p_matrix_node,
        rectify_node,
        apriltag_node,
        apriltag_overlay,
        carpet_localization,
        map_odom,
        joy_node,
        teleop_twist_joy_node,
        twist_mux_node,
        rviz,
    ])
