'''
Copyright (c) 2026 Acada Robotics and Can Altineller

world_april_odom_imu_optical: wheel encoders (/odom_gz -> odom_covariance_injector ->
/odom) and IMU (/imu/data_gz -> imu_covariance_injector -> /imu/data) in a local EKF
(ekf_gazebo_odom_imu.yaml, use_ukf:=true for the UKF) -> /odometry/filtered_local and
odom -> base_footprint (bridge/<robot>_gz_ekf_bridge.yaml). carpet_driver on
/odometry/filtered_local.

The april worlds: one robot ($ROBOT_MODEL, no namespace) on the 16 x 4 AprilTag mat
(world_april.sdf: tags 0.25 m apart, id = row * 16 + column), the IMU bridged in all,
the robot parked on the mat's dock facing east. They differ in the odometry under the tags:
  world_april                    perfect: gazebo's true pose (no noise, no slip)
  world_april_odom_optical       wheel encoders (slip), + tags
  world_april_odom_imu_optical   wheel encoders + IMU in an EKF, + tags
The localization and the loop are the robot's own launches, rosrider_image
carpet_localization.launch.py and carpet_driver.launch.py (sim time, gazebo's camera_info and
odometry): carpet_localization (the corners of all tags in view fitted together) ->
/carpet_pose; carpet_driver, the same one as on the carpet loop, with the mat's track
(rosrider_image/floor/mat_16x4_stadium.yaml: one clockwise lane, two straights and two
half circles, the dock beside it by the top-left corner): /carpet_pose + odometry -> /carpet/fused_pose and
map -> odom. Idle it only localizes (drive with the joystick through twist_mux); on
/card/command, start drives the loop from the dock, dock drives round to it and stops,
stop brakes; calibrate_trim / _spin / _optical from the dock. rviz: april.rviz, the
map frame fixed (the mat), the lane, the route ahead, the fused pose, the tags' pose, the
odometry, and gazebo's true pose to compare (ground_truth_map.py: /ground_truth/odom
restamped in map -> /ground_truth/odom_map).

  ros2 topic pub --once /card/command std_msgs/msg/String "{data: start}"
'''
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
            # parked on the mat's dock (spot 0, the lane's start), facing east along the lane
            '--req', f'sdf_filename: "{robot_sdf_path}", name: "{ROBOT_MODEL}", '
                     'pose: {position: {x: 0.25, y: -0.125, z: 0.0}}'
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

    # the robot's own launches (rosrider_image), the same files the duckiebot runs: the
    # mat's localization, and carpet_driver with the mat's track
    carpet_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_rosrider_image, 'launch', 'carpet_localization.launch.py')),
        launch_arguments={'floor': 'mat', 'use_sim_time': 'true', 'camera_info_topic': '/camera_info',
                          'max_rms_px': '3.0'}.items(),
    )

    carpet_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_rosrider_image, 'launch', 'carpet_driver.launch.py')),
        launch_arguments={'floor': 'mat', 'use_sim_time': 'true', 'odom_topic': '/odometry/filtered_local',
                          'fix_alpha': '0.5', 'pivot_w_min': '0.25',
                          'pivot_lead_sec': '0.3', 'pivot_tol_deg': '1.5',
                          'imu': 'true'}.items(),
    )

    # gazebo's true pose on /ground_truth/odom, to compare in rviz (not used by anything)
    ground_truth_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ground_truth_bridge',
        arguments=[f'/model/{ROBOT_MODEL}/world_odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
        remappings=[(f'/model/{ROBOT_MODEL}/world_odometry', '/ground_truth/odom')],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # the true pose restamped in map (gazebo stamps it odom, but it is the world = the mat)
    ground_truth_map = Node(
        package='rosrider_gz_bringup',
        executable='ground_truth_map.py',
        name='ground_truth_map',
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
        name='rviz2_world_april_odom_imu_optical',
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
        carpet_driver,
        ground_truth_map,
        ground_truth_bridge,
        joy_node,
        teleop_twist_joy_node,
        twist_mux_node,
        rviz,
    ])
