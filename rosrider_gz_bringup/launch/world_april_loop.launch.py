'''
Copyright (c) 2026 Acada Robotics and Can Altineller

One robot (ROBOT_MODEL, the duckiebot) on the carpet loop, no namespace.

  ros2 launch rosrider_gz_bringup world_april_loop.launch.py

The same chain as each robot of world_april_fleet.launch.py: bridge, odom covariance
injector, robot_state_publisher, fix_p_matrix, rectify, apriltag, carpet_localization and
carpet_driver. Unlike the fleet it keeps the joystick: carpet_driver drives cmd_vel_stack
through twist_mux, as on the real robot.
'''
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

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

    urdf_file = os.path.join(pkg_rosrider_description, 'urdf', f'{ROBOT_MODEL}.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    robot_sdf_path = os.path.join(pkg_rosrider_gz_gazebo, 'worlds', f'robot_{ROBOT_MODEL}.sdf')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': [PythonExpression(["'-s ' if '", LaunchConfiguration('headless'), "' == 'true' else ''"]),
                            f'-r {os.path.join(pkg_rosrider_gz_gazebo, "worlds", "world_april_loop.sdf")}']
            }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            # encoder odometry on /odom_gz (-> /odom via the injector) and /tf as on the real robot,
            # gazebo's true pose on /ground_truth/odom
            'config_file': os.path.join(pkg_rosrider_gz_bringup, 'bridge', f'{ROBOT_MODEL}_gz_loop_bridge.yaml'),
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
            # parked on dock spot 1 (cell 6.5, 5.5), nose north, towards the spur
            '--req', f'sdf_filename: "{robot_sdf_path}", name: "{ROBOT_MODEL}", '
                     'pose: {position: {x: 1.625, y: -1.375, z: 0.0}, '
                     'orientation: {z: 0.7071068, w: 0.7071068}}'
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

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_world_april',
        arguments=['-d', os.path.join(pkg_rosrider_gz_bringup, 'rviz', 'carpet_loop.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('launch_rviz'))
    )

    static_transform_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_optical_frame', 'duckiebot/camera_optical_frame/robot_camera'],
        name='static_transform_publisher',
        output='screen'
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
        name='apriltag',                                 # the key in apriltag.yaml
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

    # gazebo's odometry covariance is wrong: /odom_gz -> /odom with ours
    odom_covariance_injector = Node(
        package='rosrider_gz_bringup',
        executable='odom_covariance_injector.py',
        name='odom_covariance_injector',
        parameters=[
            {'use_sim_time': True},
        ],
        output='screen'
    )

    # the carpet's own localization (21 x 11, id = j * 21 + i), see carpet_localization.py
    carpet_localization = Node(
        package='rosrider_gz_bringup',
        executable='carpet_localization.py',
        name='carpet_localization',
        parameters=[
            {'use_sim_time': True},
        ],
        output='screen'
    )

    # drives the loop: 'start' on /card/command leaves the dock and joins the lane
    carpet_driver = Node(
        package='rosrider_gz_bringup',
        executable='carpet_driver.py',
        name='carpet_driver',
        parameters=[
            {'track_file': os.path.join(pkg_rosrider_image, 'floor', 'floor_21x11_track.yaml')},
            {'start_spot': 1, 'reverse': False},         # spawned on spot 1; clockwise, inner lane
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
        DeclareLaunchArgument('headless', default_value='false', description='gz server only, no gz GUI'),
        gz_sim,
        bridge,
        spawn_robot_after_bridge,
        robot_state_publisher,
        static_transform_publisher,
        fix_p_matrix_node,
        rectify_node,
        apriltag_node,
        odom_covariance_injector,
        carpet_localization,
        carpet_driver,
        joy_node,
        teleop_twist_joy_node,
        twist_mux_node,
        rviz
    ])