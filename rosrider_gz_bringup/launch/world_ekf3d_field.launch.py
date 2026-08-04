import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler, AppendEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node

def generate_launch_description():

    ROBOT_MODEL = os.environ['ROBOT_MODEL']

    pkg_maize_models = os.path.join(get_package_share_directory('virtual_maize_field'), 'models')
    env_maize_models = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', pkg_maize_models)

    pkg_rosrider_gz_bringup = get_package_share_directory('rosrider_gz_bringup')
    pkg_rosrider_gz_gazebo = get_package_share_directory('rosrider_gz_gazebo')
    pkg_rosrider_description = get_package_share_directory('rosrider_description')
    pkg_rosrider_node = get_package_share_directory('rosrider_node')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_ukf = LaunchConfiguration('use_ukf')

    twist_mux_config = os.path.join(pkg_rosrider_gz_bringup, 'config', 'twist_mux.yaml')
    custom_joy_config = os.path.join(pkg_rosrider_node, 'param', 'f710.config.yaml')

    urdf_file = os.path.join(pkg_rosrider_description, 'urdf', f'{ROBOT_MODEL}.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    robot_sdf_path = os.path.join(pkg_rosrider_gz_gazebo, 'worlds', f'robot_{ROBOT_MODEL}.sdf')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': f'-r {os.path.join(pkg_rosrider_gz_gazebo, "worlds", "world_ekf3d_maize.sdf")}'
            }.items(),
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
       name='rviz2_world_ekf3d_rocky',
       arguments=['-d', os.path.join(pkg_rosrider_gz_bringup, 'rviz', 'simulation3d.rviz')],
       parameters=[{'use_sim_time': True}],
       condition=IfCondition(LaunchConfiguration('launch_rviz'))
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

    ukf_node_local = Node(
        package='robot_localization',
        executable='ukf_node',
        name='ukf_local_node',
        output='screen',
        parameters=[
            os.path.join(pkg_rosrider_gz_bringup, 'config', 'ukf_gazebo3d_odom_imu.yaml'),
            {'use_sim_time': True}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        condition=IfCondition(use_ukf)
    )

    ekf_node_local = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_node',
        output='screen',
        parameters=[
            os.path.join(pkg_rosrider_gz_bringup, 'config', 'ekf_gazebo3d_odom_imu.yaml'),
            {'use_sim_time': True}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        condition=UnlessCondition(use_ukf)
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

    spawn_robot_cmd = ExecuteProcess(
        cmd=[
            'gz', 'service', '-s', '/world/default/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '30000',
            '--req', f'sdf_filename: "{robot_sdf_path}", name: "{ROBOT_MODEL}", pose: {{position: {{x: 0, y: 0, z: 0.4}}, orientation: {{x: 0, y: 0, z: 0, w: 1}}}}'
        ],
        output='screen'
    )

    spawn_robot_after_bridge = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=bridge,
            on_start=[spawn_robot_cmd],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('use_ukf', default_value='false'),
        env_maize_models,
        gz_sim,
        bridge,
        spawn_robot_after_bridge,
        odom_covariance_injector,
        imu_covariance_injector,
        ukf_node_local,
        ekf_node_local,
        robot_state_publisher,
        joy_node,
        teleop_twist_joy_node,
        twist_mux_node,
        rviz
    ])