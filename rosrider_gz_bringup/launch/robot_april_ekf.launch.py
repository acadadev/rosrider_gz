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

    pkg_rosrider_gz_bringup = get_package_share_directory('rosrider_gz_bringup')

    use_ukf = LaunchConfiguration('use_ukf', default='false')
    launch_rviz = LaunchConfiguration('launch_rviz')

    ekf_local_config_path = [os.path.join(pkg_rosrider_gz_bringup, 'config'), '/', f'ekf_gazebo_odom_optical.yaml']
    ukf_local_config_path = [os.path.join(pkg_rosrider_gz_bringup, 'config'), '/', f'ukf_gazebo_odom_optical.yaml']

    # TODO: create ekf_odom_optical.yaml and ekf_odom_optical.yaml

    ekf_node_local = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_node',
        output='screen',
        parameters=[
            ekf_local_config_path,
            {'use_sim_time': False}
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
            {'use_sim_time': False}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        condition=IfCondition(use_ukf)
    )

    apriltag_localization = Node(
        package='rosrider_gz_bringup',
        executable='apriltag_localization.py',
        name='apriltag_localization',
        parameters=[
            {'map_frame': 'odom'},
            {'use_sim_time': False},
        ],
        output='screen'
    )

    apriltag_navigation = Node(
        package='rosrider_gz_bringup',
        executable='apriltag_navigation.py',
        name='apriltag_navigation',
        parameters=[
            {'odom_topic': '/odometry/filtered_local'},
            {'cmd_topic': '/cmd_stack'},
            {'use_sim_time': False}
        ],
        output='screen'
    )

    # TODO: work duckiebot work with cmd_stack

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_rosrider_gz_bringup, 'rviz', 'april_localization_ekf_odom.rviz'),
                   '--fullscreen'],
        condition=IfCondition(launch_rviz)
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('use_ukf', default_value='false'),
        ekf_node_local,
        ukf_node_local,
        apriltag_localization,
        apriltag_navigation,
        rviz
    ])