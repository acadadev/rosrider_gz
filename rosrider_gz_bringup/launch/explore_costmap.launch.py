import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    ld = LaunchDescription()

    pkg_rosrider_gz_bringup = get_package_share_directory('rosrider_gz_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')

    declare_use_sim_time_argument = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_namespace_argument = DeclareLaunchArgument('namespace', default_value='')

    config_file = PathJoinSubstitution([pkg_rosrider_gz_bringup, 'config', 'explore_params_costmap.yaml'])

    node = Node(
        package='explore_lite',
        name='explore_node',
        namespace=namespace,
        executable='explore',
        parameters=[config_file, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    ld.add_action(declare_use_sim_time_argument)
    ld.add_action(declare_namespace_argument)
    ld.add_action(node)

    return ld