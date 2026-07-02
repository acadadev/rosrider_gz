import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    ld = LaunchDescription()

    pkg_rosrider_gz_bringup = get_package_share_directory('rosrider_gz_bringup')

    explore_config_file_arg = DeclareLaunchArgument('config_file', default_value='explore_params.yaml')

    explore_config_name = LaunchConfiguration('config_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')

    declare_use_sim_time_argument = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_namespace_argument = DeclareLaunchArgument('namespace', default_value='')

    resolved_config_path = PathJoinSubstitution([
        pkg_rosrider_gz_bringup,
        'config',
        explore_config_name
    ])

    node = Node(
        package='explore_lite',
        name='explore_node',
        namespace=namespace,
        executable='explore',
        parameters=[resolved_config_path, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    ld.add_action(explore_config_file_arg)
    ld.add_action(declare_use_sim_time_argument)
    ld.add_action(declare_namespace_argument)
    ld.add_action(node)

    return ld