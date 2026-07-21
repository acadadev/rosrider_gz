import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():

    pkg_bringup = get_package_share_directory('rosrider_gz_bringup')
    pkg_cartographer = get_package_share_directory('rosrider_cartographer')
    pkg_nav = get_package_share_directory('rosrider_nav')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    willow_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'world_willow_ekf.launch.py')
        ),
        launch_arguments={'launch_rviz': 'false'}.items()
    )

    cartosim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_cartographer, 'launch', 'cartographer.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'launch_rviz': 'false'
        }.items()
    )

    nav2sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav, 'launch', 'rosrider_nav_gazebo.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'rviz_launch.py')
        ),
        launch_arguments={
            'rviz_config': os.path.join(pkg_nav2_bringup, 'rviz', 'nav2_default_view.rviz')
        }.items()
    )

    delayed_cartosim = TimerAction(period=3.0, actions=[cartosim_launch])
    delayed_nav2sim = TimerAction(period=5.0, actions=[nav2sim_launch])
    delayed_rviz = TimerAction(period=6.5, actions=[rviz_launch])

    return LaunchDescription([
        willow_ekf_launch,
        delayed_cartosim,
        delayed_nav2sim,
        delayed_rviz
    ])