'''
Copyright (c) 2026 Acada Robotics and Can Altineller

Several robots on the carpet loop, each in its own namespace.

  ros2 launch rosrider_gz_bringup world_april_fleet.launch.py

The robots are in ROBOTS below: ottobot and swanbot, both the duckiebot chassis under
their own names (duckiebot itself stays the single robot, without a namespace). Each one is
spawned from rosrider_gz_gazebo/worlds/robot_<name>.sdf (its model models/<name>; rviz
draws rosrider_description/urdf/<name>.urdf), parked
on its dock spot nose north. One bridge serves them all: bridge/fleet_gz_loop_bridge.yaml.
To add a robot: its model and robot file, its urdf, its entries in the bridge yaml, a line in ROBOTS
and a group in rviz/carpet_fleet.rviz.

Per robot, under /<name>/: robot_state_publisher, fix_p_matrix, rectify, apriltag,
carpet_localization and carpet_driver, which drives /<name>/cmd_vel directly (no
twist_mux, no joystick). The drivers keep to the junction rule among themselves (one
robot in the junction at a time, see carpet_driver.py): each gets the others as peers. Commands on /<name>/card/command, state on /<name>/program/state.
Shared: /clock, /tf and the carpet frame map. Every robot's frames carry its name
(ottobot/odom, ottobot/base_footprint, ..., swanbot/odom, ...): its robot file sets the
gazebo ones, robot_state_publisher the rest.
'''

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

# name, dock spot, reverse (False: inner lane clockwise, True: outer lane counter-clockwise)
ROBOTS = [
    ('ottobot', 1, False),
    ('swanbot', 2, True),
]


def ros_params(path):
    '''A ros__parameters yaml as a dict: it is keyed by node name, which would not match a
    node in a namespace.'''
    with open(path) as f:
        return next(iter(yaml.safe_load(f).values()))['ros__parameters']


def generate_launch_description():

    bringup = get_package_share_directory('rosrider_gz_bringup')
    gazebo = get_package_share_directory('rosrider_gz_gazebo')
    rosrider_image = get_package_share_directory('rosrider_image')

    urdf_dir = os.path.join(get_package_share_directory('rosrider_description'), 'urdf')
    track = os.path.join(rosrider_image, 'floor', 'floor_21x11_track.yaml')
    with open(track) as f:
        spots = {sp['n']: sp['centre'] for sp in yaml.safe_load(f)['parking_spots']}
    apriltag_params = ros_params(os.path.join(rosrider_image, 'param', 'apriltag.yaml'))
    sim = {'use_sim_time': True}

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [PythonExpression(["'-s ' if '", LaunchConfiguration('headless'), "' == 'true' else ''"]),
                        f'-r {os.path.join(gazebo, "worlds", "world_april_loop.sdf")}']
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='fleet_bridge',
        parameters=[sim, {'config_file': os.path.join(bringup, 'bridge', 'fleet_gz_loop_bridge.yaml')}],
        output='screen')

    entities = [
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false', description='gz server only, no gz GUI'),
        gz_sim,
        bridge,
    ]
    spawns = []

    for name, spot, reverse in ROBOTS:
        with open(os.path.join(urdf_dir, f'{name}.urdf')) as f:
            robot_description = f.read()                 # the duckiebot chassis, its own colours
        prefix = f'{name}/'
        x, y = spots[spot]
        spawns.append(ExecuteProcess(
            cmd=['gz', 'service', '-s', '/world/default/create',
                 '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '5000',
                 '--req', f'sdf_filename: "{os.path.join(gazebo, "worlds", f"robot_{name}.sdf")}", '
                          f'name: "{name}", pose: {{position: {{x: {x}, y: {y}, z: 0.0}}, '
                          'orientation: {z: 0.7071068, w: 0.7071068}}'],
            output='screen'))

        def node(package, executable, node_name, params=(), remaps=(), arguments=()):
            return Node(package=package, executable=executable, name=node_name, namespace=name,
                        parameters=[sim, *params], remappings=list(remaps),
                        arguments=list(arguments), output='screen')

        entities += [
            node('robot_state_publisher', 'robot_state_publisher', 'robot_state_publisher',
                 [{'robot_description': robot_description, 'frame_prefix': prefix,
                   'publish_frequency': 30.0}]),
            # gazebo names the camera frame after the model
            node('tf2_ros', 'static_transform_publisher', 'camera_frame_publisher',
                 arguments=['0', '0', '0', '0', '0', '0', f'{prefix}camera_optical_frame',
                            f'{name}/camera_optical_frame/robot_camera']),
            node('rosrider_gz_bringup', 'fix_p_matrix.py', 'fix_p_matrix',
                 remaps=[('/camera/camera_info_gz', 'camera/camera_info_gz'),
                         ('/camera/camera_info', 'camera/camera_info'),
                         ('/camera_info', 'camera_info')]),
            node('image_proc', 'rectify_node', 'rectify_node',
                 remaps=[('image', 'camera/image_raw'), ('camera_info', 'camera/camera_info'),
                         ('image_rect', 'image_rect')]),
            # its tag frames would clash between the robots on the shared /tf
            node('apriltag_ros', 'apriltag_node', 'apriltag', [apriltag_params],
                 remaps=[('image_rect', 'image_rect'), ('camera_info', 'camera_info'),
                         ('/tf', 'apriltag/tf')]),
            # gazebo's odometry covariance is wrong: odom_gz -> odom with ours
            node('rosrider_gz_bringup', 'odom_covariance_injector.py', 'odom_covariance_injector'),
            node('rosrider_gz_bringup', 'carpet_localization.py', 'carpet_localization',
                 [{'base_frame': f'{prefix}base_footprint'}]),
            node('rosrider_gz_bringup', 'carpet_driver.py', 'carpet_driver',
                 [{'track_file': track, 'start_spot': spot, 'cmd_topic': 'cmd_vel',
                   'reverse': reverse,
                   'peers': ','.join(n for n, _, _ in ROBOTS if n != name),
                   'calibrate_history': f'~/.ros/calibrate_{{kind}}_{name}.yaml'}]),
        ]

    entities += [
        RegisterEventHandler(OnProcessStart(target_action=bridge, on_start=spawns)),
        Node(package='rviz2', executable='rviz2', name='rviz2_carpet_fleet',
             arguments=['-d', os.path.join(bringup, 'rviz', 'carpet_fleet.rviz')],
             parameters=[sim], condition=IfCondition(LaunchConfiguration('launch_rviz'))),
    ]
    return LaunchDescription(entities)
