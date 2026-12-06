import json
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    paket = os.path.expanduser('~/Downloads/ros2_ws/src/my_robot_pkg')
    with open(os.path.join(paket, 'config', 'rute_lintasan.json')) as f:
        start = json.load(f)['start']

    # frame "odom" dimulai dari posisi dan arah start robot di lapangan
    tf_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', str(start['x']), '--y', str(start['y']), '--z', '0',
                   '--yaw', str(start['yaw']), '--pitch', '0', '--roll', '0',
                   '--frame-id', 'map', '--child-frame-id', 'odom'],
        output='screen'
    )

    penanda = ExecuteProcess(
        cmd=['python3', os.path.join(paket, 'my_robot_pkg', 'arena_rviz.py'),
             '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(paket, 'rviz', 'lomba.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([tf_map_odom, penanda, rviz])
