import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_my_robot = get_package_share_directory('my_robot_pkg')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    map_file = os.path.expanduser('~/ros2_ws/my_map.yaml')
    nav2_params = os.path.join(pkg_my_robot, 'config', 'nav2_params.yaml')

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'true',
            'params_file': nav2_params,
        }.items()
    )

    return LaunchDescription([
        nav2_bringup,
    ])
