import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')

    urdf_path = os.path.join(pkg, 'urdf', 'simple_arm.urdf.xacro')
    srdf_path = os.path.join(pkg, 'srdf', 'simple_arm.srdf')
    kinematics_path = os.path.join(pkg, 'config', 'kinematics.yaml')
    ompl_path = os.path.join(pkg, 'config', 'ompl_planning.yaml')
    controllers_path = os.path.join(pkg, 'config', 'moveit_controllers.yaml')
    joint_limits_path = os.path.join(pkg, 'config', 'joint_limits.yaml')

    robot_description = {'robot_description': open(urdf_path).read()}
    robot_description_semantic = {
        'robot_description_semantic': open(srdf_path).read()
    }

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_path,
            ompl_path,
            controllers_path,
            joint_limits_path,
            {'use_sim_time': True},
            {'publish_robot_description_semantic': True},
            {'planning_scene_monitor.publish_robot_description': True},
            {'planning_scene_monitor.publish_robot_description_semantic': True},
        ]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
        ]
    )

    return LaunchDescription([
        move_group,
        rviz_node,
    ])
