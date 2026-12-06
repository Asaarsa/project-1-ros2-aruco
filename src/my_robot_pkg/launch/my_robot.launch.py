from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    publisher = Node(
        package='my_robot_pkg',
        executable='publisher_node',
        name='publisher_node',
        output='screen'
    )

    subscriber = Node(
        package='my_robot_pkg',
        executable='subscriber_node',
        name='subscriber_node',
        output='screen'
    )

    service = Node(
        package='my_robot_pkg',
        executable='service_node',
        name='service_node',
        output='screen'
    )

    return LaunchDescription([
        publisher,
        subscriber,
        service,
    ])
