from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='oakd_node',
            executable='oakd_node',
            name='oakd_node',
            output='screen'
        )
    ])
