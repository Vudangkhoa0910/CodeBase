from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='collect_map_gps',
            executable='write_node',
            name='scan_map',
            output='screen',
        )
    ])

