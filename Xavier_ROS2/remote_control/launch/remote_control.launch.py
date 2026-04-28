from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='remote_control',
            executable='remote_control_node_scout',
            name='remote_control_node',
            output='screen')
    ])