from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='imu_tl720d',
            executable='imu_node',
            name='imu_node',
            output='log',
        )
    ])