from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ros2_imu_bno08x_pkg',
            executable='ros2_imu_bno08x_node',
            name='imu_bno08x',
            output='screen',
            parameters=[{'port': '/dev/ttyIMU'}],
        ),
    ])
