from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Path to the config file
    config_file = PathJoinSubstitution([
        FindPackageShare('safety'),
        'config',
        'config.yaml'
    ])
    
    return LaunchDescription([
        # Safety and motion control node
        Node(
            package='safety',
            executable='k_safety_and_motion_control_only_lidar.py',
            name='safety_directly',
            output='screen',
            parameters=[config_file]
        ),
        
        # Commented out nodes from original launch file:
        # - x_scout launch include
        # - remote_control_node
        # - peripheral launch include
        # - rc_fake_joystick node
        # - alternative safety_and_motion_control.py node
    ]) 