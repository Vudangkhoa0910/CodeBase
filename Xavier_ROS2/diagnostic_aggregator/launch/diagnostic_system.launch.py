from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import SetEnvironmentVariable


def generate_launch_description():
    """Launch diagnostic aggregator and safety manager together"""
    
    return LaunchDescription([
        # Set ROS_DOMAIN_ID to match main system
        SetEnvironmentVariable('ROS_DOMAIN_ID', '42'),
        
        # Diagnostic Aggregator (C++)
        Node(
            package='diagnostic_aggregator',
            executable='diagnostic_aggregator_node',
            name='diagnostic_aggregator',
            output='screen',
            parameters=[{
                'publish_rate': 10.0  # Hz
            }]
        ),
        
        # Safety Manager (Python)
        Node(
            package='safety_manager',
            executable='safety_manager_node.py',
            name='safety_manager',
            output='screen'
        )
    ])
