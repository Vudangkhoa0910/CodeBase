from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    
    # Include LiDAR launch files
    ld19_left_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ldlidar_stl_ros2'),
                'launch',
                'ld19_left.launch.py'
            ])
        ])
    )
    
    ld19_up_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ldlidar_stl_ros2'),
                'launch',
                'ld19_up.launch.py'
            ])
        ])
    )
    
    # Safety node
    safety_node = Node(
        package='safety',
        executable='k_safety_and_motion_control_only_lidar.py',
        name='safety_directly',
        output='screen',
        parameters=[config_file]
    )
    
    return LaunchDescription([
        ld19_left_launch,
        ld19_up_launch,
        safety_node,
    ])
