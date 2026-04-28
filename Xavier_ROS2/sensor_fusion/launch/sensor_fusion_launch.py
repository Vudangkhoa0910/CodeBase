#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    """
    Launch file for sensor_fusion_ros2 package
    Converts from ROS1 XML launch file to ROS2 Python launch file
    """
    
    # Declare launch arguments (optional, for future flexibility)
    # node_name_arg = DeclareLaunchArgument(
    #     'node_name',
    #     default_value='sensor_fusion',
    #     description='Name of the sensor fusion node'
    # )
    
    # Static transform publisher (commented out like in ROS1)
    # static_transform_publisher = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='link1_broadcaster',
    #     arguments=['0', '0', '0', '0', '0', '0', '1', 'odom', 'base_footprint'],
    #     output='screen'
    # )
    
    # Sensor fusion node (C++ version)
    sensor_fusion_node = Node(
        package='sensor_fusion',          
        executable='sensor_fusion_node',  
        name='sensor_fusion',                   # ← Giữ nguyên name
        respawn=True,                           # ← Thay thế respawn="true"
        output='screen',                        # ← Thay thế output="screen"
        # parameters=[],                        # ← Có thể thêm parameters sau này
    )
    
    # Sensor fusion node (Python version) - uncomment to use Python node instead
    # sensor_fusion_python_node = Node(
    #     package='sensor_fusion_ros2',
    #     executable='sensor_fusion_4',          # ← Python node executable
    #     name='sensor_fusion_python',
    #     respawn=True,
    #     output='screen',
    # )
    
    # Create launch description
    return LaunchDescription([
        # node_name_arg,                        # ← Uncomment if using launch arguments
        # static_transform_publisher,           # ← Uncomment if need static transform
        sensor_fusion_node,                     # ← C++ node
        # sensor_fusion_python_node,            # ← Uncomment to use Python node
    ])