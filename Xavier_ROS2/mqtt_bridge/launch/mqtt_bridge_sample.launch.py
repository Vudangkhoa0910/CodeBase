from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    mqtt_bridge_dir = get_package_share_directory('mqtt_bridge')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'mqtt_host',
            default_value='localhost',
            description='MQTT broker host'
        ),
        DeclareLaunchArgument(
            'mqtt_port',
            default_value='1883',
            description='MQTT broker port'
        ),
        DeclareLaunchArgument(
            'robot_id',
            default_value='robot_01',
            description='Robot ID for MQTT topics'
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value=os.path.join(mqtt_bridge_dir, 'config', 'mqtt_bridge_params.yaml'),
            description='Path to the config file'
        ),
        
        Node(
            package='mqtt_bridge',
            executable='mqtt_bridge_node',
            name='mqtt_bridge',
            output='screen',
            parameters=[{
                'mqtt_host': LaunchConfiguration('mqtt_host'),
                'mqtt_port': LaunchConfiguration('mqtt_port'),
                'robot_id': LaunchConfiguration('robot_id'),
                'mqtt_keepalive': 60,
                'mqtt_username': '',
                'mqtt_password': ''
            }]
        ),
    ])
