from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    """
    Peripheral launch for Bulldog01 - using SENSOR_HUB
    This includes:
    - LD19 LiDAR (sonar) through SENSOR_HUB @ 1Mbps
    
    Note: Bulldog01 uses SENSOR_HUB for LiDAR and sonar (not separate ports)
    LiDAR DOWN is DISABLED - no /dev/ttyLIDAR_DOWN device on this robot
    """
    return LaunchDescription([
        # Include ld19_sensor_hub_bulldog01 launch file for LiDAR UP and SONAR
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('ldlidar_stl_ros2'),
                    'launch',
                    'ld19_sensor_hub_bulldog01.launch.py'
                ])
            ])
        ),
        
        # NOTE: LiDAR DOWN is DISABLED - /dev/ttyLIDAR_DOWN not present on Bulldog01
        # Uncomment below if LiDAR DOWN device is connected and symlink created
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([
        #         PathJoinSubstitution([
        #             FindPackageShare('ldlidar_stl_ros2'),
        #             'launch',
        #             'ld19_down_bulldog01.launch.py'
        #         ])
        #     ])
        # ),
    ]) 