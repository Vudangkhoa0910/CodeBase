from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # NOTE: Do NOT override FASTRTPS_DEFAULT_PROFILES_FILE here!
        # The container-level env var sets SHM-only transport for all nodes.
        # Clearing it here would disable SHM for ALL nodes launched after x_scout.
        Node(
            package='x_scout',
            executable='x_scout_node',
            name='x_scout',
            parameters=[{
                'port': '/dev/ttySCOUT',
                'baudrate': 115200
            }],
            output='log',
            respawn=True
        )
    ])
