#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    """
    Launch file for cargobot_description package
    Converts from ROS1 XML launch file to ROS2 Python launch file
    """
    
    # Get the package directory
    pkg_share = get_package_share_directory('cargobot_description')
    
    # Declare launch arguments (same as ROS1)
    model_arg = DeclareLaunchArgument(
        'model',
        default_value=os.path.join(pkg_share, 'urdf', 'robot_description.urdf'),
        description='Path to URDF file'
    )
    
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Enable GUI'
    )
    
    # Read URDF file content
    urdf_file = os.path.join(pkg_share, 'urdf', 'robot_description.urdf')
    with open(urdf_file, 'r') as file:
        robot_description_content = file.read()
    
    # Robot state publisher node (same as ROS1)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='log',
        parameters=[{'robot_description': robot_description_content}]
    )
    
    # Joint state publisher node (optional - commented out if package not available)
    # joint_state_publisher_node = Node(
    #     package='joint_state_publisher',
    #     executable='joint_state_publisher',
    #     name='joint_state_publisher',
    #     output='screen',
    #     parameters=[{'use_gui': LaunchConfiguration('gui')}]
    # )
    
    # Create launch description (without joint_state_publisher for now)
    return LaunchDescription([
        model_arg,
        gui_arg,
        robot_state_publisher_node,
        # joint_state_publisher_node  # Commented out until package is installed
    ])

# #!/usr/bin/env python3

# from launch import LaunchDescription
# from launch_ros.actions import Node
# from launch.actions import DeclareLaunchArgument
# from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
# from launch_ros.substitutions import FindPackageShare

# def generate_launch_description():
#     """
#     Launch file for cargobot_description package
#     Converts from ROS1 XML launch file to ROS2 Python launch file
#     """
    
#     # Declare launch arguments (same as ROS1)
#     model_arg = DeclareLaunchArgument(
#         'model',
#         default_value=PathJoinSubstitution([
#             FindPackageShare('cargobot_description'),
#             'urdf',
#             'robot_description.urdf'
#         ]),
#         description='Path to URDF file'
#     )
    
#     gui_arg = DeclareLaunchArgument(
#         'gui',
#         default_value='true',
#         description='Enable GUI'
#     )
    
#     # Robot state publisher node (same as ROS1)
#     robot_state_publisher_node = Node(
#         package='robot_state_publisher',
#         executable='robot_state_publisher',
#         name='robot_state_publisher',
#         output='screen',
#         parameters=[{'robot_description': LaunchConfiguration('model')}]
#     )
    
#     # Joint state publisher node (same as ROS1)
#     joint_state_publisher_node = Node(
#         package='joint_state_publisher',
#         executable='joint_state_publisher',
#         name='joint_state_publisher',
#         output='screen',
#         parameters=[{'use_gui': LaunchConfiguration('gui')}]
#     )
    
#     # Create launch description
#     return LaunchDescription([
#         model_arg,
#         gui_arg,
#         robot_state_publisher_node,
#         joint_state_publisher_node
#     ])
