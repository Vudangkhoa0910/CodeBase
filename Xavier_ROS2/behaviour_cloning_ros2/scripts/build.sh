#!/bin/bash
# Build script for behaviour_cloning_ros2 on Jetson
# Run this script in your ROS2 workspace

set -e

# Source ROS2
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
    ROS_DISTRO="humble"
elif [ -f /opt/ros/foxy/setup.bash ]; then
    source /opt/ros/foxy/setup.bash
    ROS_DISTRO="foxy"
else
    echo "ERROR: ROS2 installation not found"
    exit 1
fi

echo "Using ROS2 ${ROS_DISTRO}"

# Check workspace
if [ ! -f "src/behaviour_cloning_ros2/package.xml" ]; then
    echo "ERROR: Please run this script from your ROS2 workspace root"
    echo "Expected structure: workspace/src/behaviour_cloning_ros2/"
    exit 1
fi

# Install dependencies
echo "Installing ROS2 dependencies..."
rosdep update
rosdep install --from-paths src --ignore-src -r -y || true

# Build packages
echo "Building cargobot_msgs_ros2..."
colcon build --packages-select cargobot_msgs_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "Building behaviour_cloning_ros2..."
colcon build --packages-select behaviour_cloning_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release

# Source workspace
source install/setup.bash

echo ""
echo "=========================================="
echo "Build completed successfully!"
echo "=========================================="
echo ""
echo "Add to your .bashrc:"
echo "  source $(pwd)/install/setup.bash"
echo ""
echo "To run:"
echo "  ros2 launch behaviour_cloning_ros2 ai_model_multi_bgr.launch.py"
echo ""
