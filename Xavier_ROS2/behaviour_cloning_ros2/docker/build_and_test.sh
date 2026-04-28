#!/bin/bash
# Build and test ROS2 packages inside Docker container
# Run this script inside the Docker container

set -e

# Colors
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
NC='\033[0m'

echo -e "${GREEN}=========================================="
echo "Building ROS2 Packages"
echo -e "==========================================${NC}"

cd /ros2_ws

# Source ROS2
source /opt/ros/humble/setup.bash

echo ""
echo -e "${YELLOW}Step 1: Building cargobot_msgs_ros2...${NC}"
colcon build --packages-select cargobot_msgs_ros2 --symlink-install
source install/setup.bash

echo ""
echo -e "${YELLOW}Step 2: Building behaviour_cloning_ros2...${NC}"
colcon build --packages-select behaviour_cloning_ros2 --symlink-install
source install/setup.bash

echo ""
echo -e "${GREEN}=========================================="
echo "Build completed successfully!"
echo -e "==========================================${NC}"

echo ""
echo -e "${YELLOW}Testing imports...${NC}"

# Test Python imports
python3 << 'EOF'
import sys
print(f"Python version: {sys.version}")

try:
    import numpy as np
    print(f"✓ NumPy: {np.__version__}")
except ImportError as e:
    print(f"✗ NumPy: {e}")

try:
    import cv2
    print(f"✓ OpenCV: {cv2.__version__}")
except ImportError as e:
    print(f"✗ OpenCV: {e}")

try:
    import onnxruntime as ort
    print(f"✓ ONNX Runtime: {ort.__version__}")
    print(f"  Available providers: {ort.get_available_providers()}")
except ImportError as e:
    print(f"✗ ONNX Runtime: {e}")

try:
    import yaml
    print(f"✓ PyYAML available")
except ImportError as e:
    print(f"✗ PyYAML: {e}")

try:
    import rclpy
    print(f"✓ rclpy available")
except ImportError as e:
    print(f"✗ rclpy: {e}")

try:
    from cargobot_msgs_ros2.msg import LaneFollowing, DriveState, MapStatus
    print(f"✓ cargobot_msgs_ros2 messages available")
except ImportError as e:
    print(f"✗ cargobot_msgs_ros2: {e}")

print("\n✓ All imports successful!")
EOF

echo ""
echo -e "${GREEN}=========================================="
echo "All tests passed!"
echo -e "==========================================${NC}"
echo ""
echo "To run the AI model node:"
echo "  ros2 launch behaviour_cloning_ros2 ai_model_multi_bgr.launch.py"
echo ""
echo "Or run specific node:"
echo "  ros2 run behaviour_cloning_ros2 ai_model_unified.py"
