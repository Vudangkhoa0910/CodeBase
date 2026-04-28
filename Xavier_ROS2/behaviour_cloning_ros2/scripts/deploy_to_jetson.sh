#!/bin/bash
# Script để deploy behaviour_cloning_ros2 lên NVIDIA Jetson Xavier
# Sử dụng: ./deploy_to_jetson.sh <jetson_ip> <jetson_user>

set -e

# Cấu hình mặc định
JETSON_IP="${1:-192.168.1.100}"
JETSON_USER="${2:-bulldog01}"
ROS2_WS="/home/${JETSON_USER}/ros2_ws"
LOCAL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=========================================="
echo "Deploying Behaviour Cloning ROS2 to Jetson"
echo "=========================================="
echo "Jetson IP: ${JETSON_IP}"
echo "Jetson User: ${JETSON_USER}"
echo "ROS2 Workspace: ${ROS2_WS}"
echo ""

# Kiểm tra kết nối SSH
echo "Checking SSH connection..."
ssh -o ConnectTimeout=5 ${JETSON_USER}@${JETSON_IP} "echo 'SSH connection OK'" || {
    echo "ERROR: Cannot connect to Jetson at ${JETSON_IP}"
    exit 1
}

# Tạo thư mục workspace trên Jetson
echo "Creating ROS2 workspace on Jetson..."
ssh ${JETSON_USER}@${JETSON_IP} "mkdir -p ${ROS2_WS}/src"

# Sync cargobot_msgs_ros2
echo "Syncing cargobot_msgs_ros2..."
rsync -avz --progress \
    --exclude='build/' \
    --exclude='install/' \
    --exclude='log/' \
    --exclude='__pycache__/' \
    --exclude='*.pyc' \
    "${LOCAL_DIR}/../cargobot_msgs_ros2/" \
    "${JETSON_USER}@${JETSON_IP}:${ROS2_WS}/src/cargobot_msgs_ros2/"

# Sync behaviour_cloning_ros2
echo "Syncing behaviour_cloning_ros2..."
rsync -avz --progress \
    --exclude='build/' \
    --exclude='install/' \
    --exclude='log/' \
    --exclude='__pycache__/' \
    --exclude='*.pyc' \
    --exclude='*.engine' \
    --exclude='*.profile' \
    "${LOCAL_DIR}/" \
    "${JETSON_USER}@${JETSON_IP}:${ROS2_WS}/src/behaviour_cloning_ros2/"

# Sync models (nếu có)
if [ -d "${LOCAL_DIR}/models" ]; then
    echo "Syncing models..."
    rsync -avz --progress \
        "${LOCAL_DIR}/models/" \
        "${JETSON_USER}@${JETSON_IP}:${ROS2_WS}/src/behaviour_cloning_ros2/models/"
fi

# Sync map (nếu có)
if [ -d "${LOCAL_DIR}/map" ]; then
    echo "Syncing map files..."
    rsync -avz --progress \
        "${LOCAL_DIR}/map/" \
        "${JETSON_USER}@${JETSON_IP}:${ROS2_WS}/src/behaviour_cloning_ros2/map/"
fi

# Sync high_cmd_latent (nếu có)
if [ -d "${LOCAL_DIR}/high_cmd_latent" ]; then
    echo "Syncing high_cmd_latent files..."
    rsync -avz --progress \
        "${LOCAL_DIR}/high_cmd_latent/" \
        "${JETSON_USER}@${JETSON_IP}:${ROS2_WS}/src/behaviour_cloning_ros2/high_cmd_latent/"
fi

echo ""
echo "=========================================="
echo "Files synced successfully!"
echo "=========================================="
echo ""
echo "Now connect to Jetson and build:"
echo ""
echo "  ssh ${JETSON_USER}@${JETSON_IP}"
echo "  cd ${ROS2_WS}"
echo "  source /opt/ros/humble/setup.bash"
echo "  colcon build --packages-select cargobot_msgs_ros2 behaviour_cloning_ros2"
echo "  source install/setup.bash"
echo ""
echo "To run:"
echo "  ros2 launch behaviour_cloning_ros2 ai_model_multi_bgr.launch.py"
echo ""
