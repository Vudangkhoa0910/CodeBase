#!/bin/bash
# Run Docker container for ROS2 Humble with NVIDIA GPU support
# Usage: ./run_docker.sh [command]

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

IMAGE_NAME="bulldog01/behaviour_cloning_ros2:humble"
CONTAINER_NAME="behaviour_cloning_ros2"

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${GREEN}=========================================="
echo "ROS2 Behaviour Cloning Docker Runner"
echo -e "==========================================${NC}"

# Check if image exists
if ! docker image inspect $IMAGE_NAME &> /dev/null; then
    echo -e "${YELLOW}Image not found. Building...${NC}"
    ./build_docker.sh
fi

# Check if container is already running
if docker ps -q -f name=$CONTAINER_NAME | grep -q .; then
    echo -e "${YELLOW}Container already running. Attaching...${NC}"
    docker exec -it $CONTAINER_NAME bash
    exit 0
fi

# Remove old container if exists
if docker ps -aq -f name=$CONTAINER_NAME | grep -q .; then
    echo "Removing old container..."
    docker rm $CONTAINER_NAME
fi

# Allow X server connections
xhost +local:docker 2>/dev/null || true

# Check NVIDIA GPU
GPU_FLAG=""
if command -v nvidia-smi &> /dev/null; then
    echo -e "${GREEN}NVIDIA GPU detected${NC}"
    GPU_FLAG="--gpus all"
else
    echo -e "${YELLOW}Warning: NVIDIA GPU not detected, running without GPU${NC}"
fi

# Source paths - adjust these as needed
SRC_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
MSGS_DIR="$(cd "$SCRIPT_DIR/../../cargobot_msgs_ros2" && pwd)"
MODELS_DIR="$(cd "$SCRIPT_DIR/../../behaviour_cloning/models" 2>/dev/null && pwd)" || MODELS_DIR=""

echo ""
echo "Mounting directories:"
echo "  Source: $SRC_DIR"
echo "  Messages: $MSGS_DIR"
if [ -n "$MODELS_DIR" ] && [ -d "$MODELS_DIR" ]; then
    echo "  Models: $MODELS_DIR"
fi
echo ""

# Create data directories if not exists
mkdir -p "$SCRIPT_DIR/data"
mkdir -p "$SCRIPT_DIR/tensorrt_cache"

# Build volume arguments
VOLUME_ARGS="-v /tmp/.X11-unix:/tmp/.X11-unix:rw"
VOLUME_ARGS="$VOLUME_ARGS -v $HOME/.Xauthority:/root/.Xauthority:rw"
VOLUME_ARGS="$VOLUME_ARGS -v $SRC_DIR:/ros2_ws/src/behaviour_cloning_ros2:rw"
VOLUME_ARGS="$VOLUME_ARGS -v $MSGS_DIR:/ros2_ws/src/cargobot_msgs_ros2:rw"
VOLUME_ARGS="$VOLUME_ARGS -v $SCRIPT_DIR/data:/ros2_ws/data:rw"
VOLUME_ARGS="$VOLUME_ARGS -v $SCRIPT_DIR/tensorrt_cache:/root/.cache/tensorrt:rw"

if [ -n "$MODELS_DIR" ] && [ -d "$MODELS_DIR" ]; then
    VOLUME_ARGS="$VOLUME_ARGS -v $MODELS_DIR:/ros2_ws/src/behaviour_cloning_ros2/models:ro"
fi

# Run container
echo -e "${GREEN}Starting container...${NC}"
docker run -it --rm \
    --name $CONTAINER_NAME \
    $GPU_FLAG \
    --network host \
    --ipc host \
    --privileged \
    -e DISPLAY=$DISPLAY \
    -e NVIDIA_VISIBLE_DEVICES=all \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e QT_X11_NO_MITSHM=1 \
    -e ROS_DOMAIN_ID=0 \
    $VOLUME_ARGS \
    $IMAGE_NAME \
    ${@:-bash}

# Revoke X server permissions
xhost -local:docker 2>/dev/null || true
