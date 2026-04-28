#!/bin/bash
# Build Docker image for ROS2 Humble with NVIDIA GPU support
# Usage: ./build_docker.sh [--no-cache]

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

IMAGE_NAME="bulldog01/behaviour_cloning_ros2:humble"

echo "=========================================="
echo "Building Docker image: $IMAGE_NAME"
echo "=========================================="

# Check if nvidia-docker is available
if ! command -v nvidia-smi &> /dev/null; then
    echo "Warning: nvidia-smi not found. Make sure NVIDIA driver is installed."
fi

# Parse arguments
NO_CACHE=""
if [ "$1" == "--no-cache" ]; then
    NO_CACHE="--no-cache"
    echo "Building without cache..."
fi

# Build the image
docker build $NO_CACHE -t $IMAGE_NAME -f Dockerfile .

echo ""
echo "=========================================="
echo "Build completed successfully!"
echo "Image: $IMAGE_NAME"
echo "=========================================="
echo ""
echo "To run the container, use:"
echo "  ./run_docker.sh"
echo ""
echo "Or with docker-compose:"
echo "  docker-compose up -d ros2-behaviour-cloning"
