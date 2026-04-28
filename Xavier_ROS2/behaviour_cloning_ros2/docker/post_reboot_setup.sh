#!/bin/bash
# Script chạy sau khi reboot máy
# Kiểm tra GPU và build Docker image cho ROS2 Humble

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=============================================="
echo "Post-Reboot Setup cho ROS2 Humble Docker"
echo "=============================================="

# 1. Kiểm tra NVIDIA driver
echo ""
echo "[Step 1] Kiểm tra NVIDIA Driver..."
if nvidia-smi; then
    echo "✅ NVIDIA Driver đã hoạt động!"
else
    echo "❌ NVIDIA Driver chưa hoạt động. Vui lòng kiểm tra lại."
    exit 1
fi

# 2. Kiểm tra Docker
echo ""
echo "[Step 2] Kiểm tra Docker..."
if docker --version; then
    echo "✅ Docker đã cài đặt!"
else
    echo "❌ Docker chưa cài đặt."
    exit 1
fi

# 3. Test NVIDIA trong Docker
echo ""
echo "[Step 3] Test NVIDIA GPU trong Docker..."
if docker run --rm --gpus all nvidia/cuda:11.8.0-base-ubuntu22.04 nvidia-smi; then
    echo "✅ Docker có thể truy cập GPU!"
else
    echo "❌ Docker không thể truy cập GPU. Kiểm tra nvidia-container-toolkit."
    exit 1
fi

# 4. Build Docker image
echo ""
echo "[Step 4] Build Docker image cho ROS2 Humble..."
cd "$SCRIPT_DIR"
./build_docker.sh

echo ""
echo "=============================================="
echo "✅ Setup hoàn tất!"
echo "=============================================="
echo ""
echo "Để chạy container, sử dụng:"
echo "  cd $SCRIPT_DIR"
echo "  ./run_docker.sh"
echo ""
echo "Trong container, build và test packages:"
echo "  ./build_and_test.sh"
echo ""
