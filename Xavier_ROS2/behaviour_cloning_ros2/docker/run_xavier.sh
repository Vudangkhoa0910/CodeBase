#!/bin/bash
# Build and run script for Behaviour Cloning ROS2 on Xavier
# Usage: ./run_xavier.sh [build|run|test|shell]

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEV_DIR="$(dirname "$(dirname "$SCRIPT_DIR")")"

# Docker settings
IMAGE_NAME="behaviour_cloning_ros2:xavier"
CONTAINER_NAME="bc_ros2_xavier"

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

log_info() { echo -e "${GREEN}[INFO]${NC} $1"; }
log_warn() { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

# Common docker run options for Jetson Xavier
# NOTE: Only mount CUDA libraries, not the entire /usr/lib/aarch64-linux-gnu (GLIBC mismatch)
# CRITICAL: Mount tegra libs for proper CUDA driver support on Jetson
DOCKER_OPTS="--rm \
    --runtime nvidia \
    --network host \
    --privileged \
    --ipc=host \
    -v $DEV_DIR:/ros2_ws/src \
    -v /usr/local/cuda-11.4:/usr/local/cuda:ro \
    -v /usr/lib/aarch64-linux-gnu/tegra:/usr/lib/aarch64-linux-gnu/tegra:ro \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -e DISPLAY=$DISPLAY \
    -e QT_X11_NO_MITSHM=1 \
    -e NVIDIA_VISIBLE_DEVICES=all \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e LD_LIBRARY_PATH=/usr/local/cuda/lib64:/usr/local/cuda/targets/aarch64-linux/lib:/usr/lib/aarch64-linux-gnu/tegra \
    -e CUDA_VISIBLE_DEVICES=0 \
    -w /ros2_ws"

build_image() {
    log_info "Building Docker image for Xavier..."
    cd "$SCRIPT_DIR"
    docker build -f Dockerfile.xavier -t "$IMAGE_NAME" .
    log_info "Build completed: $IMAGE_NAME"
}

run_container() {
    log_info "Starting interactive container..."
    docker stop "$CONTAINER_NAME" 2>/dev/null || true
    docker rm "$CONTAINER_NAME" 2>/dev/null || true
    
    docker run -it --name "$CONTAINER_NAME" $DOCKER_OPTS "$IMAGE_NAME" bash
}

build_packages() {
    log_info "Building ROS2 packages inside container..."
    
    docker run -it --name "${CONTAINER_NAME}_build" $DOCKER_OPTS "$IMAGE_NAME" \
        bash -c "
            source /opt/ros/humble/setup.bash && \
            pip3 install 'numpy<2' 2>/dev/null && \
            colcon build --packages-select cargobot_msgs_ros2 behaviour_cloning_ros2 --symlink-install && \
            echo '✅ Build completed successfully!'
        "
}

test_ai() {
    log_info "Testing AI model loading and inference..."
    
    docker run -it --name "${CONTAINER_NAME}_test" $DOCKER_OPTS "$IMAGE_NAME" \
        bash -c "
            source /opt/ros/humble/setup.bash && \
            pip3 install 'numpy<2' 2>/dev/null && \
            colcon build --packages-select cargobot_msgs_ros2 behaviour_cloning_ros2 --symlink-install 2>&1 | tail -5 && \
            source install/setup.bash && \
            python3 << 'PYTEST'
import sys
import numpy as np
import onnxruntime as ort
import time
import os
import subprocess

print('=' * 60)
print('AI Model Test on NVIDIA Jetson Xavier')
print('=' * 60)

# Check CUDA environment
print('\n[0/5] Checking CUDA environment...')
print(f'  CUDA_VISIBLE_DEVICES: {os.environ.get(\"CUDA_VISIBLE_DEVICES\", \"not set\")}')
print(f'  LD_LIBRARY_PATH: {os.environ.get(\"LD_LIBRARY_PATH\", \"not set\")}')

# Check CUDA libs
cuda_libs = ['/usr/local/cuda/lib64/libcublas.so', '/usr/local/cuda/lib64/libcudart.so']
for lib in cuda_libs:
    print(f'  {lib}: {\"EXISTS\" if os.path.exists(lib) else \"MISSING\"}')

# Test CUDA with simple operation
try:
    result = subprocess.run(['nvidia-smi'], capture_output=True, text=True, timeout=5)
    if result.returncode == 0:
        # Extract GPU info
        lines = result.stdout.strip().split('\\n')
        for line in lines:
            if 'Xavier' in line or 'MiB' in line:
                print(f'  GPU: {line.strip()}')
    else:
        print(f'  nvidia-smi failed: {result.stderr}')
except Exception as e:
    print(f'  nvidia-smi error: {e}')

# Test imports
print('\n[1/5] Testing imports...')
try:
    import cv2
    from cargobot_msgs_ros2.msg import LaneFollowing, DriveState, MapStatus
    print(f'  NumPy: {np.__version__}')
    print(f'  OpenCV: {cv2.__version__}')
    print(f'  ONNX Runtime: {ort.__version__}')
    print(f'  cargobot_msgs_ros2: OK')
except Exception as e:
    print(f'  Import Error: {e}')
    sys.exit(1)

# Check providers
print('\n[2/5] Checking ONNX providers...')
providers = ort.get_available_providers()
print(f'  Available: {providers}')
has_cuda = 'CUDAExecutionProvider' in providers
has_trt = 'TensorrtExecutionProvider' in providers
print(f'  CUDA available: {has_cuda}')
print(f'  TensorRT available: {has_trt}')

# Load model
print('\n[3/5] Loading model...')
model_path = '/ros2_ws/src/behaviour_cloning_ros2/models/bulldog_sumtn_adaptive_full_ocp_pnk_v4_v8_256_e77_a100_bgr.onnx'

if not os.path.exists(model_path):
    print(f'  Model not found: {model_path}')
    sys.exit(1)

active_provider = None
try:
    # CUDA options optimized for Jetson Xavier
    cuda_options = {
        'device_id': 0,
        'arena_extend_strategy': 'kSameAsRequested',
        'gpu_mem_limit': 1 * 1024 * 1024 * 1024,  # 1GB - conservative
        'cudnn_conv_algo_search': 'DEFAULT',  # Less aggressive
        'do_copy_in_default_stream': True,
    }
    sess_opts = ort.SessionOptions()
    sess_opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    sess_opts.intra_op_num_threads = 4
    
    print('  Attempting CUDA provider...')
    session = ort.InferenceSession(
        model_path,
        sess_options=sess_opts,
        providers=[('CUDAExecutionProvider', cuda_options), 'CPUExecutionProvider']
    )
    active_provider = session.get_providers()[0]
    print(f'  Model loaded!')
    print(f'  Active provider: {active_provider}')
except Exception as e:
    print(f'  CUDA load error: {e}')
    print('  Trying CPU fallback...')
    try:
        session = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
        active_provider = 'CPUExecutionProvider'
        print(f'  Fallback to CPU successful')
    except Exception as e2:
        print(f'  CPU fallback also failed: {e2}')
        sys.exit(1)

# Print model info
print('\n[4/5] Model information...')
print('  Inputs:')
for inp in session.get_inputs():
    print(f'    - {inp.name}: {inp.shape} ({inp.type})')
print('  Outputs:')
for out in session.get_outputs():
    print(f'    - {out.name}: {out.shape}')

# Test inference
print('\n[5/5] Testing inference...')
input_img = np.random.randn(1, 3, 256, 256).astype(np.float32)
routed_map = np.random.randn(1, 3, 128, 128).astype(np.float32)

# Warmup
print('  Warming up (3 iterations)...')
for _ in range(3):
    outputs = session.run(None, {'input': input_img, 'routed_map': routed_map})

# Benchmark
iterations = 20
start = time.time()
for _ in range(iterations):
    outputs = session.run(None, {'input': input_img, 'routed_map': routed_map})
elapsed = time.time() - start

print(f'  Inference successful!')
print(f'  Output shapes: pred_lv={outputs[0].shape}, pred_av={outputs[1].shape}')
print(f'\nPerformance ({active_provider}):')
print(f'  Average inference time: {elapsed/iterations*1000:.2f} ms')
print(f'  FPS: {iterations/elapsed:.2f}')

print('\n' + '=' * 60)
if 'CUDA' in active_provider:
    print('Xavier is ready for AI deployment with GPU acceleration!')
else:
    print('Running on CPU. Check CUDA configuration.')
print('=' * 60)
PYTEST
        "
}

run_ai_node() {
    log_info "Running AI node..."
    
    docker run -it --name "${CONTAINER_NAME}_ai" $DOCKER_OPTS "$IMAGE_NAME" \
        bash -c "
            source /opt/ros/humble/setup.bash && \
            source install/setup.bash 2>/dev/null || \
            (colcon build --packages-select cargobot_msgs_ros2 behaviour_cloning_ros2 --symlink-install && source install/setup.bash) && \
            echo 'Starting AI node...' && \
            ros2 launch behaviour_cloning_ros2 ai_model_test_bgr.launch.py
        "
}

run_ai_debug() {
    log_info "Running AI node with debug output..."
    
    docker run -it --name "${CONTAINER_NAME}_debug" $DOCKER_OPTS "$IMAGE_NAME" \
        bash -c "
            source /opt/ros/humble/setup.bash && \
            source install/setup.bash 2>/dev/null || \
            (colcon build --packages-select cargobot_msgs_ros2 behaviour_cloning_ros2 --symlink-install && source install/setup.bash) && \
            echo 'Starting AI node (debug mode)...' && \
            ros2 launch behaviour_cloning_ros2 ai_model_test_bgr.launch.py debug:=true
        "
}

show_help() {
    echo "Usage: $0 [COMMAND]"
    echo ""
    echo "Commands:"
    echo "  build       Build Docker image for Xavier"
    echo "  packages    Build ROS2 packages inside container"
    echo "  test        Test AI model loading and inference"
    echo "  run         Run AI node with launch file"
    echo "  debug       Run AI node with debug output"
    echo "  shell       Open interactive shell in container"
    echo "  help        Show this help message"
    echo ""
    echo "Example workflow:"
    echo "  $0 build      # Build Docker image (first time)"
    echo "  $0 test       # Verify AI works on Xavier"
    echo "  $0 run        # Run AI node for robot control"
}

case "${1:-help}" in
    build) build_image ;;
    packages) build_packages ;;
    test) test_ai ;;
    run) run_ai_node ;;
    debug) run_ai_debug ;;
    shell) run_container ;;
    help|*) show_help ;;
esac
