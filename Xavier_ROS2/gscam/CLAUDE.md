# gscam - ROS2 GStreamer Camera Driver

## Overview

ROS2 camera driver using GStreamer to capture RTSP streams (or other GStreamer sources) and publish them as ROS2 image topics. Deployed on **Jetson Xavier** (L4T R35.6, CUDA 11.4, ROS2 Humble).

Runs in its own Docker container (`gscam_front`) so other containers (e.g., `bulldog01_ros2`) can subscribe to the image topics via DDS over host network.

## Project Structure

```
gscam/
├── src/gscam.cpp              # Main camera driver (GStreamer → ROS2 image_transport)
├── include/gscam/gscam.hpp    # Header
├── CMakeLists.txt             # ament_cmake build (installs launch/ and examples/)
├── package.xml                # ROS2 package manifest (v2.0.4)
├── launch/
│   └── front_camera.launch.py # Bulldog01 front camera RTSP launch file
├── docker/
│   ├── Dockerfile             # Builds gscam on top of bulldog01_ros2:latest
│   ├── docker-compose.yml     # Compose file for up/down management
│   └── run_gscam.sh           # Container management script (wraps docker compose)
├── examples/                  # Upstream example launch files (v4l, decklink, etc.)
└── test/                      # GTest smoke test with videotestsrc
```

## Docker Usage

Managed via Docker Compose. All commands from the gscam repo root on the Jetson.

### Using `run_gscam.sh` wrapper (recommended)

```bash
./docker/run_gscam.sh build       # Build image (once, or after code changes)
./docker/run_gscam.sh up          # Start container (detached)
./docker/run_gscam.sh down        # Stop and remove container
./docker/run_gscam.sh logs        # Follow container logs
./docker/run_gscam.sh restart     # Restart container
./docker/run_gscam.sh shell       # Open bash in running container
./docker/run_gscam.sh status      # Show container status
```

### Using `docker compose` directly

```bash
# Build image
docker compose -f docker/docker-compose.yml build

# Start (detached)
docker compose -f docker/docker-compose.yml up -d

# View logs
docker compose -f docker/docker-compose.yml logs -f

# Stop and remove
docker compose -f docker/docker-compose.yml down

# Restart
docker compose -f docker/docker-compose.yml restart

# Status
docker compose -f docker/docker-compose.yml ps

# Shell into running container
docker exec -it gscam_front bash
```

### Docker Details

- **Image**: `gscam_ros2:humble` (based on `bulldog01_ros2:latest`)
- **Container**: `gscam_front`
- **Network**: `--network host` (DDS discovery with other containers)
- **Runtime**: `--runtime nvidia` + `--privileged` (nvvidconv HW decoding)
- **ROS_DOMAIN_ID**: 0
- **RMW**: rmw_fastrtps_cpp

## Published Topics

When running `front_camera.launch.py`, the node publishes under the `/camera_front` namespace:

| Topic | Type | Description |
|-------|------|-------------|
| `/camera_front/camera/image_raw` | `sensor_msgs/msg/Image` | Raw RGB frames |
| `/camera_front/camera/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | JPEG compressed |
| `/camera_front/camera/image_raw/compressedDepth` | `sensor_msgs/msg/CompressedImage` | Compressed depth |
| `/camera_front/camera/image_raw/theora` | `theora_image_transport/msg/Packet` | Theora video stream |
| `/camera_front/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera calibration info |

### Subscribe from another container

```bash
# Raw image
ros2 topic echo /camera_front/camera/image_raw

# Compressed image (lower bandwidth)
ros2 topic echo /camera_front/camera/image_raw/compressed
```

## GStreamer Pipeline

The front camera pipeline (`front_camera.launch.py`):

```
rtspsrc (RTSP fetch) → rtpjitterbuffer → decodebin (auto decoder)
→ nvvidconv (NVIDIA HW) → capsfilter (BGRx) → videoconvert → capsfilter (RGB)
→ appsink (added by gscam)
```

- **RTSP source**: `rtsp://192.169.2.123:5005/routecam`
- **HW acceleration**: `nvvidconv` for GPU-based color conversion
- **LD_PRELOAD**: `/usr/lib/aarch64-linux-gnu/libGLdispatch.so.0` required for nvvidconv when PyTorch/CUDA consume TLS slots
- **Caps syntax**: Must use `capsfilter caps=video/x-raw,format=...` (not bare `video/x-raw,format=...`) to avoid GStreamer parse errors

## Build (without Docker)

Inside a container that has GStreamer dev libs and ROS2 Humble:

```bash
source /opt/ros/humble/setup.bash
cd <workspace>
colcon build --packages-select gscam --symlink-install
```

### Build Dependencies

- `libgstreamer1.0-dev`, `libgstreamer-plugins-base1.0-dev`
- `gstreamer1.0-plugins-{base,good,bad,ugly}`, `gstreamer1.0-libav`
- `ros-humble-image-transport`, `ros-humble-image-transport-plugins`
- `ros-humble-camera-calibration-parsers`, `ros-humble-camera-info-manager`
