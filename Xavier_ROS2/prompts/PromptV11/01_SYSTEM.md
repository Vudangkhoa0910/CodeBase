# 01 — System: Hardware, Docker, Environment

## Hardware
| Device | Interface | Driver Package | Topic |
|--------|-----------|----------------|-------|
| AgileX Scout Mini (base) | CAN `/dev/can0` | `x_scout` | `/odom`, `/cmd_vel` |
| IMU TL720D | CAN `/dev/can0` ID=0x585 | `imu_tl720d` | `/imu/data_raw` |
| GPS Ublox F9P (RTK) | USB/Serial | `ublox_gps` | `/ublox/fix` |
| LiDAR LD19 (front) | `/dev/ttySENSOR_HUB` 1Mbps | `ldlidar_stl_ros2` | `/scan/lidar2d/up` |
| Sonar ×8 | `/dev/ttySENSOR_HUB` 1Mbps | sensor_hub (trong safety pkg) | `/sonar/back`, `/sonar/left`... |
| Camera front (RTSP) | Network `rtsp://192.169.2.123:5005/routecam` | `gscam` (container riêng) | `/camera_front/camera/image_raw/compressed` |

## Docker Setup
```
Host OS: Ubuntu 20.04 (Jetson Xavier NX)
├── Container: bulldog01_ros2  (--network=host)
│     Base: ROS2 Humble
│     Workspace container: /bulldog01_ros2_ws
│     Workspace host: /home/khoavd/docker_volume/bulldog01_ros2_ws/
│     Auto-start: ./start.sh → ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py
│
└── Container: gscam_front  (--network=host)
      Camera RTSP → /camera_front/camera/image_raw/compressed
```

## Docker Commands
```bash
# Vào container
docker exec -it bulldog01_ros2 bash

# Build (trong container)
cd /bulldog01_ros2_ws
colcon build --symlink-install
source install/setup.bash

# Build single package
colcon build --packages-select <package_name>

# Rebuild với deps
colcon build --packages-select <package> --cmake-force-configure

# Restart container
docker restart bulldog01_ros2

# gscam container
cd gscam && ./docker/run_gscam.sh up
```

## Robot Identity
```yaml
Container: bulldog01_ros2
MAC suffix: 5f899b
Full ID: bulldog01_5f899b_ros2
MQTT broker: 103.81.84.43:1883
s2r topic: bulldog01_5f899b_ros2/s2r/server_cmd
r2s topic: bulldog01_5f899b_ros2/r2s/robot_status
```

## TF Frame Tree
```
map
└── odom
    └── base_link
        ├── lidar2d_up_link  (x=+0.355m, yaw=+90° = 1.5708 rad)
        ├── camera_front_link
        └── imu_link
```

## Key File Paths (container)
```
/bulldog01_ros2_ws/
├── src/                    # Source (= host volume symlink)
├── install/
│   └── behaviour_cloning_ros2/share/behaviour_cloning_ros2/
│       ├── models/         # ONNX model files
│       ├── config/         # AI config yaml
│       └── map/            # OSM map (route_planning)
└── logs/

/docker_volume/ros2_ws/logs/health_status/DD_MM_YYYY/HH_MM_SS.csv
```

## Environment Variables (quan trọng cho performance)
```python
# Đặt đầu EVERY Python node để tránh thread contention
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')
```
