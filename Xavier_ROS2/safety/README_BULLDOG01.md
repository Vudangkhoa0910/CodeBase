# Bulldog01 ROS2 - Safety System

## Tổng quan

Port chính xác từ **ROS1 Bulldog01** sang **ROS2 Humble**.

**QUAN TRỌNG**: Code này dành cho **Bulldog01** hardware (Serial-based Sonar qua SENSOR_HUB).
KHÔNG dùng cho Bulldog05 (CAN-based Sonar).

## Hardware Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                    BULLDOG01 HARDWARE                            │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│  /dev/ttySENSOR_HUB @ 1Mbps                                     │
│  ├── LiDAR LD19 (front up)                                      │
│  └── Sonar sensors (4 units):                                   │
│      ├── id_0: back                                             │
│      ├── id_1: left                                             │
│      ├── id_2: right                                            │
│      └── id_3: front_down                                       │
│                                                                  │
│  /dev/ttySCOUT @ 115200                                         │
│  └── X-Scout motor controller                                   │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

## Software Pipeline

```
ROS1 (bulldog01):                          ROS2 (bulldog01_ros2_ws):
───────────────────                        ───────────────────────────

ldlidar_stl_ros          ─────────────►    ldlidar_stl_ros2
(SENSOR_HUB serial)                        (với sonar support)
     │                                          │
     ├──► /scan/lidar2d/up                     ├──► /scan/lidar2d/up
     └──► /sonar/*                              └──► /sonar/*
           │                                          │
           ▼                                          ▼
ira_laser_tools          ─────────────►    laserscan_multi_merger.py
(laserscan_multi_merger)                   (Python replacement)
     │                                          │
     └──► /scan_multi                           └──► /scan_multi
           │                                          │
           ▼                                          ▼
laser_filtered_medfilt   ─────────────►    laser_filtered_medfilt.py
     │                                          │
     └──► /filtered/laser_scan/topic            └──► /filtered/laser_scan/topic
           │                                          │
           ▼                                          ▼
safety.py                ─────────────►    safety_bulldog01_ros2.py
     │                                          │
     └──► /safety_limit_speed                   └──► /safety_limit_speed
```

## Files

### Scripts (Python)

| File | Description |
|------|-------------|
| `safety_bulldog01_ros2.py` | Main safety node - port từ ROS1 |
| `laser_filtered_medfilt.py` | Median filter cho laser scan |
| `laserscan_multi_merger.py` | Thay thế ira_laser_tools |

### Launch Files

| File | Description |
|------|-------------|
| `bulldog01_full_system.launch.py` | Launch toàn bộ hệ thống |
| `bulldog01_safety.launch.py` | Chỉ safety pipeline |

### Legacy Files (KHÔNG SỬ DỤNG cho Bulldog01)

| File | Description |
|------|-------------|
| `k_safety_and_motion_control_only_lidar.py` | Code của Bulldog05 (CAN-based) |

## Usage

### Build

```bash
cd /home/khoavd/docker_volume/bulldog01_ros2_ws
colcon build --packages-select safety ldlidar_stl_ros2
source install/setup.bash
```

### Launch

```bash
# Full system
ros2 launch safety bulldog01_full_system.launch.py

# Custom ports
ros2 launch safety bulldog01_full_system.launch.py \
  sensor_hub_port:=/dev/ttyUSB0 \
  scout_port:=/dev/ttyUSB1

# Safety only (for testing)
ros2 launch safety bulldog01_safety.launch.py
```

### Topics

| Topic | Type | Source |
|-------|------|--------|
| `/scan/lidar2d/up` | LaserScan | ldlidar_stl_ros2 |
| `/sonar/back` | Range | ldlidar_stl_ros2 |
| `/sonar/left` | Range | ldlidar_stl_ros2 |
| `/sonar/right` | Range | ldlidar_stl_ros2 |
| `/sonar/front_down` | Range | ldlidar_stl_ros2 |
| `/scan_multi` | LaserScan | laserscan_multi_merger |
| `/filtered/laser_scan/topic` | LaserScan | laser_filtered_medfilt |
| `/safety_limit_speed` | Safety | safety_bulldog01_ros2 |
| `/odom` | Odometry | x_scout |

## Hardware Setup

### UDEV Rules

Tạo file `/etc/udev/rules.d/99-bulldog01.rules`:

```
# SENSOR_HUB (LiDAR + Sonar)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="ttySENSOR_HUB", MODE="0666"

# X-Scout motor controller
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="ttySCOUT", MODE="0666"
```

Sau đó:
```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

## Khác biệt với Bulldog05

| Feature | Bulldog01 | Bulldog05 |
|---------|-----------|-----------|
| Sonar interface | Serial (SENSOR_HUB) | CAN bus |
| Sonar driver | ldlidar_stl_ros2 | MultiSonar class |
| CAN bus required | No | Yes |
| Config file | sonar_bulldog01.yaml | config.yaml (CAN) |

## Troubleshooting

### Không thấy dữ liệu sonar
1. Kiểm tra `/dev/ttySENSOR_HUB` tồn tại
2. Kiểm tra baudrate = 1000000
3. Kiểm tra `enable_sonar: true` trong launch

### LiDAR không hoạt động
1. Kiểm tra kết nối serial
2. Kiểm tra quyền: `sudo chmod 666 /dev/ttySENSOR_HUB`

### Safety không publish
1. Kiểm tra `/filtered/laser_scan/topic` có dữ liệu
2. Kiểm tra laserscan_multi_merger đang chạy

## Author

- Port ROS1→ROS2 by: khoavd
- Original ROS1 code: Bulldog01 team
