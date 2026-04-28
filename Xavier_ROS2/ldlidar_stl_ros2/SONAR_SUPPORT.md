# LDLidar ROS2 Driver - Sonar Support for Bulldog01

## Overview

This modification adds sonar reading capability to the ldlidar_stl_ros2 driver for the bulldog01 robot. The bulldog01 hardware uses a SENSOR_HUB that multiplexes LiDAR and sonar data on the same serial port at 1Mbps.

## Hardware Configuration (Bulldog01)

- **Serial Port**: `/dev/ttySENSOR_HUB` (symlink to actual device)
- **Baudrate**: 1,000,000 (1Mbps)
- **LiDAR**: LD19 model
- **Sonar Sensors**: 4 ultrasonic sensors
  - ID 0: Back sonar
  - ID 1: Left sonar  
  - ID 2: Right sonar
  - ID 3: Front down sonar (cliff detection)

## Sonar Protocol

The sonar data is interleaved with LiDAR data on the same serial stream.

**Packet Format** (5 bytes):
```
| 0xFF (Header) | ID (0x00-0x11) | DATA_HIGH | DATA_LOW | CHECKSUM |
```

- **Header**: Always 0xFF
- **ID**: Sonar sensor ID (0x00, 0x01, 0x02, 0x03 for 4 sensors)
- **DATA_HIGH/LOW**: Distance in mm (16-bit big-endian)
- **CHECKSUM**: `(Header + ID + DATA_HIGH + DATA_LOW) & 0xFF`

## Modified Files

### 1. `ldlidar_driver/include/dataprocess/lipkg.h`
- Added `num_sensor` member (uint8_t)
- Added `distance_sonar[12]` array (float)
- Added `mutex_lock3_` for thread-safe sonar access
- Added methods:
  - `Set_numsensor(uint8_t num)`
  - `get_distance_sonar(uint8_t id)`
  - `check_sonar_done(uint8_t byte)` (private)

### 2. `ldlidar_driver/src/dataprocess/lipkg.cpp`
- Added `id_check[12]` lookup table
- Implemented `check_sonar_done()` state machine parser
- Modified `CommReadCallback()` to also parse sonar bytes
- Implemented `Set_numsensor()` and `get_distance_sonar()`

### 3. `ldlidar_driver/include/core/ldlidar_driver.h`
- Added public API:
  - `SetSensorNumber(uint8_t num)`
  - `GetSonardis(float* distance_arr, uint8_t num)`

### 4. `ldlidar_driver/src/core/ldlidar_driver.cpp`
- Implemented `SetSensorNumber()` and `GetSonardis()` methods

### 5. `src/demo.cpp` (ROS2 Node)
- Added parameters:
  - `enable_sonar` (bool, default: false)
  - `num_sensor` (int, default: 4)
  - `sonar_frame_back`, `sonar_frame_left`, `sonar_frame_right`, `sonar_frame_front_down`
- Added sonar Range publishers:
  - `/sonar/back`
  - `/sonar/left`
  - `/sonar/right`
  - `/sonar/front_down`
- Publishing `sensor_msgs/Range` messages at 10Hz

### 6. `launch/ld19_sensor_hub_bulldog01.launch.py`
- New launch file for bulldog01 SENSOR_HUB configuration
- Includes static transforms for sonar frames

## Usage

### Launch SENSOR_HUB with Sonar

```bash
ros2 launch ldlidar_stl_ros2 ld19_sensor_hub_bulldog01.launch.py
```

### Custom Port

```bash
ros2 launch ldlidar_stl_ros2 ld19_sensor_hub_bulldog01.launch.py port_name:=/dev/ttyUSB0
```

### Topics Published

| Topic | Type | Description |
|-------|------|-------------|
| `/scan/lidar2d/up` | sensor_msgs/LaserScan | LiDAR scan data |
| `/sonar/back` | sensor_msgs/Range | Back sonar distance |
| `/sonar/left` | sensor_msgs/Range | Left sonar distance |
| `/sonar/right` | sensor_msgs/Range | Right sonar distance |
| `/sonar/front_down` | sensor_msgs/Range | Front down sonar (cliff) |

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `enable_sonar` | bool | false | Enable sonar publishing |
| `num_sensor` | int | 4 | Number of sonar sensors |
| `sonar_frame_back` | string | "sonar_back_link" | TF frame for back sonar |
| `sonar_frame_left` | string | "sonar_left_link" | TF frame for left sonar |
| `sonar_frame_right` | string | "sonar_right_link" | TF frame for right sonar |
| `sonar_frame_front_down` | string | "sonar_front_down_link" | TF frame for front sonar |

## Building

```bash
cd /path/to/bulldog01_ros2_ws
colcon build --packages-select ldlidar_stl_ros2
source install/setup.bash
```

## Compatibility

- **ROS2**: Humble
- **Original Code**: Based on ldlidar_stl_ros (ROS1) for bulldog01
- **Hardware**: Bulldog01 robot with SENSOR_HUB board

## Notes

1. This modification maintains backward compatibility - existing launch files without `enable_sonar` will work as before.
2. Sonar data is parsed from the same serial stream as LiDAR data.
3. Thread-safe access to sonar data using mutex.
