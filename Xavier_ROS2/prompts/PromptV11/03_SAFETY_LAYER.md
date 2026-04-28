# 03 — Safety Layer

## Safety Pipeline Overview
```
LiDAR ─────┐
Sonar ─────┼──► laserscan_multi_merger → laser_filtered_medfilt → safety_bulldog01_ros2
           │                                                              ↓
           │                                                   /safety_limit_speed
           └──► diagnostic_aggregator ──► /health_status ──► safety_manager ──► /safety_status
```

## diagnostic_aggregator (C++)
**Node:** `diagnostic_aggregator_node` | **File:** `src/diagnostic_aggregator.cpp`
- Polls all sensor checkers at **10Hz**
- Checkers: `lidar_checker`, `sonar_checker`, `motor_checker`, `battery_checker`, `imu_checker`, `gps_checker`
- Pub: `/health_status` (HealthStatus, 10Hz)
- Log: `/docker_volume/ros2_ws/logs/health_status/DD_MM_YYYY/HH_MM_SS.csv`

### HealthStatus
```
status: HEALTHY=0 | WARNING=1 | ERROR=2
total_modules, healthy_count, warning_count, error_count, timeout_count
warning_devices[], error_devices[], timeout_devices[]
```

## safety_manager (Python)
**Node:** `safety_manager_node` | **File:** `scripts/safety_manager_node.py`

### Tier Rules
| Tier | Devices | On ERROR | On WARNING |
|------|---------|----------|------------|
| 1 CRITICAL | LiDAR_Front_Up, LiDAR_Front_Left, Sonar_Back, Motor | **E_STOP** | DEGRADED |
| 2 IMPORTANT | Sonar_Front, Sonar_Left, Sonar_Right, Battery | E_STOP | **DEGRADED** |
| 3 OPTIONAL | IMU, GPS | DEGRADED | NORMAL |

### SafetyStatus
```
INITIALIZING=0 | NORMAL=1 | DEGRADED_SAFE=2 | E_STOP=4
can_drive: bool
can_auto: bool
max_speed_factor: float (0.0-1.0)
require_manual_reset: bool
```

### Watchdog
- Timeout: 2.0s — nếu không nhận `/health_status` → E_STOP
- Check rate: 10Hz (timer 0.1s)

## safety_bulldog01_ros2 (Python)
**File:** `scripts/safety_bulldog01_ros2.py`
- Input: `/filtered/laser_scan/topic` + `/sonar/*` + `/odom`
- Output: `/safety_limit_speed` (cargobot_msgs/Safety)
- Box filter tự thân robot: x[-0.05, 0.71], y[-0.4, 0.4] (base_link frame)

## LaserScan Processing
```
/scan/lidar2d/up (LD19, frame lidar2d_up_link)
/sonar/back, left, right, front_down
    ↓
laserscan_multi_merger → /scan_multi (360°, angle_inc=0.0175)
    ↓
laser_filtered_medfilt (kernel=5) → /filtered/laser_scan/topic
    ↓
safety_bulldog01_ros2 → /safety_limit_speed
```

## Debug Commands
```bash
# Check health status
ros2 topic echo /health_status

# Check safety status
ros2 topic echo /safety_status

# Check speed limit from safety
ros2 topic echo /safety_limit_speed

# Check LiDAR working
ros2 topic hz /scan/lidar2d/up

# Check sonar
ros2 topic echo /sonar/back

# Manual E_STOP test
ros2 topic pub /health_status cargobot_msgs/msg/HealthStatus \
  "{status: 2, error_devices: ['LiDAR_Front_Up']}" --once
```
