# Safety Manager

Nhận `/health_status` từ `diagnostic_aggregator`, áp dụng tier-based rules → publish `/safety_status`.

## Safety Pipeline

```mermaid
graph TD
    L[LiDAR LD19<br/>/scan/lidar2d/up] --> MG[laserscan_multi_merger<br/>/scan_multi]
    S[Sonar ×8<br/>/sonar/*] --> MG
    MG --> FT[laser_filtered_medfilt<br/>kernel=5]
    FT --> OB[safety_bulldog01_ros2<br/>obstacle detection]
    OB -->|/safety_limit_speed| MC[motion_control]

    L -.->|status poll 10Hz| DA[diagnostic_aggregator C++]
    S -.->|status poll 10Hz| DA
    IMU[IMU TL720D] -.->|status| DA
    GPS[GPS Ublox F9P] -.->|status| DA
    DA -->|/health_status| SM[safety_manager Python]
    SM -->|/safety_status| OP[OperationMode / DSM]
```

---

## Node: `diagnostic_aggregator_node` (C++)

**File:** `diagnostic_aggregator/src/diagnostic_aggregator.cpp`

- Polls all checker modules tại **10Hz**
- Checkers: `lidar_checker`, `sonar_checker`, `motor_checker`, `battery_checker`, `imu_checker`, `gps_checker`

### HealthStatus message
```
status:          HEALTHY=0 | WARNING=1 | ERROR=2
total_modules:   uint8
healthy_count:   uint8
warning_count:   uint8
error_count:     uint8
timeout_count:   uint8
warning_devices: string[]
error_devices:   string[]
timeout_devices: string[]
```

---

## Node: `safety_manager_node` (Python)

**File:** `safety_manager/scripts/safety_manager_node.py`

### Device Tiers

| Tier | Devices | On ERROR | On WARNING |
|------|---------|----------|------------|
| **1 CRITICAL** | LiDAR_Front_Up, LiDAR_Front_Left, Sonar_Back, Motor | **E_STOP** | DEGRADED |
| **2 IMPORTANT** | Sonar_Front, Sonar_Left, Sonar_Right, Battery | E_STOP | **DEGRADED** |
| **3 OPTIONAL** | IMU, GPS | DEGRADED | NORMAL |

### State Machine

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> NORMAL : health received

    NORMAL --> DEGRADED : WARNING on Tier2
    NORMAL --> E_STOP : ERROR on Tier1
    NORMAL --> E_STOP : watchdog timeout 2s

    DEGRADED --> NORMAL : all devices healthy
    DEGRADED --> E_STOP : Tier1 ERROR

    E_STOP --> NORMAL : manual reset
```

### SafetyStatus output
```python
INITIALIZING = 0
NORMAL       = 1   # can_drive=True,  max_speed=1.0
DEGRADED     = 2   # can_drive=True,  max_speed=0.5
E_STOP       = 4   # can_drive=False, max_speed=0.0
```

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="sub">SUB</span> | `/health_status` | HealthStatus |
| <span class="pub">PUB</span> | `/safety_status` | SafetyStatus |

### Parameters
| Param | Default | Mô tả |
|-------|---------|-------|
| `watchdog_timeout` | 2.0s | Trigger E_STOP nếu không nhận health_status |

---

## Debug

```bash
# Xem health status realtime
ros2 topic echo /health_status

# Xem safety status
ros2 topic echo /safety_status

# Test E_STOP manually
ros2 topic pub /health_status cargobot_msgs/msg/HealthStatus \
  "{status: 2, error_devices: ['LiDAR_Front_Up']}" --once

# Check LiDAR đang chạy
ros2 topic hz /scan/lidar2d/up

# CSV logs
ls /docker_volume/ros2_ws/logs/health_status/
```

!!! warning "Lưu ý"
    E_STOP với `require_manual_reset=True` cần restart node hoặc gửi manual reset command.
    Watchdog 2s: nếu `diagnostic_aggregator` crash → safety tự động E_STOP sau 2 giây.
