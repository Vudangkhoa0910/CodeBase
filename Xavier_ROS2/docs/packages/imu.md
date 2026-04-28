# IMU — TL720D Driver

Driver cho IMU TL720D qua CAN bus. Thay thế BNO08x (đã bỏ).

## Node: `imu_node` (Python)

**File:** `imu_tl720d/imu_tl720d/imu_node.py`

### Hardware
| Property | Value |
|----------|-------|
| Device | TL720D |
| Interface | CAN bus `/dev/can0` |
| CAN ID | `0x585` |
| Baudrate | 1,000,000 bps |
| Data | angle(yaw/pitch/roll), accel(x/y/z), gyro(x/y/z) |

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="pub">PUB</span> | `/imu/data_raw` | sensor_msgs/Imu |

### CAN Setup
```bash
# CAN interface phải up trước khi start container
ip link set can0 up type can bitrate 1000000

# Verify
candump can0 | grep 585  # phải thấy frames
```

!!! warning "CAN phải up trước"
    Nếu `can0` không up → imu_tl720d crash → diagnostic_aggregator báo IMU timeout → safety DEGRADED.

### Debug
```bash
ros2 topic hz /imu/data_raw   # cần ~100Hz
ros2 topic echo /imu/data_raw
candump can0 | grep -i 585    # raw CAN frames
```
