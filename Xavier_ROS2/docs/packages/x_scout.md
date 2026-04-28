# Robot Base — x_scout

AgileX Scout Mini CAN driver. Nhận `/cmd_vel`, điều khiển motors, publish `/odom`.

## Node: `x_scout_node` (C++)

**Package:** `x_scout`

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="sub">SUB</span> | `/cmd_vel` | geometry_msgs/Twist |
| <span class="pub">PUB</span> | `/odom` | nav_msgs/Odometry |
| <span class="pub">PUB</span> | `/scout_status` | ScoutStatus |

### Hardware
| Property | Value |
|----------|-------|
| Platform | AgileX Scout Mini |
| Drive type | 4-wheel differential |
| Interface | CAN `/dev/can0` @ 1,000,000 bps |
| Max speed | ~1.5 m/s |

### CAN Setup
```bash
# Phải setup trước khi start container
ip link set can0 up type can bitrate 1000000
ip link show can0  # verify UP
```

### Debug
```bash
ros2 topic echo /odom
ros2 topic echo /scout_status

# Test manual drive (CẨNT THẬN — robot sẽ di chuyển!)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}" --rate 10
```

!!! danger "Safety"
    Khi test `/cmd_vel` trực tiếp, safety layer bị bypass.
    Chỉ test khi robot được nâng lên hoặc có người giữ.
