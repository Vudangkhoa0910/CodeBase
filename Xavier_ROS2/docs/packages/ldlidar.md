# LiDAR — ldlidar_stl_ros2

Driver cho LiDAR LD19 (front-mounted). Output LaserScan cho safety pipeline.

## Node: `ldlidar_stl_ros2_node` (C++)

**Package:** `ldlidar_stl_ros2`

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="pub">PUB</span> | `/scan/lidar2d/up` | sensor_msgs/LaserScan |

### Hardware
| Property | Value |
|----------|-------|
| Model | LD19 |
| Interface | `/dev/ttySENSOR_HUB` @ 1Mbps (chung với sonar) |
| Frame | `lidar2d_up_link` |
| TF to base_link | x=+0.355m, yaw=+90° (1.5708 rad) |

!!! info "TF Transform"
    LiDAR mount offset phải đúng: x=0.355m, yaw=π/2.
    Sai TF → safety box filter không loại đúng footprint robot → false E_STOP.

### Config
```bash
# Config file
ldlidar_stl_ros2/config/ld19.yaml

# TF published by
ld19_sensor_hub_bulldog01.launch.py → static_transform_publisher
# x=0.355, y=0, z=0, yaw=1.5708
```

### Debug
```bash
ros2 topic hz /scan/lidar2d/up    # cần ~10Hz
ros2 run rviz2 rviz2              # visualize LaserScan
```
