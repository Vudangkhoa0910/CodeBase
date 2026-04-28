# Route Planning

GPS-based route planning sử dụng OpenStreetMap. Nhận waypoints từ web server, tính đường đi, publish routed map cho AI model.

!!! danger "Active Bug"
    `cruise_state_manager.cpp` check `operation_mode_cmd == 2` (DEVELOPER) thay vì `== 1` (CRUISE).
    Kết quả: robot không thực hiện được mission CRUISE từ web server.
    Fix: [xem tại đây](../bugs.md#bug-1-cruise_state_manager)

## Architecture

```mermaid
graph TD
    MQTT[mqtt_bridge<br/>/server_cmd] -->|waypoints + map name| RP[route_planner_v2.py]
    GPS[sensor_fusion<br/>/ekf/gps/filtered] --> RP
    IMU[/imu/data_raw] --> RP
    ODOM[/odom] --> RP
    OP[/operation_state] --> RP

    RP -->|/map_status| MAP_PUB[routed_map_publisher.py]
    RP -->|/global_path_gps| MAP_PUB
    RP -->|/route_planner| STATUS[Cruise/Delivery FSM]

    MAP_PUB -->|/routed_map Image 160×160| AI[behaviour_cloning_ros2]
    MAP_PUB -->|/map_status| AI
```

---

## Node: `route_planner_v2` (Python)

**File:** `route_planning/scripts/route_planner_v2.py`

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="sub">SUB</span> | `/ekf/gps/filtered` | NavSatFix |
| <span class="sub">SUB</span> | `/imu/data_raw` | Imu |
| <span class="sub">SUB</span> | `/odom` | Odometry |
| <span class="sub">SUB</span> | `/server_cmd` | ServerCommand |
| <span class="sub">SUB</span> | `/operation_state` | OperationState |
| <span class="sub">SUB</span> | `/delivery_state` | DeliveryState |
| <span class="sub">SUB</span> | `/cruise_state` | CruiseState |
| <span class="pub">PUB</span> | `/map_status` | MapStatus |
| <span class="pub">PUB</span> | `/global_path_gps` | GlobalPath |
| <span class="pub">PUB</span> | `/route_planner` | RoutePlanningNew |

### Operation Modes
```python
DEACTIVATE = 0
CRUISE     = 1   # BUG: cruise_state_manager dùng == 2 thay vì == 1
DEVELOPER  = 2
DELIVERY   = 3
```

---

## Routed Map (160×160)

Map được publish bởi `routed_map_publisher.py`:

| Màu | Ý nghĩa |
|-----|---------|
| Black | Background |
| White | Road network |
| Red | Planned route |
| Blue | Alternative path |

---

## OSM Map Configuration

```python
ROBOT_RADIUS                       = 0.4   # meters
GPS_ACCEPTABLE_THRES               = 2.0   # meters accuracy threshold
THRESHOLD_DISTANCE_NODE_AVAILABLE  = 100.0 # meters radius
THRESHOLD_DISTANCE_NODE_REACH      = 10.0  # meters "arrived"
UTM_ZONE                           = 49Q   # Vietnam
```

!!! info "KDTree thay vì OSMnx"
    `ox.nearest_nodes()` cần scikit-learn. Đã thay bằng `scipy.cKDTree` custom:
    ```python
    def _nearest_node(graph, lon, lat):
        _, idx = _MAP_KDTREE.query([lat, lon])
        return _MAP_NODES[idx]
    ```

---

## Debug
```bash
# Kiểm tra GPS accuracy
ros2 topic echo /ekf/gps/filtered | grep -A3 "position"

# Kiểm tra route available
ros2 topic echo /map_status

# Kiểm tra route planner
ros2 topic echo /route_planner

# Kiểm tra operation state (phải là 1 cho CRUISE)
ros2 topic echo /operation_state
```
