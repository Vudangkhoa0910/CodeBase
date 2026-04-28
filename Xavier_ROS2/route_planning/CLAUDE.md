# route_planning

GPS-based route planning sử dụng OSM map. Nhận waypoints từ web server, tính route, publish routed map cho AI.

## Node: `route_planner_v2` | Language: Python
**Files:** `scripts/route_planner_v2.py`, `scripts/routed_map_publisher.py`

## Topics
| Dir | Topic | Type | Notes |
|-----|-------|------|-------|
| SUB | `/ekf/gps/filtered` | NavSatFix | EKF-fused GPS position |
| SUB | `/imu/data_raw` | Imu | Heading info |
| SUB | `/odom` | Odometry | Wheel odometry |
| SUB | `/server_cmd` | ServerCommand | Waypoints từ web server |
| SUB | `/operation_state` | OperationState | CRUISE/DELIVERY mode |
| SUB | `/delivery_state` | DeliveryState | Delivery mission state |
| SUB | `/cruise_state` | CruiseState | Cruise mode state |
| PUB | `/map_status` | MapStatus | Route availability |
| PUB | `/global_path_gps` | GlobalPath | Computed GPS path |
| PUB | `/route_planner` | RoutePlanningNew | Route status + progress |
| PUB | `/routed_map` | Image | 160×160 colored map (via routed_map_publisher) |

## Operation Modes
```python
DEACTIVATE = 0
CRUISE     = 1   # ⚠️ BUG: cruise_state_manager.cpp check == 2 thay vì == 1
DEVELOPER  = 2
DELIVERY   = 3
```

## GPS & Map Config
```python
ROBOT_RADIUS = 0.4  # meters
GPS_ACCEPTABLE_THRES = 2.0  # meters — accuracy threshold
THRESHOLD_DISTANCE_NODE_AVAILABLE = 100.0  # meters radius cho "có route"
THRESHOLD_DISTANCE_NODE_REACH = 10.0  # meters — đến node là "reached"
UTM_ZONE = 49Q  # Việt Nam
```

## Map System
- Format: OSM (OpenStreetMap) XML
- Load: `osmnx` + `scipy.cKDTree` (KHÔNG dùng ox.nearest_nodes, cần scikit-learn)
- Map path: `install/route_planning/share/route_planning/map/`
- KDTree cache: `_MAP_KDTREE`, `_MAP_NODES` globals — rebuild nếu graph thay đổi

## Routed Map (160×160 Image)
Output của `routed_map_publisher.py`:
- Black background
- White: road network
- Red: planned route
- Blue: alternative path
- Xem ảnh mẫu trong `map/` hoặc `/tmp/diag_routed_map.jpg`

## Known Bug — cruise_state_manager.cpp
```cpp
// BUG: dùng == 2 nhưng CRUISE = 1
if (operation_mode_cmd == 2)  // SAI
// Đúng phải là:
if (operation_mode_cmd == 1)  // CRUISE
```
→ Hệ quả: khi web server gửi CRUISE command → route_planner không nhận được operation_state đúng → route check luôn fail

## Common Issues
- `route_available = False` → kiểm tra GPS accuracy < 2m, map coverage, operation_state
- OSMnx cần internet lần đầu load map → sau đó cache local
- Nếu KDTree None → graph chưa load xong, cần đợi hoặc restart node
