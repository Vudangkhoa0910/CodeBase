# 🗺️ ROUTE PLANNING — Chi Tiết

## File chính: `route_planner_v2.py`

```
Path (host):      /home/khoavd/docker_volume/bulldog01_ros2_ws/src/route_planning/scripts/route_planner_v2.py
Path (container): /bulldog01_ros2_ws/src/route_planning/scripts/route_planner_v2.py
Dòng:             ~1323 dòng
```

**Python file → symlink-install → không cần rebuild khi sửa `.py`**

---

## Cấu trúc lớp chính

```python
class OSMPlanner:
    """Quản lý bản đồ OSM và tính toán route"""
    def load_map(map_emb)      # Load .osm file từ package share
    def checkRouteCruise(gps)  # Kiểm tra route từ robot đến store
    def checkRouteDelivery(gps) # Kiểm tra route robot→store + store→customer
    def checkRoute(from, to)   # Core: tính đường trong graph OSM
    def _nearest_node(graph, lon, lat)  # Dùng scipy.spatial.cKDTree

class ImuReceiver:
    """Nhận IMU TL720D data"""
    self.yaw = data.angular_velocity.z  # ← angular_velocity.z (không phải orientation.w)
    self.acc = data.linear_acceleration.x

class GnssReceiver:
    """Nhận GPS data"""
    # Topic: /ekf/gps/filtered (NavSatFix) — SAU EKF
    self.lat = data.latitude
    self.lon = data.longitude

class RoutePlanner (Node):
    """Main node"""
    def server_command_callback(data)  # Nhận ServerCommand, load map
    def cruiseMode()                   # Chế độ cruise: điều hướng waypoints
    def deliveryMode()                 # Chế độ delivery: store → customer
    def navigate()                     # Core navigation loop
    def update_location()              # Dead reckoning từ IMU + odometry
    def calculate_high_cmd_grok()      # Tính góc lái (port từ ROS1)
```

---

## Map Loading

```python
# Path bản đồ OSM (ĐÚNG sau khi fix):
from ament_index_python.packages import get_package_share_directory
pkg_share = get_package_share_directory('route_planning')
FILE_PATH = os.path.join(pkg_share, 'map', map_emb, 'map.osm')

# Cấu trúc thư mục bản đồ:
# /bulldog01_ros2_ws/install/route_planning/share/route_planning/map/
#   └── <map_name>/
#       └── map.osm

# map_emb = server_cmd.emb_map (string tên thư mục bản đồ)
```

## server_command_callback — Logic load map

```python
def server_command_callback(self, data):
    map_emb = data.emb_map   # Tên bản đồ từ server

    # ĐÚNG: map_old chỉ set sau khi load thành công
    if map_emb == "" or map_emb == self.map_old:
        pass  # không load lại
    else:
        # Load map mới
        self.osm_planner.load_map(map_emb)
        # map_old chỉ update SAU KHI LOAD THÀNH CÔNG:
        self.map_old = map_emb  # ← đặt bên trong _load_map() hoặc sau load thành công

    # Set waypoints, store/customer GPS...
```

## checkRouteCruise / checkRouteDelivery

```python
def checkRouteCruise(self, current_gps):
    if not MAP:
        # ĐÚNG: phải log warning, KHÔNG silent return
        print('[WARN] checkRouteCruise: MAP not loaded yet')
        self.route_check = 1
        return 1
    # ... tính route
    route_check_robot_to_store, path = self.checkRoute(current_gps, self.store_gps)
    self.route_check = 1 + int(route_check_robot_to_store > 1)
    return self.route_check

def checkRouteDelivery(self, current_gps):
    if not MAP:
        print('[WARN] checkRouteDelivery: MAP not loaded yet')
        self.route_check = 1
        return 1
    # route_check = 2 chỉ khi CẢ HAI đường đều available
    rc1, path1 = self.checkRoute(current_gps, self.store_gps)
    rc2, path2 = self.checkRoute(self.store_gps, self.customer_gps)
    self.route_check = 1 + int(rc1 > 1 and rc2 > 1)
```

## _nearest_node() — Dùng scipy (KHÔNG phải osmnx)

```python
# BUG CŨ: ox.nearest_nodes() yêu cầu scikit-learn
# FIX ĐÚNG: dùng scipy.spatial.cKDTree

from scipy.spatial import cKDTree

def _nearest_node(graph, lon, lat):
    nodes = list(graph.nodes(data=True))
    coords = [(d['x'], d['y']) for _, d in nodes]
    tree = cKDTree(coords)
    dist, idx = tree.query([lon, lat])
    return nodes[idx][0]   # trả về node ID
```

## update_location() — Dead reckoning

```python
def update_location(self):
    """Cập nhật vị trí: dùng GPS nếu có, ngược lại dùng odometry"""
    if self.gnss.lat is not None and self.gnss.lon is not None:
        # GPS fresh (validate rằng không phải stale)
        self.crr_location = (self.gnss.lat, self.gnss.lon)
        self.last_gps_time = current_time
    elif self.crr_location is not None:
        # Dead reckoning từ odometry
        dt = current_time - self.last_update_time
        self.crr_location = self._update_location_using_odom(self.crr_location, dt)
    # crr_location vẫn None nếu chưa có GPS → các hàm caller phải guard
```

## calculate_high_cmd_grok() — Port từ ROS1

```python
def calculate_high_cmd_grok(self, waypoints, nearest_index):
    """
    Tính lệnh lái cao cấp dựa trên geometry.
    Port trực tiếp từ ROS1 version (không dùng PID).
    Input:  waypoints list, nearest_index (waypoint đang nhắm đến)
    Output: high_cmd (Twist: linear.x + angular.z)
    """
```

## cruiseMode() Guard Pattern

```python
def cruiseMode(self):
    self.update_location()  # Cập nhật GPS/dead reckoning

    if self.crr_location is None:
        print('[WARN] cruiseMode: crr_location not ready, waiting for GPS...')
        return

    cruise_state = self.cruise_state
    if cruise_state == CruiseState.WAITING:
        return
    elif cruise_state == CruiseState.RECEIVED:
        self.osm_planner.checkRouteCruise(self.crr_location)
        # route_check được publish qua /route_planner
    elif cruise_state == CruiseState.ROUTE_AVAILABLE:
        self.navigate()   # Điều hướng waypoints
    # ...
```

---

## Bugs Đã Fix (route_planner_v2.py)

| # | Bug | Fix |
|---|-----|-----|
| 1 | Map path hardcoded `~/robot_ws/src/dev/map_osm/` | `get_package_share_directory('route_planning')` |
| 2 | `ox.nearest_nodes()` cần scikit-learn → crash | `scipy.spatial.cKDTree` |
| 3 | GPS topic `/ublox/fix` → wrong topic | `/ekf/gps/filtered` |
| 4 | `ImuReceiver.w = data.orientation.w` → sai | `data.angular_velocity.z` |
| 5 | `navigation()` timer tích lũy → drift | Reset timer mỗi loop (port từ ROS1) |
| 6 | `calculate_high_cmd_grok` chưa có | Port từ ROS1 → đã thêm |
| 7 | `update_location()` chưa có | Thêm dead reckoning system |
| 8 | `deliveryMode/cruiseMode` dùng GPS trực tiếp | Đổi sang `crr_location` |
| 9 | `map_old` set kể cả khi `emb_map==""` | Chỉ set sau successful load |
| 10 | `checkRouteCruise: if MAP:` silent return | Explicit warning + `route_check=1` |
| 11 | `crr_location is None` crash | Guard + warning |

---

## Test Route Planning

```bash
# Trong container:
source /bulldog01_ros2_ws/install/setup.bash

# Xem route planner status:
ros2 topic echo /route_planner

# Xem cruise state:
ros2 topic echo /cruise_state

# Xem operation state:
ros2 topic echo /operation_state

# Test gửi server_cmd giả:
ros2 topic pub /server_cmd cargobot_msgs/msg/ServerCommand \
  "operation_mode: 1, server_cmd_state: 2, emb_map: 'ten_ban_do'" --once

# Xem GPS:
ros2 topic echo /ekf/gps/filtered --once

# Xem IMU:
ros2 topic echo /imu/data_raw --once
```
