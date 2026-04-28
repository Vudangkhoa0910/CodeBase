# ⚡ QUICK START — Bulldog01 ROS2

> **Đọc file này đầu tiên nếu cần bắt đầu nhanh.**

---

## Context 30 giây

- **Robot**: Bulldog01 — robot giao hàng tự động, ROS2 Humble, Jetson Xavier NX
- **Container**: `bulldog01_ros2` trên host Ubuntu 20.04
- **Host workspace**: `/home/khoavd/docker_volume/bulldog01_ros2_ws/`
- **Container workspace**: `/bulldog01_ros2_ws/`
- **Vấn đề hiện tại**: "Route Unavailable" — robot nhận waypoints từ web server nhưng không di chuyển
- **Root cause đã xác định**: [`cruise_state_manager.cpp`](../bulldog01_ros2_ws/src/robot_management/src/cruise_state_manager.cpp) line ~155 dùng `operation_mode_cmd == 2` cho CRUISE nhưng CRUISE=1

---

## Việc cần làm tiếp theo

### 1. Fix bug quan trọng nhất (C++):

```bash
# Sửa file:
# /home/khoavd/docker_volume/bulldog01_ros2_ws/src/robot_management/src/cruise_state_manager.cpp
# Trong hàm checkNewState():
#   Đổi: if (operation_mode_cmd == 2)  →  if (operation_mode_cmd == 1)
#   Đổi: else if (operation_mode_cmd == 1)  →  else if (operation_mode_cmd == 2)
```

### 2. Rebuild robot_management:

```bash
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && cd /bulldog01_ros2_ws && \
   colcon build --packages-select robot_management && source install/setup.bash"
docker restart bulldog01_ros2
```

### 3. Test:

```bash
docker exec -it bulldog01_ros2 bash
source /bulldog01_ros2_ws/install/setup.bash
ros2 topic echo /cruise_state
# → Phải thấy WAITING(1) → RECEIVED(2) → ROUTE_AVAILABLE(3) khi gửi waypoints
```

---

## Các commands hay dùng

```bash
# Vào container:
docker exec -it bulldog01_ros2 bash && source /bulldog01_ros2_ws/install/setup.bash

# Xem route status:
ros2 topic echo /route_planner

# Xem cruise state:
ros2 topic echo /cruise_state

# Xem logs node:
ros2 node list
docker logs bulldog01_ros2 --tail 50

# Restart:
docker restart bulldog01_ros2
```

---

## Đọc tiếp

Để hiểu đầy đủ, đọc theo thứ tự:
1. [01_MASTER_PROMPT.md](01_MASTER_PROMPT.md) — Project overview
2. [02_ARCHITECTURE.md](02_ARCHITECTURE.md) — Topics, messages, packages
3. [03_STATE_MACHINES.md](03_STATE_MACHINES.md) — State machines
4. [04_ROUTE_PLANNING.md](04_ROUTE_PLANNING.md) — Route planning details
5. [05_PENDING_FIXES.md](05_PENDING_FIXES.md) — **Bugs chưa fix (BẮT BUỘC đọc)**
6. [06_TROUBLESHOOTING.md](06_TROUBLESHOOTING.md) — Debug commands
