# Build Guide

## Prerequisites

CAN và serial phải setup trước khi build/run:
```bash
# Setup CAN (Host Jetson)
sudo ip link set can0 up type can bitrate 1000000

# Verify
ip link show can0
```

## Build trong container

```bash
docker exec -it bulldog01_ros2 bash
cd /bulldog01_ros2_ws

# Full build
colcon build --symlink-install
source install/setup.bash

# Build 1 package
colcon build --packages-select <package_name>
source install/setup.bash

# Build với force reconfigure (khi CMakeLists thay đổi)
colcon build --packages-select <package> --cmake-force-configure

# Build và xem output
colcon build --packages-select <package> --event-handlers console_direct+
```

## Build order (dependencies)

```
1. cargobot_msgs          (messages, cần build trước)
2. cargobot_description   (URDF)
3. Tất cả packages còn lại (parallel)
```

## Sau khi thay đổi Python scripts

Vì dùng `--symlink-install`, không cần rebuild cho Python scripts.
Chỉ cần restart node/launch:
```bash
# Restart container
docker restart bulldog01_ros2
```

## Sau khi thay đổi C++ code

```bash
colcon build --packages-select <cpp_package>
source install/setup.bash
docker restart bulldog01_ros2
```

## Thêm package mới

1. Tạo package trong `src/`
2. Build: `colcon build --packages-select <new_package>`
3. Cập nhật `docs/packages/` và chạy topic map gen:
   ```bash
   python3 scripts/gen_topic_map.py .
   ```
