# Behaviour Cloning ROS2

Bộ package ROS2 cho hệ thống lái xe tự động dựa trên AI (behaviour cloning) cho robot Bulldog01.

## Tổng quan

Package này chuyển đổi hệ thống behaviour cloning từ ROS1 sang ROS2, hỗ trợ nhiều loại mô hình AI khác nhau để điều khiển robot tự động theo làn đường.

## Cấu trúc Package

```
behaviour_cloning_ros2/
├── behaviour_cloning_ros2/       # Python module
│   ├── __init__.py
│   ├── config.py                 # Cấu hình tập trung
│   ├── image_processing.py       # Xử lý ảnh
│   └── steering_predictor.py     # Lớp dự đoán lái xe
├── config/
│   └── config.yaml               # File cấu hình YAML
├── launch/
│   ├── ai_model.launch.py        # Launch file cho single camera
│   ├── ai_model_multi_bgr.launch.py  # Launch file cho multi-camera
│   └── ai_model_unified.launch.py    # Launch file thống nhất
├── scripts/
│   ├── ai_model_node.py          # Node single camera
│   ├── ai_model_multi_bgr.py     # Node multi-camera BGR
│   └── ai_model_unified.py       # Node thống nhất
├── models/                       # Thư mục chứa model ONNX
├── map/                          # Thư mục chứa map mặc định
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Yêu cầu hệ thống

### Phần cứng
- NVIDIA Jetson Xavier / Xavier NX / Orin
- GPU hỗ trợ CUDA
- Camera (1-4 camera tùy model)

### Phần mềm
- ROS2 Humble/Foxy
- Python 3.8+
- CUDA Toolkit
- TensorRT
- ONNX Runtime với GPU support

### Dependencies

```bash
# ROS2 packages
sudo apt install ros-humble-cv-bridge ros-humble-image-transport

# Python packages
pip3 install numpy opencv-python onnxruntime-gpu pyyaml
```

## Cài đặt

### 1. Build cargobot_msgs_ros2 trước

```bash
cd ~/ros2_ws/src
# Copy cargobot_msgs_ros2 vào src
colcon build --packages-select cargobot_msgs_ros2
source install/setup.bash
```

### 2. Build behaviour_cloning_ros2

```bash
cd ~/ros2_ws/src
# Copy behaviour_cloning_ros2 vào src
colcon build --packages-select behaviour_cloning_ros2
source install/setup.bash
```

### 3. Copy models và files cần thiết

```bash
# Copy model files
cp -r /path/to/models/* ~/ros2_ws/install/behaviour_cloning_ros2/share/behaviour_cloning_ros2/models/

# Copy map files
cp -r /path/to/map/* ~/ros2_ws/install/behaviour_cloning_ros2/share/behaviour_cloning_ros2/map/
```

## Sử dụng

### Launch Multi-Camera BGR Model (khuyến nghị)

```bash
ros2 launch behaviour_cloning_ros2 ai_model_multi_bgr.launch.py
```

Với tham số tùy chỉnh:

```bash
ros2 launch behaviour_cloning_ros2 ai_model_multi_bgr.launch.py \
    model_path:=/path/to/model.onnx \
    total_camera:=3 \
    ai_rate:=40 \
    angular_offset:=0.005
```

### Launch Single Camera Model

```bash
ros2 launch behaviour_cloning_ros2 ai_model.launch.py
```

### Launch Unified Model

```bash
# Standard model
ros2 launch behaviour_cloning_ros2 ai_model_unified.launch.py model_type:=standard

# Multi-camera model
ros2 launch behaviour_cloning_ros2 ai_model_unified.launch.py model_type:=multi_cam_bgr total_camera:=3

# No-map model
ros2 launch behaviour_cloning_ros2 ai_model_unified.launch.py model_type:=no_map
```

## Topics

### Subscribed Topics

| Topic | Type | Mô tả |
|-------|------|-------|
| `/camera_front/camera/image_raw/compressed` | sensor_msgs/CompressedImage | Ảnh camera trước |
| `/camera_left/camera/image_raw/compressed` | sensor_msgs/CompressedImage | Ảnh camera trái |
| `/camera_right/camera/image_raw/compressed` | sensor_msgs/CompressedImage | Ảnh camera phải |
| `/camera_back/camera/image_raw/compressed` | sensor_msgs/CompressedImage | Ảnh camera sau |
| `/routed_map` | sensor_msgs/Image | Bản đồ đường đi |
| `/drive_state` | cargobot_msgs_ros2/DriveState | Trạng thái lái xe |
| `/map_status` | cargobot_msgs_ros2/MapStatus | Trạng thái bản đồ |
| `/odom` | nav_msgs/Odometry | Odometry |
| `/motion_stt` | cargobot_msgs_ros2/MotionStatus | Trạng thái chuyển động |
| `/robot_status` | cargobot_msgs_ros2/RobotStatus | Trạng thái robot |
| `/robot_offset` | std_msgs/Float32 | Offset góc lái |

### Published Topics

| Topic | Type | Mô tả |
|-------|------|-------|
| `/lane_follow_cmd` | cargobot_msgs_ros2/LaneFollowing | Lệnh điều khiển lái xe |

## Cấu hình

Chỉnh sửa file `config/config.yaml` để thay đổi cấu hình:

```yaml
# Đường dẫn model
model_paths:
  standard: "models/bulldog_sumtn_adaptive_full_ocp_pnk_v4_v1_256_e87_a100_bgr.onnx"

# Tham số xử lý ảnh
image_processing:
  resize_dim: [256, 256]
  use_bgr: true

# Tham số hệ thống
system:
  ai_rate: 40
  angular_offset: 0.005
  total_camera: 3

# Cấu hình ONNX
onnx_config:
  tensorrt_options:
    trt_fp16_enable: true
    trt_engine_cache_enable: true
```

## Các loại Model hỗ trợ

1. **standard**: Model đơn camera với bản đồ đường đi
2. **no_map**: Model đơn camera không cần bản đồ
3. **multi_cam**: Model đa camera (RGB)
4. **multi_cam_bgr**: Model đa camera (BGR) - khuyến nghị
5. **high_cmd**: Model với lệnh điều hướng cao cấp

## Lưu ý cho NVIDIA Jetson

### Tối ưu hóa TensorRT

Khi chạy lần đầu, TensorRT sẽ tạo engine cache (mất vài phút). Sau đó các lần chạy sau sẽ nhanh hơn.

### Quản lý bộ nhớ

```bash
# Kiểm tra bộ nhớ GPU
tegrastats

# Tăng swap nếu cần
sudo fallocate -l 8G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
```

### Power mode

```bash
# Đặt power mode MAX cho hiệu năng tốt nhất
sudo nvpmodel -m 0
sudo jetson_clocks
```

## Troubleshooting

### Lỗi ONNX Runtime

```bash
# Cài đặt lại ONNX Runtime GPU
pip3 uninstall onnxruntime onnxruntime-gpu
pip3 install onnxruntime-gpu
```

### Lỗi không tìm thấy model

Kiểm tra đường dẫn model trong config hoặc truyền qua launch argument:

```bash
ros2 launch behaviour_cloning_ros2 ai_model_multi_bgr.launch.py \
    model_path:=/absolute/path/to/model.onnx
```

### FPS thấp

1. Kiểm tra TensorRT engine đã được tạo chưa
2. Giảm `ai_rate` trong config
3. Kiểm tra power mode của Jetson

## License

MIT License

## Authors

- alaska03
- Team Bulldog01
