# Docker Setup for ROS2 Humble Behaviour Cloning

Hướng dẫn cài đặt và chạy ROS2 Humble trong Docker với NVIDIA GPU support.

## Yêu cầu hệ thống

- Ubuntu 20.04/22.04/24.04 hoặc các distro Linux khác
- NVIDIA GPU (GTX 1060+, RTX series, etc.)
- NVIDIA Driver >= 470
- Docker >= 20.10
- NVIDIA Container Toolkit

## Cài đặt nhanh

### 1. Setup Docker và NVIDIA Container Toolkit

```bash
cd docker/
chmod +x *.sh
./setup_docker_nvidia.sh
```

Script này sẽ tự động:
- Cài đặt Docker (nếu chưa có)
- Cài đặt NVIDIA Driver (nếu chưa có)
- Cài đặt NVIDIA Container Toolkit
- Cấu hình Docker để sử dụng GPU

### 2. Build Docker Image

```bash
./build_docker.sh
```

Hoặc build không cache:
```bash
./build_docker.sh --no-cache
```

### 3. Chạy Container

```bash
./run_docker.sh
```

### 4. Build ROS2 Packages (trong container)

```bash
# Sau khi vào container
./build_and_test.sh
```

## Sử dụng Docker Compose

### Chạy development container

```bash
docker-compose up -d ros2-dev
docker-compose exec ros2-dev bash
```

### Dừng container

```bash
docker-compose down
```

## Cấu trúc thư mục

```
docker/
├── Dockerfile              # Định nghĩa image
├── docker-compose.yml      # Docker Compose config
├── docker-entrypoint.sh    # Entry point script
├── build_docker.sh         # Script build image
├── run_docker.sh           # Script chạy container
├── build_and_test.sh       # Script build & test trong container
├── setup_docker_nvidia.sh  # Script cài đặt Docker + NVIDIA
├── data/                   # Thư mục dữ liệu (mount)
├── tensorrt_cache/         # Cache TensorRT (mount)
└── README.md               # File này
```

## Mounted Volumes

| Host Path | Container Path | Mô tả |
|-----------|---------------|-------|
| `../` | `/ros2_ws/src/behaviour_cloning_ros2` | Source code |
| `../../cargobot_msgs_ros2` | `/ros2_ws/src/cargobot_msgs_ros2` | Custom messages |
| `../../behaviour_cloning/models` | `/ros2_ws/src/behaviour_cloning_ros2/models` | ONNX Models |
| `./data` | `/ros2_ws/data` | Data directory |
| `./tensorrt_cache` | `/root/.cache/tensorrt` | TensorRT cache |

## Chạy AI Model

Sau khi build packages trong container:

```bash
# Chạy multi-camera model
ros2 launch behaviour_cloning_ros2 ai_model_multi_bgr.launch.py

# Hoặc unified model
ros2 launch behaviour_cloning_ros2 ai_model_unified.launch.py model_type:=multi_cam_bgr total_camera:=3

# Hoặc single camera
ros2 launch behaviour_cloning_ros2 ai_model.launch.py
```

## ROS2 Communication với Host

Container sử dụng `network_mode: host` nên có thể giao tiếp ROS2 với các node khác trên cùng network.

```bash
# Kiểm tra topics
ros2 topic list

# Echo topic
ros2 topic echo /lane_follow_cmd
```

## Troubleshooting

### Lỗi "Permission denied" khi chạy Docker

```bash
sudo usermod -aG docker $USER
# Log out và log back in
```

### Lỗi GPU không được nhận

```bash
# Kiểm tra NVIDIA driver
nvidia-smi

# Kiểm tra NVIDIA Container Toolkit
docker run --rm --gpus all nvidia/cuda:11.8.0-base-ubuntu22.04 nvidia-smi
```

### Lỗi X11 display

```bash
xhost +local:docker
```

### Build lại image từ đầu

```bash
./build_docker.sh --no-cache
```

## Tài nguyên

- [ROS2 Humble Documentation](https://docs.ros.org/en/humble/)
- [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/overview.html)
- [Docker Documentation](https://docs.docker.com/)
