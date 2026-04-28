# Camera — gscam (RTSP Driver)

GStreamer-based RTSP camera driver. Chạy trong **container riêng** `gscam_front`.

## Container Architecture

```mermaid
graph LR
    CAM[IP Camera<br/>rtsp://192.169.2.123:5005/routecam] -->|RTSP stream| GSCAM
    subgraph gscam_front["Container: gscam_front (--network=host)"]
        GSCAM[gscam node<br/>GStreamer decode]
    end
    GSCAM -->|/camera_front/camera/image_raw/compressed<br/>CompressedImage| AI[behaviour_cloning_ros2]
    GSCAM -->|/camera_front/camera/image_raw/compressed| LKA[lane_keep_assist]
```

---

## Docker Commands
```bash
cd Xavier_ROS2/gscam

# Build image (lần đầu hoặc sau code change)
./docker/run_gscam.sh build

# Start
./docker/run_gscam.sh up

# Stop
./docker/run_gscam.sh down

# Logs
./docker/run_gscam.sh logs

# Shell vào container
./docker/run_gscam.sh shell
```

---

## Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="pub">PUB</span> | `/camera_front/camera/image_raw/compressed` | CompressedImage |
| <span class="pub">PUB</span> | `/camera_front/camera/camera_info` | CameraInfo |

## Camera Config
- **RTSP URL:** `rtsp://192.169.2.123:5005/routecam`
- **Resolution:** 640×480
- **Format:** BGR (OpenCV default)
- **Launch:** `gscam/launch/front_camera.launch.py`

## Debug
```bash
# Kiểm tra camera topics
ros2 topic hz /camera_front/camera/image_raw/compressed

# Check từ host
python3 gscam/camera_check.py
```
