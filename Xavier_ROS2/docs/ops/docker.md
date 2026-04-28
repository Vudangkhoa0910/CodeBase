# Docker Setup

## Container Architecture

```mermaid
graph TD
    subgraph Jetson["Jetson Xavier NX (Host)"]
        HW[Hardware<br/>/dev/can0<br/>/dev/ttySENSOR_HUB<br/>USB GPS]
        
        subgraph C1["Container: bulldog01_ros2 (--network=host)"]
            ROS[ROS2 Humble<br/>All main nodes]
        end
        
        subgraph C2["Container: gscam_front (--network=host)"]
            CAM[gscam node<br/>RTSP → CompressedImage]
        end
        
        HW --> C1
        C2 -->|DDS Topics| C1
    end
    
    WEB[Web Server] -->|MQTT 4G/WiFi| C1
```

## Volume Mount

```
Host:      /home/khoavd/docker_volume/bulldog01_ros2_ws/
               ↕ (volume mount)
Container: /bulldog01_ros2_ws/
```

Sửa code trên host → thay đổi ngay trong container (symlink-install).

## Commands

```bash
# Khởi động container (nếu stopped)
docker start bulldog01_ros2

# Vào container
docker exec -it bulldog01_ros2 bash

# Restart
docker restart bulldog01_ros2

# Xem logs
docker logs bulldog01_ros2 -f

# Xem containers đang chạy
docker ps

# gscam container
cd Xavier_ROS2/gscam
./docker/run_gscam.sh up     # start
./docker/run_gscam.sh down   # stop
./docker/run_gscam.sh logs   # follow logs
```

## Auto-start

Container tự start khi Jetson boot (cấu hình Docker restart policy).
Start script: `./start.sh` → `ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py`
