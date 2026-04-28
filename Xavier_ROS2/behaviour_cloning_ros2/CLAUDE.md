# behaviour_cloning_ros2

AI inference node — chạy ONNX model (Behaviour Cloning) từ camera + routed map → điều khiển robot.

## Node: `ai_model_node` / `ai_model_multi_bgr` | Language: Python
**Files:** `scripts/ai_model_multi_bgr.py` (multi-cam), `scripts/ai_model_no_map.py` (fallback)

## Topics
| Dir | Topic | Type | Notes |
|-----|-------|------|-------|
| SUB | `/camera_front/camera/image_raw/compressed` | CompressedImage | Camera RTSP từ gscam |
| SUB | `/routed_map` | Image | 160×160 map từ route_planning |
| SUB | `/map_status` | MapStatus | Route availability |
| SUB | `/odom` | Odometry | Wheel odometry |
| SUB | `/motion_stt` | MotionStatus | Motion state feedback |
| SUB | `/robot_status` | RobotStatus | Robot health status |
| SUB | `/robot_offset` | Float32 | Manual steering offset |
| SUB | `/drive_state` | DriveState | (legacy) drive mode |
| PUB | `/lane_follow_cmd` | LaneFollowing | **Output**: angular+linear vel |

## Model
```
Path: install/behaviour_cloning_ros2/share/behaviour_cloning_ros2/models/
Name: bulldog_sumtn_adaptive_full_ocp_pnk_v4_v8_256_e77_a100_bgr.onnx
TRT cache: trt_cache/ (Jetson TensorRT, faster inference)

Input 1 (camera): [1, 3, 256, 256] float32
  → resize 256×256, normalize ImageNet BGR
  → mean=[0.485*255, 0.456*255, 0.406*255]
  → std_inv=[1/(0.229*255), ...]

Input 2 (routed map): [1, 3, 128, 128] float32
  → crop center 128×128 from 160×160
  → normalize: /255.0, (x - MAP_MEAN) / MAP_STD
  → MAP_MEAN=[0.485, 0.456, 0.406], MAP_STD=[0.229, 0.224, 0.225]

Output: [AV, LV] — angular velocity, linear velocity
```

## Performance Config (đầu file)
```python
os.environ['OMP_NUM_THREADS'] = '1'
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['MKL_NUM_THREADS'] = '1'
```

## Multi-camera Mode (ai_model_multi_bgr.py)
Hỗ trợ 4 camera: front, left, right, back. Config trong `config/ai_model.yaml`.

## Common Issues
- Nếu model không load được → check TRT cache version (rebuild khi Jetpack thay đổi)
- `route_available` trong LaneFollowing = False khi `/map_status` báo không có route
- AI publish rate phải > 5Hz (MIN_AI_FREQ) để DSM không switch về HOLD
- BGR vs RGB: model train với BGR, đừng convert sang RGB trước khi đưa vào model
- Diagnostic script: `diagnose_ai.py` ở root workspace

## Diagnostic Tool
```bash
# Trong container
python3 /bulldog01_ros2_ws/src/diagnose_ai.py
# Outputs: /tmp/diag_camera_frame.jpg, /tmp/diag_routed_map.jpg
```
