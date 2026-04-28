# AI Navigation (behaviour_cloning_ros2)

ONNX Behaviour Cloning model — inference từ camera + routed map → steering command.

## AI Pipeline

```mermaid
graph LR
    subgraph Inputs
        CAM[Camera RTSP<br/>640×480 BGR<br/>CompressedImage]
        MAP[Routed Map<br/>160×160 BGR<br/>Image]
        ODOM[/odom<br/>Odometry]
        OFFSET[/robot_offset<br/>Float32]
    end

    subgraph AI["behaviour_cloning_ros2 (ONNX TRT)"]
        PP1[Preprocess Camera<br/>resize 256×256<br/>normalize ImageNet BGR]
        PP2[Preprocess Map<br/>crop 128×128 center<br/>normalize]
        MODEL[ONNX Model<br/>bulldog_sumtn_adaptive<br/>_full_ocp_pnk_v4_v8_256_e77]
        OUT[Output<br/>AV, LV]
        PP1 --> MODEL
        PP2 --> MODEL
        MODEL --> OUT
    end

    CAM --> PP1
    MAP --> PP2
    OUT -->|/lane_follow_cmd<br/>angular_vel, linear_vel| DSM[drive_source_manager]
    ODOM --> AI
    OFFSET --> AI
```

---

## Node: `ai_model_multi_bgr` (Python)

**Files:**
- `behaviour_cloning_ros2/scripts/ai_model_multi_bgr.py` — Multi-camera (production)
- `behaviour_cloning_ros2/scripts/ai_model_no_map.py` — Fallback không cần map

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="sub">SUB</span> | `/camera_front/camera/image_raw/compressed` | CompressedImage |
| <span class="sub">SUB</span> | `/routed_map` | Image |
| <span class="sub">SUB</span> | `/map_status` | MapStatus |
| <span class="sub">SUB</span> | `/odom` | Odometry |
| <span class="sub">SUB</span> | `/motion_stt` | MotionStatus |
| <span class="sub">SUB</span> | `/robot_status` | RobotStatus |
| <span class="sub">SUB</span> | `/robot_offset` | Float32 |
| <span class="sub">SUB</span> | `/drive_state` (legacy) | DriveState |
| <span class="pub">PUB</span> | `/lane_follow_cmd` | LaneFollowing |

---

## Model Info

| Property | Value |
|----------|-------|
| Format | ONNX (+ TensorRT cache) |
| Input 1 (camera) | `[1, 3, 256, 256]` float32, BGR |
| Input 2 (map) | `[1, 3, 128, 128]` float32 |
| Output | `[AV, LV]` — angular vel, linear vel |
| TRT cache | `trt_cache/` (rebuild khi đổi Jetpack) |

### Preprocessing Camera
```python
IMG_MEAN    = [0.485*255, 0.456*255, 0.406*255]  # ImageNet BGR
IMG_STD_INV = [1/(0.229*255), 1/(0.224*255), 1/(0.225*255)]

frame = cv2.resize(frame, (256, 256))          # resize
frame = (frame.astype(float32) - IMG_MEAN) * IMG_STD_INV  # normalize
# KHÔNG convert BGR→RGB — model train với BGR
```

### Preprocessing Map
```python
MAP_MEAN = [0.485, 0.456, 0.406]
MAP_STD  = [0.229, 0.224, 0.225]

crop = routed_map[16:144, 16:144]  # crop 128×128 từ center của 160×160
crop = (crop.astype(float32)/255.0 - MAP_MEAN) / MAP_STD
```

!!! warning "BGR không phải RGB"
    Model được train với BGR (OpenCV default). **Không** convert sang RGB trước khi đưa vào model.
    Lỗi phổ biến: `cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)` trước preprocess → steering sai.

---

## Performance

```python
# LUÔN đặt đầu file — tránh thread contention trên Jetson
os.environ['OMP_NUM_THREADS']     = '1'
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['MKL_NUM_THREADS']     = '1'
```

---

## Diagnostic Tool

```bash
# Chạy trong container để test AI pipeline end-to-end
python3 /bulldog01_ros2_ws/src/diagnose_ai.py

# Output:
# /tmp/diag_camera_frame.jpg   — raw camera frame
# /tmp/diag_routed_map.jpg     — routed map
# Model raw output [AV, LV] in terminal
```

---

## Debug
```bash
# Kiểm tra AI publish rate (cần > 5Hz để DSM không switch HOLD)
ros2 topic hz /lane_follow_cmd

# Xem AI output
ros2 topic echo /lane_follow_cmd

# Kiểm tra map available
ros2 topic echo /map_status

# Kiểm tra routed map publishing
ros2 topic hz /routed_map
```
