# Lane Keep Assist

Camera-based lane detection → lateral servo command. Node phụ trợ cho AI navigation.

## Node: `lateral_servo_node` (Python)

**File:** `lane_keep_assist/scripts/` (lateral servo)

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="sub">SUB</span> | `/camera_front/camera/image_raw/compressed` | CompressedImage |
| <span class="sub">SUB</span> | `/map_status` | MapStatus |
| <span class="sub">SUB</span> | `/lka_enable` | Bool |
| <span class="pub">PUB</span> | `/lane_follow_cmd_raw` | LaneFollowing |
| <span class="pub">PUB</span> | `/lateral_servo_cmd` | Twist |
| <span class="pub">PUB</span> | `/lateral_servo_status` | String |

### lka_fusion_node
Fuse output từ LKA và AI model:
- Sub: `/lane_follow_cmd_raw` (LKA), `/lateral_servo_correction` (AI correction)
- Pub: `/lane_follow_cmd` (fused output → DSM)

## Debug
```bash
ros2 topic echo /lane_follow_cmd_raw
ros2 topic echo /lane_follow_cmd      # fused output
ros2 topic echo /lateral_servo_status
ros2 topic pub /lka_enable std_msgs/msg/Bool "{data: true}" --once
```
