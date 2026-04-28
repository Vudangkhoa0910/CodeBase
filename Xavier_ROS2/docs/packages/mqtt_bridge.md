# MQTT Bridge

Web server ↔ ROS2 bidirectional bridge qua MQTT over 4G/WiFi.

## Architecture

```mermaid
graph LR
    WEB[Web Server] -->|MQTT publish<br/>s2r topic| BROKER[MQTT Broker<br/>103.81.84.43:1883]
    BROKER -->|subscribe| BRIDGE[mqtt_bridge_node.py]
    BRIDGE -->|/server_cmd| RP[route_planning]
    BRIDGE -->|/server_cmd| OP[operation_mode]

    MC[robot_management<br/>/robot_status] -->|subscribe| BRIDGE2[mqtt_bridge_node.py]
    BRIDGE2 -->|MQTT publish<br/>r2s topic| BROKER
    BROKER --> WEB
```

---

## Node: `mqtt_bridge_node` (Python)

**File:** `mqtt_bridge/scripts/mqtt_bridge_node.py`

### MQTT Topics
| Direction | MQTT Topic | ROS2 Topic |
|-----------|------------|------------|
| Server → Robot | `bulldog01_5f899b_ros2/s2r/server_cmd` | `/server_cmd` |
| Robot → Server | `bulldog01_5f899b_ros2/r2s/robot_status` | `/robot_status` |

### Robot Identity
```yaml
Robot ID:  bulldog01_5f899b_ros2
MAC suffix: 5f899b  # hardcoded, không tự detect
Broker:    103.81.84.43:1883
```

### ServerCommand message
```
operation_mode:   int  (0=DEACTIVATE, 1=CRUISE, 2=DEVELOPER, 3=DELIVERY)
server_cmd_state: int  (1=CANCEL, 2=START)
emb_map:          string  (map filename)
store_location:   Point (lat, lon, 0)
waypoints_lat:    float64[]
waypoints_lon:    float64[]
speed_limit:      float32
```

---

## Debug
```bash
# Kiểm tra MQTT connection
ros2 topic echo /server_cmd

# Kiểm tra robot status được publish
ros2 topic echo /robot_status

# Test gửi server command thủ công
ros2 topic pub /server_cmd cargobot_msgs/msg/ServerCommand \
  "{operation_mode: 1, server_cmd_state: 2}" --once
```
