# MQTT Bridge for ROS2

ROS2 MQTT Bridge package for bidirectional communication between ROS2 topics and MQTT broker.

## Overview

This package provides a bridge between ROS2 topics and MQTT messages, allowing:
- Conversion of ROS2 messages to MQTT messages (ROS2 → MQTT)
- Conversion of MQTT messages to ROS2 messages (MQTT → ROS2)
- Unique device identification using MAC address and username
- Support for both JSON and MessagePack serialization
- Configurable topic mapping and frequency control

## Features

- **Bidirectional Bridge**: Support both ROS2-to-MQTT and MQTT-to-ROS2 communication
- **Unique Device ID**: Automatically generates unique device identifier using MAC address and username
- **Flexible Serialization**: Support for JSON and MessagePack serialization formats
- **Topic Namespacing**: Automatic topic namespacing with unique device ID
- **Will Messages**: Support for MQTT will messages for graceful disconnection
- **Frequency Control**: Configurable publish frequency for each bridge
- **TLS Support**: Optional TLS/SSL encryption for secure MQTT connections

## Installation

### Dependencies

Install required Python packages:

```bash
pip install -r requirements.txt
```

### Building

Build the package in your ROS2 workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select mqtt_bridge
source install/setup.bash
```

## Configuration

Configuration is done through YAML files. The main configuration file is `config/robot_param.yaml`.

### MQTT Connection Configuration

```yaml
mqtt:
  client:
    protocol: 4      # MQTTv311
  account:
    username: "your_username"
    password: "your_password"
  connection:
    host: "broker.example.com"
    port: 1883
    keepalive: 60
  private_path: device/001
```

### Bridge Configuration

```yaml
bridge:
  # MQTT to ROS2 bridge
  - factory: mqtt_bridge.bridge:MqttToRosBridge
    msg_type: std_msgs.msg:String
    topic_from: mqtt_topic
    topic_to: /ros_topic

  # ROS2 to MQTT bridge
  - factory: mqtt_bridge.bridge:RosToMqttBridge
    msg_type: std_msgs.msg:String
    topic_from: /ros_topic
    topic_to: mqtt_topic
    frequency: 1  # Optional: limit publish frequency
```

## Usage

### Basic Launch

Launch the MQTT bridge with default configuration:

```bash
ros2 launch mqtt_bridge mqtt_alaska.launch.py
```

### Launch with Custom Configuration

```bash
ros2 launch mqtt_bridge mqtt_alaska.launch.py config_file:=custom_config.yaml
```

### Launch with TLS

```bash
ros2 launch mqtt_bridge mqtt_alaska.launch.py use_tls:=true
```

### Running Node Directly

```bash
ros2 run mqtt_bridge mqtt_bridge_node_alaska
```

## Topic Namespacing

The bridge automatically adds unique device identification to MQTT topics:

- **ROS2 to MQTT**: `topic` → `{username}_{mac_id}/r2s/topic`
- **MQTT to ROS2**: `{username}_{mac_id}/s2r/topic` → `topic`

Where:
- `username`: Current system username
- `mac_id`: Last 6 characters of MAC address

## Message Types

The bridge supports all standard ROS2 message types including:
- `std_msgs`
- `sensor_msgs`
- `geometry_msgs`
- Custom message packages (e.g., `cargobot_msgs`)

## Serialization

Two serialization formats are supported:

### JSON (Human-readable)
```yaml
serializer: json:dumps
deserializer: json:loads
```

### MessagePack (Binary, more efficient)
```yaml
serializer: msgpack:dumps
deserializer: msgpack:loads
```

## TLS/SSL Configuration

For secure connections, configure TLS in `config/tls_params.yaml`:

```yaml
mqtt:
  tls:
    ca_certs: /path/to/ca-certificates.crt
    certfile: /path/to/client.crt
    keyfile: /path/to/client.key
    cert_reqs: CERT_REQUIRED
    tls_version: PROTOCOL_TLS
    tls_insecure: false
```

## Examples

### Example 1: Simple String Bridge

Bridge ROS2 string messages to MQTT:

```yaml
bridge:
  - factory: mqtt_bridge.bridge:RosToMqttBridge
    msg_type: std_msgs.msg:String
    topic_from: /hello
    topic_to: hello_mqtt
    frequency: 1
```

### Example 2: Sensor Data with Will Message

Bridge robot status with will message for disconnection handling:

```yaml
bridge:
  - factory: mqtt_bridge.bridge:RosToMqttBridge
    msg_type: cargobot_msgs.msg:RobotStatus
    topic_from: /robot_status
    topic_to: robot_status
    will:
      payload:
        robot_name: robot_01
        status: 0
      qos: 0
      retain: true
```

## Troubleshooting

### Common Issues

1. **Import Errors**: Ensure all dependencies are installed and ROS2 workspace is sourced
2. **Connection Failed**: Check MQTT broker hostname, port, and credentials
3. **Message Conversion Errors**: Verify message type specifications are correct

### Logging

Enable debug logging:

```bash
ros2 run mqtt_bridge mqtt_bridge_node_alaska --ros-args --log-level DEBUG
```

## Development

### Package Structure

```
mqtt_bridge/
├── config/
│   ├── robot_param.yaml
│   └── tls_params.yaml
├── launch/
│   └── mqtt_alaska.launch.py
├── mqtt_bridge/
│   ├── __init__.py
│   ├── bridge.py
│   ├── mqtt_client.py
│   ├── mqtt_bridge_node_alaska.py
│   └── util.py
├── package.xml
├── setup.py
└── requirements.txt
```

### Adding New Message Types

1. Add the message package as a dependency in `package.xml`
2. Import the message in your configuration
3. Specify the message type in bridge configuration

## License

MIT License

## Contributors

- KhoaVD - Initial ROS2 port and development

## Docker Testing

### Quick Test Script

For comprehensive testing in Docker environment, use the automated test script:

```bash
# Make script executable
chmod +x /home/xavier/test_mqtt_bridge_docker.sh

# Run comprehensive tests
/home/xavier/test_mqtt_bridge_docker.sh
```

### Manual Docker Testing

#### 1. Setup Environment
```bash
# Enter Docker container
docker exec -it <container_name> bash

# Source ROS2
source /opt/ros/humble/setup.bash

# Navigate to workspace
cd /workspace/ros2_ws
```

#### 2. Install Dependencies
```bash
pip3 install paho-mqtt PyYAML msgpack rosbridge-library
```

#### 3. Build Package
```bash
colcon build --packages-select mqtt_bridge --symlink-install
source install/setup.bash
```

#### 4. Test MQTT Connection
```bash
python3 -c "
import paho.mqtt.client as mqtt
client = mqtt.Client()
client.username_pw_set('alphaasimov2024', 'gvB3DtGfus6U')
client.connect('52.220.146.209', 1883, 60)
print('MQTT connection successful')
client.disconnect()
"
```

#### 5. Test Node Launch
```bash
# Basic test
ros2 run mqtt_bridge mqtt_bridge_node_alaska --ros-args --log-level DEBUG

# Full launch
ros2 launch mqtt_bridge mqtt_alaska.launch.py
```

### Integration Testing

#### Terminal 1: Start Bridge
```bash
ros2 launch mqtt_bridge mqtt_alaska.launch.py
```

#### Terminal 2: Monitor Topics
```bash
ros2 topic list
ros2 topic echo /robot_status
```

#### Terminal 3: Test MQTT
```bash
# Subscribe to MQTT
mosquitto_sub -h 52.220.146.209 -p 1883 -u alphaasimov2024 -P gvB3DtGfus6U -t "xavier_+/r2s/#"

# Publish to MQTT
mosquitto_pub -h 52.220.146.209 -p 1883 -u alphaasimov2024 -P gvB3DtGfus6U -t "xavier_884df7/s2r/server_cmd" -m '{"data": "test"}'
```