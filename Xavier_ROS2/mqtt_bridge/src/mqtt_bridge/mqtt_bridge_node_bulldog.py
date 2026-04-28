#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
"""
ROS2 MQTT Bridge Node Alaska
Converts MQTT messages to/from ROS2 topics with unique device identification
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import yaml
import socket
import getpass
import signal
import sys
import time
import threading

import paho.mqtt.client as mqtt
import json
import msgpack

# Import from mqtt_bridge package
import sys
import os
# Add src directory to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from mqtt_bridge.bridge import create_bridge
from mqtt_bridge.mqtt_client import default_mqtt_client_factory
from mqtt_bridge.util import lookup_object


def json_dumps(obj):
    """JSON serializer"""
    return json.dumps(obj, default=str)


def json_loads(data):
    """JSON deserializer"""
    if isinstance(data, bytes):
        data = data.decode('utf-8')
    return json.loads(data)


def msgpack_dumps(obj):
    """MessagePack serializer"""
    return msgpack.packb(obj, use_bin_type=True)


def msgpack_loads(data):
    """MessagePack deserializer"""
    return msgpack.unpackb(data, raw=False)


def get_mac_id():
    """Get MAC ID from eth0"""
    try:
        with open('/sys/class/net/eth0/address', 'r') as file:
            mac_id = file.read().replace(':', '').replace('\n', '')[-6:]
            return mac_id
    except:
        return "000000"


def get_user_name():
    """Get current user name"""
    import getpass
    return getpass.getuser()


class MqttBridgeNodeAlaska(Node):
    """ROS2 MQTT Bridge Node with Alaska configuration"""
    
    def __init__(self):
        super().__init__('mqtt_bridge_node_alaska')
        
        # Get unique ID - use fixed ID with _ros2 suffix to differentiate from ROS1
        # self.mac_id = get_mac_id()  # Original: uses last 6 chars of MAC
        self.mac_id = "5f899b_ros2"   # Fixed ID matching Web configuration
        self.user_name = "bulldog01"  # Fixed name instead of system username
        
        # MQTT callback registry
        self._mqtt_callbacks = {}
        
        self.get_logger().info(f"Starting MQTT Bridge with ID: {self.user_name}_{self.mac_id}")
        
        # Load parameters (no need to declare explicitly, launch file handles it)
        self.load_parameters()
        
        # Create MQTT client
        self.create_mqtt_client()
        
        # Connect to MQTT FIRST
        self.connect_mqtt()
        
        # Wait a bit for connection to establish
        time.sleep(0.5)
        
        # Configure bridges AFTER connection
        self.bridges = []
        self.configure_bridges()
        
        # Setup shutdown handler
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)
        
        self.get_logger().info("MQTT Bridge Node Alaska initialized successfully")
    
    def load_parameters(self):
        """Load parameters from ROS2 parameter server"""
        # Try to get all parameters at once
        try:
            # Declare parameters with defaults first
            self.declare_parameter('mqtt.client.protocol', 4)
            self.declare_parameter('mqtt.account.username', 'alphaasimov2024')
            self.declare_parameter('mqtt.account.password', 'gvB3DtGfus6U')
            self.declare_parameter('mqtt.connection.host', '103.81.84.43')
            self.declare_parameter('mqtt.connection.port', 1883)
            self.declare_parameter('mqtt.connection.keepalive', 60)
            self.declare_parameter('private_path', 'device/001')
            self.declare_parameter('serializer', 'msgpack:dumps')
            self.declare_parameter('deserializer', 'msgpack:loads')
            
            # Build params dict from declared parameters
            params_dict = {}
            mqtt_dict = {
                'client': {'protocol': self.get_parameter('mqtt.client.protocol').value},
                'account': {
                    'username': self.get_parameter('mqtt.account.username').value,
                    'password': self.get_parameter('mqtt.account.password').value
                },
                'connection': {
                    'host': self.get_parameter('mqtt.connection.host').value,
                    'port': self.get_parameter('mqtt.connection.port').value,
                    'keepalive': self.get_parameter('mqtt.connection.keepalive').value
                }
            }
            params_dict['mqtt'] = mqtt_dict
            params_dict['private_path'] = self.get_parameter('private_path').value
            params_dict['serializer'] = self.get_parameter('serializer').value
            params_dict['deserializer'] = self.get_parameter('deserializer').value
            
            # Extract MQTT parameters
            mqtt_dict = params_dict.get('mqtt', {})
            self.mqtt_params = {
                'client': mqtt_dict.get('client', {'protocol': 4}),
                'account': mqtt_dict.get('account', {
                    'username': 'alphaasimov2024',
                    'password': 'gvB3DtGfus6U'
                }),
                'connection': mqtt_dict.get('connection', {
                    'host': '103.81.84.43',
                    'port': 1883,
                    'keepalive': 60
                })
            }
            
            self.mqtt_private_path = params_dict.get('private_path', '')
            
            # Serialization
            serializer_name = params_dict.get('serializer', 'msgpack:dumps')
            deserializer_name = params_dict.get('deserializer', 'msgpack:loads')
            
            # Create serializers
            if serializer_name == 'json:dumps':
                self.serializer = json_dumps
            elif serializer_name == 'msgpack:dumps':
                self.serializer = msgpack_dumps
            else:
                self.serializer = lookup_object(serializer_name)
            
            if deserializer_name == 'json:loads':
                self.deserializer = json_loads
            elif deserializer_name == 'msgpack:loads':
                self.deserializer = msgpack_loads
            else:
                self.deserializer = lookup_object(deserializer_name)
            
            # Bridge configuration
            self.bridge_params = params_dict.get('bridge', [])
            
        except Exception as e:
            self.get_logger().error(f"Failed to load parameters: {e}")
            # Use defaults
            self.mqtt_params = {
                'client': {'protocol': 4},
                'account': {
                    'username': 'alphaasimov2024',
                    'password': 'gvB3DtGfus6U'
                },
                'connection': {
                    'host': '103.81.84.43',
                    'port': 1883,
                    'keepalive': 60
                }
            }
            self.mqtt_private_path = ''
            self.serializer = msgpack_dumps
            self.deserializer = msgpack_loads
            self.bridge_params = []
        
        # Private path extractor - set to identity function to not add device/001 prefix
        self.private_path_extractor = lambda x: x
    
    def create_mqtt_client(self):
        """Create MQTT client"""
        self.mqtt_client = default_mqtt_client_factory(self.mqtt_params)
        
        # Set client ID with unique identifier
        client_id = f"{self.user_name}_{self.mac_id}"
        self.mqtt_client._client_id = client_id.encode('utf-8')
        
        # Dictionary to store topic -> callback mapping for routing
        self.mqtt_topic_callbacks = {}
        
        # Set callbacks
        self.mqtt_client.on_connect = self._on_connect
        self.mqtt_client.on_disconnect = self._on_disconnect
        self.mqtt_client.on_message = self._on_message_router
    
    def configure_bridges(self):
        """Configure bridge instances - exactly like ROS1"""
        # Default bridge configuration
        default_bridges = [
            # RECEIVE FROM SERVER
            {
                'factory': 'mqtt_bridge.bridge:MqttToRosBridge',
                'msg_type': 'cargobot_msgs.msg:ServerCommand',
                'topic_from': 'server_cmd',
                'topic_to': '/server_cmd'
            },
            {
                'factory': 'mqtt_bridge.bridge:MqttToRosBridge',
                'msg_type': 'cargobot_msgs.msg:JoystickControl',
                'topic_from': 'joystick_control',
                'topic_to': '/joystick_control'
            },
            # SEND TO SERVER
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'cargobot_msgs.msg:RobotStatus',
                'topic_from': '/robot_status',
                'topic_to': 'robot_status',
                'queue_size': 1,
                'will': {
                    'payload': {
                        'robot_name': f'{self.user_name}_{self.mac_id}',
                        'version_name': 'v3',
                        'status': 0
                    },
                    'qos': 0,
                    'retain': True
                }
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'sensor_msgs.msg:Image',
                'topic_from': '/routed_map',
                'topic_to': 'routed_map',
                'queue_size': 1,
                'frequency': 1
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'cargobot_msgs.msg:GlobalPath',
                'topic_from': '/global_path_gps',
                'topic_to': 'global_path_gps',
                'queue_size': 1,
                'frequency': 1
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'cargobot_msgs.msg:Safety',
                'topic_from': '/safety_limit_speed',
                'topic_to': 'safety',
                'queue_size': 1,
                'frequency': 10
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'cargobot_msgs.msg:LaneFollowing',
                'topic_from': '/lane_follow_cmd',
                'topic_to': 'lane_follow_cmd',
                'queue_size': 1,
                'frequency': 1
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'sensor_msgs.msg:LaserScan',
                'topic_from': '/scan_multi',
                'topic_to': 'scan_multi',
                'queue_size': 1,
                'frequency': 10
            }
        ]
        
        # Use parameter bridges if available, otherwise use defaults
        bridge_configs = self.bridge_params if self.bridge_params else default_bridges
        
        for bridge_config in bridge_configs:
            try:
                # Make a copy to avoid modifying the original
                config = dict(bridge_config)
                
                # Modify topic names with unique ID - EXACTLY LIKE ROS1
                if config['factory'] == 'mqtt_bridge.bridge:RosToMqttBridge':
                    original_topic = config['topic_to']
                    config['topic_to'] = f"{self.user_name}_{self.mac_id}/r2s/{original_topic}"
                    
                elif config['factory'] == 'mqtt_bridge.bridge:MqttToRosBridge':
                    original_topic = config['topic_from']
                    config['topic_from'] = f"{self.user_name}_{self.mac_id}/s2r/{original_topic}"
                
                # Convert frequency from string to int if needed
                if 'frequency' in config and isinstance(config['frequency'], str):
                    config['frequency'] = int(config['frequency'])
                
                # Handle will message for RobotStatus
                if 'will' in config and 'payload' in config['will']:
                    will_payload = config['will']['payload']
                    if isinstance(will_payload, dict):
                        # Update robot_name in will message
                        if 'robot_name' not in will_payload or 'bulldog' in will_payload.get('robot_name', ''):
                            will_payload['robot_name'] = f'{self.user_name}_{self.mac_id}'
                
                # Create bridge
                bridge = create_bridge(
                    node=self,
                    mqtt_client=self.mqtt_client,
                    serializer=self.serializer,
                    deserializer=self.deserializer,
                    private_path_extractor=self.private_path_extractor,
                    **config
                )
                self.bridges.append(bridge)
                
            except Exception as e:
                self.get_logger().error(f"Failed to create bridge {bridge_config}: {e}")
                import traceback
                self.get_logger().error(traceback.format_exc())
    
    def connect_mqtt(self):
        """Connect to MQTT broker"""
        try:
            conn_params = self.mqtt_params['connection']
            self.mqtt_client.connect(**conn_params)
            self.mqtt_client.loop_start()
            self.get_logger().info(f"Connecting to MQTT broker at {conn_params['host']}:{conn_params['port']}")
        except socket.error as e:
            self.get_logger().error(f"Failed to connect to MQTT broker: {e}")
            raise
    
    def _on_connect(self, client, userdata, flags, rc):
        """MQTT connection callback"""
        if rc == 0:
            self.get_logger().info("MQTT Bridge connected successfully")
        else:
            self.get_logger().error(f"Failed to connect to MQTT broker with code {rc}")
    
    def _on_disconnect(self, client, userdata, rc):
        """MQTT disconnection callback"""
        if rc != 0:
            self.get_logger().warning("Unexpected MQTT disconnection")
    
    def _on_message_router(self, client, userdata, msg):
        """Route MQTT messages to appropriate bridge callbacks"""
        # Removed verbose logging to reduce CPU and terminal spam
        if msg.topic in self.mqtt_topic_callbacks:
            callback = self.mqtt_topic_callbacks[msg.topic]
            callback(client, userdata, msg)
    
    def register_mqtt_callback(self, topic, callback):
        """Register a callback for a specific MQTT topic"""
        self.mqtt_topic_callbacks[topic] = callback
    
    def signal_handler(self, sig, frame):
        """Handle shutdown signals"""
        self.get_logger().info("Received shutdown signal")
        self.shutdown()
    
    def shutdown(self):
        """Shutdown the node"""
        self.get_logger().info("Shutting down MQTT Bridge Node Alaska")
        
        # Publish will messages for RosToMqttBridge instances
        for bridge in self.bridges:
            if hasattr(bridge, 'publish_will_message'):
                bridge.publish_will_message()
        
        # Disconnect MQTT
        if hasattr(self, 'mqtt_client'):
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()
        
        # Shutdown ROS2 node
        self.destroy_node()


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        node = MqttBridgeNodeAlaska()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
