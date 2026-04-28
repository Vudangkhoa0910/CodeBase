#!/usr/bin/env python3
# -*- coding: utf-8 -*-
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

from .bridge import create_bridge, json_dumps, json_loads, msgpack_dumps, msgpack_loads
from .mqtt_client import default_mqtt_client_factory, get_mac_id, get_user_name, create_private_path_extractor
from .util import lookup_object


class MqttBridgeNodeAlaska(Node):
    """ROS2 MQTT Bridge Node with Alaska configuration"""
    
    def __init__(self):
        super().__init__('mqtt_bridge_node_alaska')
        
        # Get unique ID
        self.mac_id = get_mac_id()
        self.user_name = get_user_name()
        
        self.get_logger().info(f"Starting MQTT Bridge with ID: {self.user_name}_{self.mac_id}")
        
        # Load parameters
        self.declare_parameters()
        self.load_parameters()
        
        # Create MQTT client
        self.create_mqtt_client()
        
        # Configure bridges
        self.bridges = []
        self.configure_bridges()
        
        # Connect to MQTT
        self.connect_mqtt()
        
        # Setup shutdown handler
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)
        
        self.get_logger().info("MQTT Bridge Node Alaska initialized successfully")
    
    def declare_parameters(self):
        """Declare ROS2 parameters"""
        # MQTT connection parameters
        self.declare_parameter('mqtt.client.protocol', 4)  # MQTTv311
        self.declare_parameter('mqtt.account.username', 'alphaasimov2024')
        self.declare_parameter('mqtt.account.password', 'gvB3DtGfus6U')
        self.declare_parameter('mqtt.connection.host', '52.220.146.209')
        self.declare_parameter('mqtt.connection.port', 1883)
        self.declare_parameter('mqtt.connection.keepalive', 60)
        self.declare_parameter('mqtt.private_path', '')
        
        # Serialization parameters
        self.declare_parameter('serializer', 'msgpack:dumps')
        self.declare_parameter('deserializer', 'msgpack:loads')
        
        # Bridge configuration
        self.declare_parameter('bridge', [])
    
    def load_parameters(self):
        """Load parameters from ROS2 parameter server"""
        # MQTT parameters
        self.mqtt_params = {
            'client': {
                'protocol': self.get_parameter('mqtt.client.protocol').value
            },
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
        
        self.mqtt_private_path = self.get_parameter('mqtt.private_path').value
        
        # Serialization
        serializer_name = self.get_parameter('serializer').value
        deserializer_name = self.get_parameter('deserializer').value
        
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
        self.bridge_params = self.get_parameter('bridge').value
        
        # Private path extractor - set to identity function to not add device/001 prefix
        self.private_path_extractor = lambda x: x
    
    def create_mqtt_client(self):
        """Create MQTT client"""
        self.mqtt_client = default_mqtt_client_factory(self.mqtt_params)
        
        # Set client ID with unique identifier
        client_id = f"{self.user_name}_{self.mac_id}"
        self.mqtt_client._client_id = client_id.encode('utf-8')
        
        # Set callbacks
        self.mqtt_client.on_connect = self._on_connect
        self.mqtt_client.on_disconnect = self._on_disconnect
        self.mqtt_client.on_message = self._on_message
    
    def configure_bridges(self):
        """Configure bridge instances"""
        # Default bridge configuration for Alaska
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
                'frequency': 1
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'cargobot_msgs.msg:GlobalPath',
                'topic_from': '/global_path_gps',
                'topic_to': 'global_path_gps',
                'frequency': 1
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'cargobot_msgs.msg:Safety',
                'topic_from': '/safety_limit_speed',
                'topic_to': 'safety',
                'frequency': 10
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'cargobot_msgs.msg:LaneFollowing',
                'topic_from': '/lane_follow_cmd',
                'topic_to': 'lane_follow_cmd',
                'frequency': 1
            },
            {
                'factory': 'mqtt_bridge.bridge:RosToMqttBridge',
                'msg_type': 'sensor_msgs.msg:LaserScan',
                'topic_from': '/scan_multi',
                'topic_to': 'scan_multi',
                'frequency': 10
            }
        ]
        
        # Use parameter bridges if available, otherwise use defaults
        bridge_configs = self.bridge_params if self.bridge_params else default_bridges
        
        for bridge_config in bridge_configs:
            try:
                # Modify topic names with unique ID
                if bridge_config['factory'] == 'mqtt_bridge.bridge:RosToMqttBridge':
                    bridge_config['topic_to'] = f"{self.user_name}_{self.mac_id}/r2s/{bridge_config['topic_to']}"
                elif bridge_config['factory'] == 'mqtt_bridge.bridge:MqttToRosBridge':
                    bridge_config['topic_from'] = f"{self.user_name}_{self.mac_id}/s2r/{bridge_config['topic_from']}"
                
                # Create bridge
                bridge = create_bridge(
                    node=self,
                    mqtt_client=self.mqtt_client,
                    serializer=self.serializer,
                    deserializer=self.deserializer,
                    private_path_extractor=self.private_path_extractor,
                    **bridge_config
                )
                self.bridges.append(bridge)
                
                self.get_logger().info(f"Created bridge: {bridge_config['topic_from']} <-> {bridge_config['topic_to']}")
                
            except Exception as e:
                self.get_logger().error(f"Failed to create bridge {bridge_config}: {e}")
    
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
            self.get_logger().info("Successfully connected to MQTT broker")
        else:
            self.get_logger().error(f"Failed to connect to MQTT broker with code {rc}")
    
    def _on_disconnect(self, client, userdata, rc):
        """MQTT disconnection callback"""
        if rc != 0:
            self.get_logger().warning("Unexpected MQTT disconnection")
        else:
            self.get_logger().info("MQTT disconnected")
    
    def _on_message(self, client, userdata, msg):
        """Default MQTT message callback"""
        self.get_logger().debug(f"Received MQTT message on topic: {msg.topic}")
    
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
