#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import paho.mqtt.client as mqtt
import json
import time
from std_msgs.msg import String
from cargobot_msgs.msg import RobotStatus
import getpass
import os
import glob


def get_mac_id():
    interfaces_to_try = ['eth0', 'enp*', 'ens*', 'wlan0', 'wlp*']
    
    for interface_pattern in interfaces_to_try:
        if '*' in interface_pattern:
            pattern_path = f'/sys/class/net/{interface_pattern}/address'
            matching_paths = glob.glob(pattern_path)
            for path in matching_paths:
                if os.path.exists(path):
                    try:
                        with open(path, 'r') as file:
                            mac_address = file.read().strip()
                            if mac_address and mac_address != '00:00:00:00:00:00':
                                mac_id = mac_address.replace(':', '')[-6:]
                                print(f'Using MAC from {os.path.basename(os.path.dirname(path))}: {mac_address} -> {mac_id}')
                                return mac_id
                    except:
                        continue
        else:
            interface_path = f'/sys/class/net/{interface_pattern}/address'
            if os.path.exists(interface_path):
                try:
                    with open(interface_path, 'r') as file:
                        mac_address = file.read().strip()
                        if mac_address and mac_address != '00:00:00:00:00:00':
                            mac_id = mac_address.replace(':', '')[-6:]
                            print(f'Using MAC from {interface_pattern}: {mac_address} -> {mac_id}')
                            return mac_id
                except:
                    continue
    
    try:
        net_dir = '/sys/class/net'
        if os.path.exists(net_dir):
            for interface in os.listdir(net_dir):
                if interface == 'lo':  
                    continue
                address_file = os.path.join(net_dir, interface, 'address')
                if os.path.exists(address_file):
                    try:
                        with open(address_file, 'r') as file:
                            mac_address = file.read().strip()
                            if mac_address and mac_address != '00:00:00:00:00:00':
                                mac_id = mac_address.replace(':', '')[-6:]
                                print(f'Using MAC from {interface}: {mac_address} -> {mac_id}')
                                return mac_id
                    except:
                        continue
    except:
        pass
    
    try:
        import uuid
        mac = uuid.getnode()
        mac_id = format(mac, '012x')[-6:]
        print(f'Using fallback MAC ID from uuid: {mac_id}')
        return mac_id
    except:
        pass
    
    print('Using hardcoded fallback MAC ID')
    return '000001'


class SimpleMqttBridge(Node):
    def __init__(self):
        super().__init__('simple_mqtt_bridge')
        
        self.mac_id = get_mac_id()
        self.user_name = getpass.getuser()
        self.robot_name = f"{self.user_name}_{self.mac_id}"
        
        self.get_logger().info(f"Starting Simple MQTT Bridge with Robot ID: {self.robot_name}")
        
        self.mqtt_host = "52.220.146.209"
        self.mqtt_port = 1883
        self.mqtt_username = "alphaasimov2024"
        self.mqtt_password = "gvB3DtGfus6U"
        
        self.setup_mqtt_client()
        
        self.setup_ros_subscribers()
        
        self.test_timer = self.create_timer(10.0, self.test_callback)
        
        self.get_logger().info("Simple MQTT Bridge initialized successfully")
        
    def setup_mqtt_client(self):
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.username_pw_set(self.mqtt_username, self.mqtt_password)
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_disconnect = self.on_mqtt_disconnect
        self.mqtt_client.on_message = self.on_mqtt_message
        
        try:
            self.mqtt_client.connect(self.mqtt_host, self.mqtt_port, 60)
            self.mqtt_client.loop_start()
            self.get_logger().info(f"Connecting to MQTT broker at {self.mqtt_host}:{self.mqtt_port}")
        except Exception as e:
            self.get_logger().error(f"Failed to connect to MQTT broker: {e}")
    
    def setup_ros_subscribers(self):
        self.robot_status_sub = self.create_subscription(
            RobotStatus,
            '/robot_status',
            self.robot_status_callback,
            10
        )
        
    def on_mqtt_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.get_logger().info("Connected to MQTT broker successfully")
            
            # Subscribe to server commands
            server_cmd_topic = f"{self.robot_name}/s2r/server_cmd"
            client.subscribe(server_cmd_topic)
            self.get_logger().info(f"Subscribed to MQTT topic: {server_cmd_topic}")
            
            # Publish robot online status
            online_topic = f"{self.robot_name}/r2s/robot_status"
            online_msg = {
                "robot_name": self.robot_name,
                "version_name": "v3",
                "status": 1,
                "timestamp": time.time()
            }
            client.publish(online_topic, json.dumps(online_msg), qos=0, retain=True)
            self.get_logger().info(f"Published online status to: {online_topic}")
        else:
            self.get_logger().error(f"Failed to connect to MQTT broker with code: {rc}")
    
    def on_mqtt_disconnect(self, client, userdata, rc):
        self.get_logger().warn("Disconnected from MQTT broker")
    
    def on_mqtt_message(self, client, userdata, msg):
        try:
            topic = msg.topic
            payload = json.loads(msg.payload.decode())
            self.get_logger().info(f"Received MQTT message on {topic}: {payload}")
        except Exception as e:
            self.get_logger().error(f"Error processing MQTT message: {e}")
    
    def robot_status_callback(self, msg):
        try:
            mqtt_topic = f"{self.robot_name}/r2s/robot_status"
            mqtt_payload = {
                "robot_name": msg.robot_name,
                "version_name": msg.version_name,
                "status": msg.status,
                "timestamp": time.time()
            }
            
            self.mqtt_client.publish(mqtt_topic, json.dumps(mqtt_payload), qos=0, retain=True)
            self.get_logger().info(f"Published robot status to MQTT: {mqtt_topic}")
        except Exception as e:
            self.get_logger().error(f"Error publishing robot status: {e}")
    
    def test_callback(self):
        try:
            test_topic = f"{self.robot_name}/r2s/test_heartbeat"
            test_payload = {
                "robot_name": self.robot_name,
                "heartbeat": time.time(),
                "message": "Test heartbeat from simple bridge"
            }
            
            self.mqtt_client.publish(test_topic, json.dumps(test_payload), qos=0)
            self.get_logger().info(f"Published test heartbeat to: {test_topic}")
        except Exception as e:
            self.get_logger().error(f"Error publishing test heartbeat: {e}")


def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = SimpleMqttBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
