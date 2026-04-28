# -*- coding: utf-8 -*-

from abc import ABC, abstractmethod
import json
import msgpack
import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosbridge_library.internal import message_conversion
try:
    message_conversion.configure()
except Exception:
    pass
import importlib
import threading
import time

# Configure rosbridge message_conversion with base64 encoder
# Required to handle binary uint8[] fields (e.g. sensor_msgs/Image.data)
try:
    message_conversion.configure()  # enables standard_b64encode for binary fields
except Exception:
    pass


def lookup_object(object_path):
    module_name, object_name = object_path.rsplit(':', 1)
    if module_name.startswith('.'):
        module_name = 'mqtt_bridge' + module_name
    
    try:
        module = importlib.import_module(module_name)
        return getattr(module, object_name)
    except (ImportError, AttributeError) as e:
        if '.' in module_name:
            try:
                parts = module_name.split('.')
                if parts[-1] == 'msg':
                    msg_module = importlib.import_module('.'.join(parts))
                    return getattr(msg_module, object_name)
            except:
                pass
        raise e


def extract_values(msg):
    # Custom handling for Image/CompressedImage to avoid rosbridge binary encoder issue
    # (rosbridge requires configure() for uint8[] fields, which we bypass here)
    from sensor_msgs.msg import Image, CompressedImage
    if isinstance(msg, (Image, CompressedImage)):
        return {
            'header': {
                'stamp': {
                    'sec': int(msg.header.stamp.sec),
                    'nanosec': int(msg.header.stamp.nanosec)
                },
                'frame_id': str(msg.header.frame_id)
            },
            'height': int(msg.height),
            'width': int(msg.width),
            'encoding': str(msg.encoding),
            'is_bigendian': int(msg.is_bigendian),
            'step': int(msg.step),
            'data': list(bytes(msg.data))  # uint8[] → list of ints [0..255]
        }
    return message_conversion.extract_values(msg)


def populate_instance(msg_dict, msg_instance):
    return message_conversion.populate_instance(msg_dict, msg_instance)


def create_bridge(factory, msg_type, topic_from, topic_to, node, **kwargs):
    if isinstance(factory, str):
        factory = lookup_object(factory)
    
    if isinstance(msg_type, str):
        msg_type = lookup_object(msg_type)
    
    return factory(
        topic_from=topic_from,
        topic_to=topic_to,
        msg_type=msg_type,
        node=node,
        **kwargs
    )


class Bridge(ABC):
    
    def __init__(self, topic_from, topic_to, msg_type, node, mqtt_client, 
                 serializer=None, deserializer=None, private_path_extractor=None):
        self.topic_from = topic_from
        self.topic_to = topic_to
        self.msg_type = msg_type
        self.node = node
        self.mqtt_client = mqtt_client
        self.serializer = serializer or json.dumps
        self.deserializer = deserializer or json.loads
        self.private_path_extractor = private_path_extractor or (lambda x: x)


class RosToMqttBridge(Bridge):
    
    def __init__(self, topic_from, topic_to, msg_type, node, mqtt_client,
                 frequency=None, will=None, queue_size=10, **kwargs):
        super().__init__(topic_from, topic_to, msg_type, node, mqtt_client, **kwargs)

        self.topic_to = self.private_path_extractor(topic_to)
        self.last_published = time.time()
        self.interval = 0 if frequency is None else 1.0 / frequency

        if will is not None:
            will["topic"] = self.topic_to
            self.will_msg = msg_type(**will["payload"])
            will_payload = self.serializer(extract_values(self.will_msg))
            will["payload"] = will_payload
            self.mqtt_client.will_set(**will)

        qos_profile = QoSProfile(depth=queue_size)
        self.subscription = self.node.create_subscription(
            msg_type,
            topic_from,
            self._callback_ros,
            qos_profile
        )
        # Startup log only (removed per-message logging)
    
    def _callback_ros(self, msg):
        now = time.time()
        if now - self.last_published >= self.interval:
            self._publish(msg)
            self.last_published = now
    
    def _publish(self, msg):
        try:
            payload = self.serializer(extract_values(msg))
            if isinstance(payload, str):
                payload = payload.encode('utf-8')
            self.mqtt_client.publish(topic=self.topic_to, payload=payload)
            # Removed per-message debug logging
        except Exception as e:
            self.node.get_logger().error(f"Failed to publish to MQTT: {e}")
    
    def publish_will_message(self):
        if hasattr(self, 'will_msg'):
            self._publish(self.will_msg)


class MqttToRosBridge(Bridge):    
    def __init__(self, topic_from, topic_to, msg_type, node, mqtt_client,
                 frequency=None, queue_size=10, **kwargs):
        super().__init__(topic_from, topic_to, msg_type, node, mqtt_client, **kwargs)
        
        self.topic_from = self.private_path_extractor(topic_from)
        self.last_published = time.time()
        self.interval = None if frequency is None else 1.0 / frequency
        
        # Create ROS2 publisher
        qos_profile = QoSProfile(
            depth=queue_size,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )
        self.publisher = self.node.create_publisher(
            msg_type,
            topic_to,
            qos_profile
        )
        
        # Register callback with the node's message router
        if hasattr(self.node, 'register_mqtt_callback'):
            self.node.register_mqtt_callback(self.topic_from, self._callback_mqtt)
        
        # Subscribe to MQTT topic (silent - no per-bridge logging)
        result, mid = self.mqtt_client.subscribe(self.topic_from)
    
    def _callback_mqtt(self, client, userdata, mqtt_msg):
        now = time.time()
        
        if self.interval is None or now - self.last_published >= self.interval:
            try:
                ros_msg = self._create_ros_message(mqtt_msg)
                self.publisher.publish(ros_msg)
                self.last_published = now
                # Removed per-message logging
            except Exception as e:
                self.node.get_logger().error(f"Failed to convert MQTT message: {e}")
        # Removed frequency skip debug logging
    
    def _create_ros_message(self, mqtt_msg):
        try:
            # Pass payload directly to deserializer (handles both bytes and string)
            msg_dict = self.deserializer(mqtt_msg.payload)
            
            # Special handling for JoystickControl message
            # MQTT sends: {'linear': {...}, 'angular': {...}, 'e_stop': ...}
            # ROS2 needs: {'joystick_vel_cmd': {'linear': {...}, 'angular': {...}}, 'e_stop': ...}
            if 'linear' in msg_dict and 'angular' in msg_dict and 'joystick_vel_cmd' not in msg_dict:
                msg_dict['joystick_vel_cmd'] = {
                    'linear': msg_dict.pop('linear'),
                    'angular': msg_dict.pop('angular')
                }
            
            msg_instance = self.msg_type()
            return populate_instance(msg_dict, msg_instance)
        except Exception as e:
            self.node.get_logger().error(f"Failed to create ROS message: {e}")
            raise


def json_dumps(obj):
    return json.dumps(obj)

def json_loads(data):
    if isinstance(data, bytes):
        data = data.decode('utf-8')
    return json.loads(data)

def msgpack_dumps(obj):
    return msgpack.packb(obj)

def msgpack_loads(data):
    return msgpack.unpackb(data, raw=False)
