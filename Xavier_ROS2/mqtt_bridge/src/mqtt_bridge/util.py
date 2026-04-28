# -*- coding: utf-8 -*-

import importlib
import sys
from rosbridge_library.internal import message_conversion


def lookup_object(object_path):
    if ':' not in object_path:
        raise ValueError(f"Invalid object path format: {object_path}")
    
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
        
        raise ImportError(f"Could not import {object_name} from {module_name}: {e}")


def extract_values(msg):
    return message_conversion.extract_values(msg)


def populate_instance(msg_dict, msg_instance):
    return message_conversion.populate_instance(msg_dict, msg_instance)


def get_message_class(message_type):
    return lookup_object(message_type)


def create_deserializer(deserializer_name):
    return lookup_object(deserializer_name)


def create_serializer(serializer_name):
    return lookup_object(serializer_name)


def safe_import(module_name, fallback=None):
    try:
        return importlib.import_module(module_name)
    except ImportError:
        return fallback


def validate_topic_name(topic):
    if not topic:
        return False
    
    if not topic.startswith('/'):
        topic = '/' + topic
    
    if ' ' in topic:
        return False
    
    return True


def format_mqtt_topic(topic, prefix='', suffix=''):
    parts = []
    if prefix:
        parts.append(prefix)
    if topic:
        parts.append(topic.lstrip('/'))
    if suffix:
        parts.append(suffix)
    
    return '/'.join(parts)


def get_node_namespace(node):
    return node.get_namespace()


def get_node_name(node):
    return node.get_name()
