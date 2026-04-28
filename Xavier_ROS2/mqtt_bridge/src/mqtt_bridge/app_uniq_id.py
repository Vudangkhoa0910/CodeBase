# -*- coding: utf-8 -*-
from __future__ import absolute_import

import inject
import paho.mqtt.client as mqtt
import rospy,socket

from .bridge import create_bridge
from .mqtt_client import create_private_path_extractor
from .util import lookup_object
import getpass

def get_mac_id():
    with open('/sys/class/net/eth0/address', 'r') as file:
        mac_id = file.read().replace(':', '').replace('\n', '')[-6:]
        # return "131199"
        return mac_id
    

def get_user_name():
    return getpass.getuser()

def create_config(mqtt_client, serializer, deserializer, mqtt_private_path):
    if isinstance(serializer, basestring):
        serializer = lookup_object(serializer)
    if isinstance(deserializer, basestring):
        deserializer = lookup_object(deserializer)
    private_path_extractor = create_private_path_extractor(mqtt_private_path)
    def config(binder):
        binder.bind('serializer', serializer)
        binder.bind('deserializer', deserializer)
        binder.bind(mqtt.Client, mqtt_client)
        binder.bind('mqtt_private_path_extractor', private_path_extractor)
    return config


def mqtt_bridge_node():
    # init node
    rospy.init_node('mqtt_bridge_node')

    # get unique id
    mac_id = get_mac_id()
    user_name = get_user_name()
    

    # load parameters
    params = rospy.get_param("~", {})
    mqtt_params = params.pop("mqtt", {})
    conn_params = mqtt_params.pop("connection")
    mqtt_private_path = mqtt_params.pop("private_path", "")
    bridge_params = params.get("bridge", [])

    # create mqtt client
    mqtt_client_factory_name = rospy.get_param(
        "~mqtt_client_factory", ".mqtt_client:default_mqtt_client_factory")
    mqtt_client_factory = lookup_object(mqtt_client_factory_name)
    mqtt_client = mqtt_client_factory(mqtt_params)

    # load serializer and deserializer
    serializer = params.get('serializer', 'json:dumps')
    deserializer = params.get('deserializer', 'json:loads')

    # dependency injection
    config = create_config(
        mqtt_client, serializer, deserializer, mqtt_private_path)
    inject.configure(config)

    # configure and connect to MQTT broker
    mqtt_client.on_connect = _on_connect
    mqtt_client.on_disconnect = _on_disconnect
    try:
        mqtt_client.connect(**conn_params)
    except socket.error :
        rospy.logerr("No connect to MQTT")
        rospy.signal_shutdown('Can\'t connect to MQTT')


    # configure bridges
    bridges = []
    for bridge_args in bridge_params:
        # print(bridge_args["factory"])
        if bridge_args["factory"] == 'mqtt_bridge.bridge:RosToMqttBridge':
            bridge_args["topic_to"] = user_name + '_' + mac_id + '/' + 'r2s/' + bridge_args["topic_to"]
            bridges.append(create_bridge(**bridge_args))
            print(bridge_args["topic_to"])
        if bridge_args["factory"] == 'mqtt_bridge.bridge:MqttToRosBridge':
            bridge_args["topic_from"] = user_name + '_' + mac_id + '/' + 's2r/' + bridge_args["topic_from"]
            bridges.append(create_bridge(**bridge_args))
            print(bridge_args["topic_from"])

    # start MQTT loop
    mqtt_client.loop_start()

    # register shutdown callback and spin
    rospy.on_shutdown(mqtt_client.disconnect)
    rospy.on_shutdown(mqtt_client.loop_stop)
    rospy.spin()


def _on_connect(client, userdata, flags, response_code):
    rospy.loginfo('MQTT connected')


def _on_disconnect(client, userdata, response_code):
    rospy.loginfo('MQTT disconnected')
    rospy.signal_shutdown('MQTT disconnected')


__all__ = ['mqtt_bridge_node']
