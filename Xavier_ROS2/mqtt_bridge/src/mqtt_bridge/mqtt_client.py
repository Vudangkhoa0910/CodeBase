# -*- coding: utf-8 -*-

import paho.mqtt.client as mqtt
import ssl
import getpass
import os


def get_mac_id():
    import glob
    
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


def get_user_name():
    return getpass.getuser()


def create_private_path_extractor(private_path):
    def extractor(topic):
        if private_path:
            return f"{private_path}/{topic}"
        return topic
    return extractor


def default_mqtt_client_factory(mqtt_params):
    client_params = mqtt_params.get("client", {})
    account_params = mqtt_params.get("account", {})
    tls_params = mqtt_params.get("tls", {})
    
    protocol = client_params.get("protocol", mqtt.MQTTv311)
    client = mqtt.Client(protocol=protocol)
    
    if "username" in account_params and "password" in account_params:
        client.username_pw_set(
            account_params["username"],
            account_params["password"]
        )
    
    if tls_params:
        ca_certs = tls_params.get("ca_certs")
        certfile = tls_params.get("certfile")
        keyfile = tls_params.get("keyfile")
        cert_reqs = getattr(ssl, tls_params.get("cert_reqs", "CERT_REQUIRED"))
        tls_version = getattr(ssl, tls_params.get("tls_version", "PROTOCOL_TLS"))
        ciphers = tls_params.get("ciphers")
        
        client.tls_set(
            ca_certs=ca_certs,
            certfile=certfile,
            keyfile=keyfile,
            cert_reqs=cert_reqs,
            tls_version=tls_version,
            ciphers=ciphers
        )
        
        if tls_params.get("tls_insecure", False):
            client.tls_insecure_set(True)
    
    return client


def create_mqtt_client_with_unique_id(mqtt_params):
    client = default_mqtt_client_factory(mqtt_params)
    
    mac_id = get_mac_id()
    user_name = get_user_name()
    client_id = f"{user_name}_{mac_id}"
    
    client._client_id = client_id.encode('utf-8')
    
    return client
