#!/usr/bin/env python3

from paho.mqtt import client as mqtt_client
from paho.mqtt.client import MQTTv5, CallbackAPIVersion
import json
import socket

import random

from rosidl_runtime_py.convert import message_to_ordereddict

class MQTTInterface:
    def __init__(self, yaml_config):

        self.yaml_config = yaml_config

        self.broker = self.get_broker_ip(self.yaml_config["mqtt_broker"])
        self.port = self.yaml_config["mqtt_port"]
        self.username = self.yaml_config["mqtt_username"]
        self.password = self.yaml_config["mqtt_password"]
        self.client_id = f'{self.yaml_config["mqtt_client_id_prefix"]}-{random.randint(0, 1000)}'

        self.mqtt_client = self.setup_mqtt()

    def get_broker_ip(self, domain_or_ip):
        try:
            # Check if the input is a valid IP address
            socket.inet_pton(socket.AF_INET, domain_or_ip)
            return domain_or_ip
        except socket.error:
            # Otherwise, treat it as a domain name
            try:
                ip_address = socket.gethostbyname(domain_or_ip)
                return ip_address
            except socket.gaierror:
                raise KeyError(f"Unable to resolved \"{domain_or_ip}\" for connection")

    def setup_mqtt(self):

        def on_connect(client, userdata, flags, rc, properties=None):
            if rc == 0:
                print(f"Connected to MQTT Broker as \"{self.client_id}\" !")
                # client.subscribe("test/mqtt_jointstate_1")
                self.create_subscription(client)

            else:
                print(f"Failed to connect to MQTT Broker, return code {rc}")

        client = mqtt_client.Client(CallbackAPIVersion.VERSION2, self.client_id, protocol=MQTTv5, transport="websockets")
        client.ws_set_options(path="/mqtt")
        client.username_pw_set(self.username, self.password)
        client.on_connect = on_connect
        return client

    def connect_mqtt(self):
        self.mqtt_client.connect(self.broker, self.port)

    def mqtt_loop_start(self):
        self.mqtt_client.loop_start()

    def mqtt_loop_forever(self):
        self.mqtt_client.loop_forever()

    # Only valid for the client
    def create_subscription(self, mqtt_client):

        if self.yaml_config.get("mqtt_to_ros_translation") is None:
            print("No topic to be subscribed")
            return

        if len(self.yaml_config["mqtt_to_ros_translation"]) == 0:
            print("No topic to be subscribed")
            return

        for topic_info in self.yaml_config["mqtt_to_ros_translation"]:
            topic = topic_info["mqtt_topic_name"]
            print(f"Subscribed to topic: {topic}")
            mqtt_client.subscribe(topic)

    def format_mqtt_topic(self, ros_topic_type, ros_topic_data):

        print(f"ros_topic_data = {ros_topic_data}")

        ordered_dict_representation = message_to_ordereddict(ros_topic_data)
        print(f"ordered_dict_representation = {ordered_dict_representation}")

        msg_dict = {
            "ros_topic_type": ros_topic_type,
            "ros_topic_data": ordered_dict_representation
        }
        formatted_data = json.dumps(msg_dict)
        return formatted_data

    def publish_mqtt_topic(self, ros_topic_type, ros_topic_data, mqtt_topic_name):

        ### format ros topic to json format
        mqtt_topic_data = self.format_mqtt_topic(ros_topic_type, ros_topic_data)

        if mqtt_topic_data is None:
            print("Failed to format mqtt topic!")
            return

        ### Publish to MQTT topic
        result = self.mqtt_client.publish(mqtt_topic_name, mqtt_topic_data)
        status = result[0]
        if status == 0:
            print(f"Published MQTT topic \"{mqtt_topic_name}\"!")
        else:
            print(f"Failed to publish message to MQTT topic \"{mqtt_topic_name}\"")

    def default_mqtt_topic_callback(self, data, topic_name):
        print(f"Received \"{data}\" from topic \"{topic_name}\"")












