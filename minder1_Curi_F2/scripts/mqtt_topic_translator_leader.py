#!/usr/bin/env python3
import signal
import threading
import rclpy
from rclpy.node import Node
import traceback

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TwistStamped

from mqtt_interface import MQTTInterface

import os
import time
import datetime
import yaml
from functools import partial
from rclpy.serialization import serialize_message, deserialize_message

class TopicTranslator(Node):

    def __init__(self):
        super().__init__("F2_topic_translator")

        self.yaml_config = {}
        # Get the directory of the current script
        current_dir = os.path.dirname(os.path.abspath(__file__))
        # Go up one directory and then into config
        yaml_file = os.path.join(current_dir, os.pardir, 'config', 'topic_translator.yaml')
        # Normalize the path (removes any '..' and makes it absolute)
        yaml_file = os.path.normpath(yaml_file)
        self.load_yaml_config(yaml_file)
        print(f"self.yaml_config = {self.yaml_config}")

        self.mqtt_interface = MQTTInterface(self.yaml_config)
        self.mqtt_interface.connect_mqtt()
        self.mqtt_interface.mqtt_loop_start()

        self.MSG_TYPE_MAP = {
            'JointState': JointState,
            'String': String,
            'PoseStamped': PoseStamped,
            'TwistStamped': TwistStamped,
        }
        # Store subscriptions to keep them in scope
        self.topic_subscriptions = []
        # Dictionary to hold callbacks per message type
        self.topic_callbacks = {}

        self.create_ros_subscription(self.yaml_config["ros_to_mqtt_translation"])

    def load_yaml_config(self, yaml_file):
        if not os.path.exists(yaml_file):
            raise FileNotFoundError(f"{yaml_file} does not exist")
        new_dict = self.load_yaml(yaml_file)
        # self.yaml_config = self.yaml_config | new_dict
        self.yaml_config = {**self.yaml_config, **new_dict}

    @staticmethod
    def load_yaml(yaml_path):
        with open(yaml_path, "r") as stream:
            data = yaml.load(stream, yaml.FullLoader)
        return data

    def create_ros_subscription(self, ros_to_mqtt_translation_dict):

        mutually_exclusive_callback_group = MutuallyExclusiveCallbackGroup()

        # Create subscriptions for each topic in the list
        for topic_info in ros_to_mqtt_translation_dict:
            topic_ros_name = topic_info['ros_topic_name']
            topic_type_str = topic_info['ros_topic_type']
            topic_mqtt_name = topic_info['mqtt_topic_name']

            # Get the ROS message class from type string
            msg_type = self.MSG_TYPE_MAP.get(topic_type_str)
            if msg_type is None:
                raise KeyError(f"Unknown message type '{topic_type_str}' for topic '{topic_ros_name}' .")

            # Create subscription with the shared callback for this message type
            if 'qos' not in topic_info.keys():
                qos=10
            else:
                if topic_info['qos'] == 'BEST_EFFORT':
                    qos_profile = QoSProfile(depth=10)
                    qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT
                    qos=qos_profile
                else:
                    raise KeyError(f"Unknown qos type '{topic_info['qos']}'.")
            subscription = self.create_subscription(
                msg_type,
                topic_ros_name,
                partial(self.common_topic_callback, msg_type_str=topic_type_str,
                        ros_topic_name=topic_ros_name, mqtt_topic_name=topic_mqtt_name),
                qos,  # QoS history depth
                callback_group=mutually_exclusive_callback_group
            )
            self.topic_subscriptions.append(subscription)

    def common_topic_callback(self, data, msg_type_str, ros_topic_name, mqtt_topic_name):

        print(f"Received message from topic {ros_topic_name} of type '{msg_type_str}' (mqtt_topic_name: {mqtt_topic_name}) : {data} ")

        ### publish the ros topic to mqtt server
        self.mqtt_interface.publish_mqtt_topic(
            ros_topic_type=msg_type_str,
            ros_topic_data=data,
            mqtt_topic_name=mqtt_topic_name
        )

    def clean_exit(self):
        try:
            print("running_clean_exit...")

        except Exception as e:
            print(e)


def main(args=None):
    rclpy.init(args=args)

    main_executor = MultiThreadedExecutor()
    topic_translator = TopicTranslator()
    main_executor.add_node(topic_translator)

    shutdown_event = threading.Event()

    def signal_handler(sig, frame):
        print("exiting...")
        shutdown_event.set()
        rclpy.try_shutdown()
        topic_translator.clean_exit()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    def spin_executor(executor):
        try:
            while not shutdown_event.is_set():
                executor.spin_once()
        except Exception as e:
            print(f"Executor error: {e}\n{traceback.format_exc()}")
        finally:
            executor.shutdown()

    server_executor_thread = threading.Thread(target=spin_executor, args=(main_executor,))
    server_executor_thread.start()

    while rclpy.ok():
        time.sleep(1)


if __name__ == "__main__":
    main()
