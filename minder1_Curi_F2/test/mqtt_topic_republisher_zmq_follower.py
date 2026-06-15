#!/usr/bin/env python3
import signal
import threading
import traceback
import zmq
import os
import time
import datetime
import yaml
import json

from mqtt_interface import MQTTInterface

class TopicRepublisher:
    def __init__(self):
        self.yaml_config = {}
        current_dir = os.path.dirname(os.path.abspath(__file__))
        # Go up one directory and then into config
        yaml_file = os.path.join(current_dir, os.pardir, 'config', 'topic_receiver_zmq.yaml')
        # Normalize the path (removes any '..' and makes it absolute)
        yaml_file = os.path.normpath(yaml_file)
        self.load_yaml_config(yaml_file)
        print(f"self.yaml_config = {self.yaml_config}")

        self.mqtt_to_zmq_lookup_map = {item['mqtt_topic_name']: item['zmq_topic_name'] for item in
                                       self.yaml_config["mqtt_to_zmq_translation"]}

        print(f"self.mqtt_to_zmq_lookup_map = {self.mqtt_to_zmq_lookup_map}")

        # ZMQ context and socket setup
        self.zmq_context = zmq.Context()
        self.zmq_socket = self.zmq_context.socket(zmq.PUB)
        self.zmq_socket.bind(self.yaml_config["zmq_bind_address"])
        print(f"ZMQ Publisher bound to {self.yaml_config['zmq_bind_address']}")

        # MQTT interface setup
        self.mqtt_interface = MQTTInterface(self.yaml_config)
        self.setup_mqtt_subscription_callback()
        self.mqtt_interface.connect_mqtt()
        self.mqtt_interface.mqtt_loop_start()
        self.main_execution_thread_stop_flag = False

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

    def setup_mqtt_subscription_callback(self):
        def custom_on_message(client, userdata, msg):
            data = msg.payload.decode()
            json_data = json.loads(data)
            mqtt_topic_name = msg.topic

            self.mqtt_topic_callback(json_data, mqtt_topic_name)

        self.mqtt_interface.mqtt_client.on_message = custom_on_message

    def mqtt_topic_callback(self, data, mqtt_topic_name):
        zmq_topic_name = self.mqtt_to_zmq_lookup_map.get(mqtt_topic_name)
        if zmq_topic_name is None:
            print(f"No ZMQ mapping found for MQTT topic: {mqtt_topic_name}, skipping...")
            return

        # Forward the data via ZMQ
        try:
            zmq_message = json.dumps({
                "zmq_topic_name": zmq_topic_name,
                "data": data
            })
            self.zmq_socket.send_string(zmq_message)
            print(f"Published to ZMQ topic {zmq_topic_name}: {zmq_message}")
        except Exception as e:
            print(f"Failed to publish message to ZMQ: {e}")

        self.calculate_ToF(data)


    def calculate_ToF(self, data):
        try:
            # Compare the original topic sending time and re-publishing time
            timestamp_sec = data['header']['stamp']['sec']
            timestamp_nsec = data['header']['stamp']['nanosec']
            dt = datetime.datetime.fromtimestamp(timestamp_sec + timestamp_nsec * 1e-9)
            original_topic_sent_datetime = dt.strftime("%Y%m%d_%H%M%S.%f")

            topic_republish_datetime = (datetime.datetime.now()).strftime("%Y%m%d_%H%M%S.%f")

            time_difference = datetime.datetime.now() - dt

            # Print time difference for debugging
            print(f"Original topic sent datetime = {original_topic_sent_datetime}")
            print(f"Topic republish datetime = {topic_republish_datetime}")
            print(f"Time difference = {time_difference}")
        except KeyError:
            print("Timestamp information missing in data, skipping ToF calculation.")

    def main_execution(self):
        node_ready = False
        while not self.main_execution_thread_stop_flag:

            if not node_ready:
                node_ready = True
                print("------- Main Thread Initiated! -------")

            time.sleep(1 / float(self.yaml_config["main_node_rate"]))

    def clean_exit(self):
        try:
            print("running_clean_exit...")
            self.main_execution_thread_stop_flag = True
            self.zmq_socket.close()
            self.zmq_context.term()
        except Exception as e:
            print(e)

# class TopicRepublisher(Node):
#
#     def __init__(self):
#         super().__init__("y1_topic_receiver")
#
#         self.yaml_config = {}
#         current_dir = os.path.dirname(os.path.abspath(__file__))
#         # Go up one directory and then into config
#         yaml_file = os.path.join(current_dir, os.pardir, 'config', 'topic_receiver.yaml')
#         # Normalize the path (removes any '..' and makes it absolute)
#         yaml_file = os.path.normpath(yaml_file)
#         self.load_yaml_config(yaml_file)
#         print(f"self.yaml_config = {self.yaml_config}")
#
#         self.MSG_TYPE_MAP = {
#             'JointState': JointState,
#             'String': String,
#             'PoseStamped': PoseStamped,
#             'TwistStamped': TwistStamped,
#         }
#         self.mqtt_to_ros_lookup_map = {item['mqtt_topic_name']: item['ros_topic_name'] for item in
#                                        self.yaml_config["mqtt_to_ros_translation"]}
#         print(f"self.mqtt_to_ros_lookup_map = {self.mqtt_to_ros_lookup_map}")
#
#         self.topic_publishers = {}
#         self.create_publishers(self.yaml_config["mqtt_to_ros_translation"])
#
#         self.mqtt_interface = MQTTInterface(self.yaml_config)
#         self.setup_mqtt_subscription_callback()
#         self.mqtt_interface.connect_mqtt()
#         self.mqtt_interface.mqtt_loop_start()
#
#     def load_yaml_config(self, yaml_file):
#         if not os.path.exists(yaml_file):
#             raise FileNotFoundError(f"{yaml_file} does not exist")
#         new_dict = self.load_yaml(yaml_file)
#         # self.yaml_config = self.yaml_config | new_dict
#         self.yaml_config = {**self.yaml_config, **new_dict}
#
#     @staticmethod
#     def load_yaml(yaml_path):
#         with open(yaml_path, "r") as stream:
#             data = yaml.load(stream, yaml.FullLoader)
#         return data
#
#     def create_publishers(self, mqtt_to_ros_translation_dict):
#
#         for topic_info in mqtt_to_ros_translation_dict:
#             mqtt_topic_name = topic_info["mqtt_topic_name"]
#             ros_topic_name = topic_info["ros_topic_name"]
#             ros_topic_type_str = topic_info["ros_topic_type"]
#
#             ros_topic_type = self.MSG_TYPE_MAP.get(ros_topic_type_str)
#
#             if 'qos' not in topic_info.keys():
#                 qos = 10
#             else:
#                 if topic_info['qos'] == 'BEST_EFFORT':
#                     qos_profile = QoSProfile(depth=10)
#                     qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT
#                     qos = qos_profile
#                 else:
#                     raise KeyError(f"Unknown qos type '{topic_info['qos']}'.")
#
#             self.topic_publishers[ros_topic_name] = self.create_publisher(ros_topic_type, ros_topic_name, qos)
#
#     def setup_mqtt_subscription_callback(self):
#
#         def custom_on_message(client, userdata, msg):
#             data = msg.payload.decode()
#             json_data = json.loads(data)
#             mqtt_topic_name = msg.topic
#
#             self.mqtt_topic_callback(json_data, mqtt_topic_name)
#
#         self.mqtt_interface.mqtt_client.on_message = custom_on_message
#
#     def mqtt_topic_callback(self, data, mqtt_topic_name):
#
#         ros_topic_type = data['ros_topic_type']
#         ros_topic_data = data['ros_topic_data']
#         ros_topic_msg = self.format_ros_topic(ros_topic_data, ros_topic_type)
#
#         if ros_topic_msg is None:
#             print(f"Failed to translate {mqtt_topic_name} for ros_topic_type {ros_topic_type}, skipping")
#             return
#
#         ros_topic_name = self.mqtt_to_ros_lookup_map.get(mqtt_topic_name)
#         print(f"publishing {ros_topic_name}")
#         self.topic_publishers[ros_topic_name].publish(ros_topic_msg)
#
#
#         self.calculate_ToF(ros_topic_data)
#
#     def calculate_ToF(self, ros_topic_data):
#
#         ### Compare the original topic sending time and re-publishing time
#         timestamp_sec = ros_topic_data['header']['stamp']['sec']
#         timestamp_nsec = ros_topic_data['header']['stamp']['nanosec']
#         dt = datetime.datetime.fromtimestamp(timestamp_sec + timestamp_nsec * 1e-9)
#         original_topic_sent_datetime = dt.strftime("%Y%m%d_%H%M%S.%f")
#
#         topic_republish_datetime = (datetime.datetime.now()).strftime("%Y%m%d_%H%M%S.%f")
#
#         time_difference = datetime.datetime.now() - dt
#
#         # print(f"original_topic_sent_datetime = {original_topic_sent_datetime}")
#         # print(f"topic_republish_datetime = {topic_republish_datetime}")
#         print(f"time_difference = {time_difference}")
#
#     def format_ros_topic(self, data, msg_type):
#
#         if msg_type not in self.MSG_TYPE_MAP:
#             print(f"msg_type {msg_type} not accommodated yet, skipping")
#             return None
#
#         if msg_type == "JointState":
#             header = Header()
#             header.stamp.sec = data['header']['stamp']['sec']
#             header.stamp.nanosec = data['header']['stamp']['nanosec']
#             header.frame_id = data['header']['frame_id']
#
#             joint_state_msg = JointState()
#             joint_state_msg.header = header
#             joint_state_msg.name = data["name"]
#             joint_state_msg.position = data["position"]
#             joint_state_msg.velocity = data["velocity"]
#             joint_state_msg.effort = data["effort"]
#             return joint_state_msg
#
#         if msg_type == "PoseStamped":
#             header = Header()
#             header.stamp.sec = data['header']['stamp']['sec']
#             header.stamp.nanosec = data['header']['stamp']['nanosec']
#             header.frame_id = data['header']['frame_id']
#
#             pose_stamped_msg=PoseStamped()
#             pose_stamped_msg.header=header
#             pose=Pose(position=Point(**data["pose"]['position']),orientation=Quaternion(**data["pose"]['orientation']))
#             pose_stamped_msg.pose=pose
#             return pose_stamped_msg
#
#         if msg_type == "TwistStamped":
#             header = Header()
#             header.stamp.sec = data['header']['stamp']['sec']
#             header.stamp.nanosec = data['header']['stamp']['nanosec']
#             header.frame_id = data['header']['frame_id']
#
#             twist_stamped_msg=TwistStamped()
#             twist_stamped_msg.header=header
#             twist=Twist(linear=Vector3(**data["twist"]['linear']),angular=Vector3(**data["twist"]['angular']))
#             twist_stamped_msg.twist=twist
#             return twist_stamped_msg
#
#     def main_execution(self):
#         node_ready = False
#         main_execution_start_time = time.time()
#         while not self.main_execution_thread_stop_flag:
#
#             if not node_ready:
#                 node_ready = True
#                 print("------- Main Thread Initiated! -------")
#
#             time.sleep(1 / float(self.yaml_config["main_node_rate"]))
#
#     def clean_exit(self):
#         try:
#             print("running_clean_exit...")
#             self.main_execution_thread_stop_flag = True
#             self.main_execution_thread.join()
#
#         except Exception as e:
#             print(e)

def main(args=None):
    topic_republisher = TopicRepublisher()

    shutdown_event = threading.Event()

    def signal_handler(sig, frame):
        print("exiting...")
        shutdown_event.set()
        topic_republisher.clean_exit()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # 启动主执行线程
    main_thread = threading.Thread(target=topic_republisher.main_execution)
    main_thread.daemon = True
    main_thread.start()

    try:
        print("Starting main execution...")
        while not shutdown_event.is_set():
            time.sleep(1)
    except Exception as e:
        print(f"Main loop error: {e}\n{traceback.format_exc()}")
    finally:
        topic_republisher.clean_exit()


if __name__ == "__main__":
    main()
