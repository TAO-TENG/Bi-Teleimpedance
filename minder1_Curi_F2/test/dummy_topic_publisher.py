#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion

class PoseStampedPublisher(Node):
    def __init__(self):
        super().__init__('point_state_publisher')

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            depth=10
        )

        self.publisher_1 = self.create_publisher(PoseStamped, '/right_arm/control_interface/pose_to_link0', qos_profile)
        self.publisher_2 = self.create_publisher(PoseStamped, '/left_arm/control_interface/pose_to_link0', qos_profile)
        self.timer = self.create_timer(1.0, self.publish_joint_state)  # Publish every second
        self.get_logger().info('Posestamoed Publisher Node has been started.')

    def publish_joint_state(self):
        pose_stamped_msg1 = PoseStamped()
        pose_stamped_msg1.header.stamp = self.get_clock().now().to_msg()
        pose_stamped_msg1.header.frame_id = "left_arm_link0"
        pose_stamped_msg1.pose = Pose(
            position=Point(x=1.0, y=2.0, z=3.0),
            orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        )       # Example
        self.publisher_1.publish(pose_stamped_msg1)
        print(f'Published PoseStamped /left_arm/control_interface/pose_to_link0')


        pose_stamped_msg2 = PoseStamped()
        pose_stamped_msg2.header.stamp = self.get_clock().now().to_msg()
        pose_stamped_msg2.header.frame_id = "right_arm_link0"
        pose_stamped_msg2.pose = Pose(
            position=Point(x=1.0, y=2.0, z=3.0),
            orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        )       # Example
        self.publisher_2.publish(pose_stamped_msg1)
        print(f'Published PoseStamped /right_arm/control_interface/pose_to_link0')


def main(args=None):
    rclpy.init(args=args)
    pose_publisher = PoseStampedPublisher()
    rclpy.spin(pose_publisher)

    pose_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


