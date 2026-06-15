import time
from os import readv
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
import cv2
from cv_bridge import CvBridge
import threading

class Camera(Node):
    def __init__(self):
        super().__init__('camera_node_test')
        self.bridge = CvBridge()
        self.image_data = {}
        self.topic = []
        self.display_width = 640  # 显示宽度
        self.display_height = 360  # 显示高度
        self.time_stamp = {}

    def image_callback(self, msg, topic):
        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.time_stamp[topic] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.image_data[topic] = cv_image
            # print(f"Received image from {topic}.")
        except Exception as e:
            self.get_logger().error(f"Failed to convert image from {topic}: {e}")

    def add_subscriber(self, topic):
        self.create_subscription(
            CompressedImage,
            topic,
            lambda msg: self.image_callback(msg, topic),
            10
        )
        self.topic.append(topic)
        print(f"[Topic{topic}] has been initialized")

    def resize_images(self, image, width=None, height=None):
        (h, w) = image.shape[:2]
        if width is None and height is None:
            return image  # 不进行缩放
        elif width is not None and height is not None:
            # 同时指定宽度和高度
            return cv2.resize(image, (width, height), interpolation=cv2.INTER_LINEAR)
        elif width is not None:
            # 只指定宽度，计算高度以保持宽高比
            scale = width / w
            return cv2.resize(image, (width, int(h * scale)), interpolation=cv2.INTER_LINEAR)
        else:
            # 只指定高度，计算宽度以保持宽高比
            scale = height / h
            return cv2.resize(image, (int(w * scale), height), interpolation=cv2.INTER_LINEAR)

    def is_ready(self) -> bool:
        for k in self.topic:
            if not k in self.image_data.keys():
                return False
        return True

def display_images(camera):
    canvas = None
    for topic, image_data in camera.image_data.items():
        if image_data is not None:
            # Resize the image
            resized_image = camera.resize_images(image_data, camera.display_width, camera.display_height)
            if canvas is None:
                canvas = resized_image.copy()
            else:
                canvas = cv2.hconcat([canvas, resized_image])

    if canvas is not None:
        cv2.imshow('Cameras', canvas)
    cv2.waitKey(1)  # 等待按键输入，单位为毫秒

def main(args=None):
    rclpy.init(args=args)
    camera = Camera()
    # camera.add_subscriber('/femto_bolt_1/color/image_raw/compressed')
    camera.add_subscriber('/gemini_336l_1/color/image_raw/compressed')
    camera.add_subscriber('/left_arm/camera_1/camera/image_raw/compressed')
    camera.add_subscriber('/right_arm/camera_1/camera/image_raw/compressed')
    try:
        while rclpy.ok():
            rclpy.spin_once(camera)  # 使用 rclpy.spin() 处理回调
            display_images(camera)  # 在主线程中调用 display_images()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        camera.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()