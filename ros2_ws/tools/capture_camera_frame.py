import argparse
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraCapture(Node):
    def __init__(self, topic):
        super().__init__("camera_frame_capture")
        self.bridge = CvBridge()
        self.frame = None

        self.subscription = self.create_subscription(
            Image,
            topic,
            self.image_callback,
            qos_profile_sensor_data
        )

    def image_callback(self, msg):
        try:
            self.frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )
        except Exception as exc:
            self.get_logger().error(f"Image conversion failed: {exc}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = CameraCapture(args.topic)

    deadline = time.monotonic() + 20.0

    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)

            if node.frame is not None:
                success = cv2.imwrite(args.output, node.frame)

                if not success:
                    raise RuntimeError("Could not save camera image")

                print("CAPTURE SUCCESS")
                print("Topic:", args.topic)
                print("Output:", args.output)
                print("Image shape:", node.frame.shape)
                return

        raise TimeoutError(f"No image received from {args.topic}")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
