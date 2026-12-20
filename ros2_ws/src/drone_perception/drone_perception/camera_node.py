import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraNode(Node):

    def __init__(self):
        super().__init__('camera_node')

        self.declare_parameter(
            'camera_topic',
            '/penta_vision/front/image'
        )
        self.declare_parameter(
            'processed_topic',
            '/drone/camera/processed'
        )

        camera_topic = self.get_parameter(
            'camera_topic'
        ).value

        processed_topic = self.get_parameter(
            'processed_topic'
        ).value

        self.bridge = CvBridge()
        self.frame_count = 0
        self.error_count = 0

        self.subscription = self.create_subscription(
            Image,
            camera_topic,
            self.camera_callback,
            10
        )

        self.publisher = self.create_publisher(
            Image,
            processed_topic,
            10
        )

        self.get_logger().info(
            f'Camera input: {camera_topic}'
        )
        self.get_logger().info(
            f'Processed output: {processed_topic}'
        )
        self.get_logger().info(
            'Camera preprocessing node started.'
        )

    def camera_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            gray = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2GRAY
            )

            processed_msg = self.bridge.cv2_to_imgmsg(
                gray,
                encoding='mono8'
            )

            processed_msg.header = msg.header
            self.publisher.publish(processed_msg)

            self.frame_count += 1

            if self.frame_count % 10 == 0:
                height, width = gray.shape

                self.get_logger().info(
                    f'Processed {self.frame_count} frames | '
                    f'{width}x{height} | '
                    f'input encoding={msg.encoding} | '
                    f'frame_id={msg.header.frame_id}'
                )

        except Exception as error:
            self.error_count += 1

            if self.error_count <= 5:
                self.get_logger().error(
                    f'Image processing failed: {error}'
                )


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
