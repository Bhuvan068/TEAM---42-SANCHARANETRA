#!/usr/bin/env python3

import json
import time

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO


class YoloPersonDetector(Node):

    def __init__(self):
        super().__init__('yolo_person_detector')

        self.declare_parameter(
            'image_topic', '/uav_1/camera/front/image'
        )
        self.declare_parameter(
            'model_path', 'yolo26n.pt'
        )
        self.declare_parameter('confidence', 0.35)
        self.declare_parameter('image_size', 960)
        self.declare_parameter('device', 0)

        image_topic = self.get_parameter('image_topic').value
        model_path = self.get_parameter('model_path').value
        self.confidence = float(
            self.get_parameter('confidence').value
        )
        self.image_size = int(
            self.get_parameter('image_size').value
        )
        self.device = int(
            self.get_parameter('device').value
        )

        self.get_logger().info(
            f'Loading YOLO model: {model_path}'
        )
        self.model = YOLO(model_path)

        self.detection_pub = self.create_publisher(
            String,
            '/uav_1/detections/person',
            10
        )

        self.image_pub = self.create_publisher(
            Image,
            '/uav_1/camera/front/detections',
            10
        )

        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.frame_count = 0
        self.last_log_time = time.time()

        self.get_logger().info(
            f'Subscribed to: {image_topic}'
        )
        self.get_logger().info(
            'Publishing detections: /uav_1/detections/person'
        )
        self.get_logger().info(
            'Publishing annotated image: '
            '/uav_1/camera/front/detections'
        )

    def image_to_bgr(self, msg):

        raw = np.frombuffer(msg.data, dtype=np.uint8)

        if msg.encoding in ('rgb8', 'bgr8'):
            channels = 3
        elif msg.encoding in ('rgba8', 'bgra8'):
            channels = 4
        elif msg.encoding == 'mono8':
            channels = 1
        else:
            raise ValueError(
                f'Unsupported image encoding: {msg.encoding}'
            )

        rows = raw.reshape(msg.height, msg.step)
        pixels = rows[:, :msg.width * channels]

        if channels == 1:
            image = pixels.reshape(
                msg.height, msg.width
            )
            return cv2.cvtColor(
                image, cv2.COLOR_GRAY2BGR
            )

        image = pixels.reshape(
            msg.height, msg.width, channels
        )

        if msg.encoding == 'rgb8':
            return cv2.cvtColor(
                image, cv2.COLOR_RGB2BGR
            )

        if msg.encoding == 'rgba8':
            return cv2.cvtColor(
                image, cv2.COLOR_RGBA2BGR
            )

        if msg.encoding == 'bgra8':
            return cv2.cvtColor(
                image, cv2.COLOR_BGRA2BGR
            )

        return image.copy()

    def publish_annotated_image(self, frame, header):

        output = Image()
        output.header = header
        output.height = frame.shape[0]
        output.width = frame.shape[1]
        output.encoding = 'bgr8'
        output.is_bigendian = 0
        output.step = frame.shape[1] * 3
        output.data = frame.tobytes()

        self.image_pub.publish(output)

    def image_callback(self, msg):

        try:
            frame = self.image_to_bgr(msg)

            results = self.model.predict(
                source=frame,
                classes=[0],
                conf=self.confidence,
                imgsz=self.image_size,
                device=self.device,
                verbose=False,
                max_det=20
            )

            result = results[0]
            detections = []

            if result.boxes is not None:
                for box in result.boxes:
                    xyxy = (
                        box.xyxy[0]
                        .detach()
                        .cpu()
                        .numpy()
                        .tolist()
                    )

                    confidence = float(
                        box.conf[0].detach().cpu().item()
                    )

                    detections.append({
                        'class': 'person',
                        'class_id': 0,
                        'confidence': round(confidence, 4),
                        'bbox': [
                            round(float(v), 2) for v in xyxy
                        ]
                    })

            payload = {
                'vehicle_id': 'uav_1',
                'source_topic': '/uav_1/camera/front/image',
                'stamp_sec': int(msg.header.stamp.sec),
                'stamp_nanosec': int(msg.header.stamp.nanosec),
                'image_width': int(msg.width),
                'image_height': int(msg.height),
                'person_count': len(detections),
                'detections': detections
            }

            output_msg = String()
            output_msg.data = json.dumps(payload)
            self.detection_pub.publish(output_msg)

            annotated = result.plot()
            self.publish_annotated_image(
                annotated, msg.header
            )

            self.frame_count += 1
            now = time.time()

            if now - self.last_log_time >= 2.0:
                self.get_logger().info(
                    f'Frames={self.frame_count}, '
                    f'persons={len(detections)}, '
                    f'confidence_threshold={self.confidence}'
                )
                self.last_log_time = now

        except Exception as exc:
            self.get_logger().error(
                f'Detection error: {exc}'
            )


def main(args=None):

    rclpy.init(args=args)
    node = YoloPersonDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
