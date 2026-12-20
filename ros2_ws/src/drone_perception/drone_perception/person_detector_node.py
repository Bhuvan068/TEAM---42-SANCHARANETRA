#!/usr/bin/env python3

import json
import time

import cv2
import numpy as np
import rclpy
import torch

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from std_msgs.msg import String

from ultralytics import YOLO


class MultiCameraPersonDetector(Node):

    def __init__(self):
        super().__init__("multi_camera_person_detector")

        self.declare_parameter("model_path", "yolo26n.pt")
        self.declare_parameter("confidence", 0.25)
        self.declare_parameter("image_size", 640)
        self.declare_parameter("inference_interval", 0.03)

        model_path = self.get_parameter("model_path").value
        self.confidence = float(
            self.get_parameter("confidence").value
        )
        self.image_size = int(
            self.get_parameter("image_size").value
        )
        interval = float(
            self.get_parameter("inference_interval").value
        )

        if not torch.cuda.is_available():
            raise RuntimeError("CUDA GPU is not available")

        self.get_logger().info(
            f"Loading YOLO model: {model_path}"
        )

        self.model = YOLO(model_path)

        self.uav_ids = [1, 2, 3]

        self.latest_frames = {
            uav_id: None for uav_id in self.uav_ids
        }

        self.last_processed_stamp = {
            uav_id: None for uav_id in self.uav_ids
        }

        # Use private names: Node already owns
        # the public subscriptions and publishers properties.
        self._camera_subscriptions = []
        self._detection_publishers = {}

        for uav_id in self.uav_ids:

            camera_topic = (
                f"/uav_{uav_id}/camera/front/image"
            )

            detection_topic = (
                f"/uav_{uav_id}/detections"
            )

            subscription = self.create_subscription(
                Image,
                camera_topic,
                lambda msg, uid=uav_id:
                    self.image_callback(msg, uid),
                qos_profile_sensor_data
            )

            publisher = self.create_publisher(
                String,
                detection_topic,
                10
            )

            self._camera_subscriptions.append(subscription)

            self._detection_publishers[uav_id] = publisher

            self.get_logger().info(
                f"Camera input: {camera_topic}"
            )

            self.get_logger().info(
                f"Detection output: {detection_topic}"
            )

        self.next_uav_index = 0

        self.processed_count = {
            i: 0 for i in self.uav_ids
        }

        self.last_report_time = time.monotonic()

        self.timer = self.create_timer(
            interval,
            self.process_next_frame
        )

        self.get_logger().info(
            "Multi-camera YOLO detector initialized."
        )

        self.get_logger().info(
            f"GPU: {torch.cuda.get_device_name(0)}"
        )

    def image_callback(self, msg, uav_id):
        # Keep only the newest frame for each UAV.
        self.latest_frames[uav_id] = msg

    def convert_image(self, msg):

        encoding = msg.encoding.lower()

        if encoding not in (
            "rgb8", "bgr8", "rgba8", "bgra8"
        ):
            raise ValueError(
                f"Unsupported image encoding: {encoding}"
            )

        channels = 4 if encoding in (
            "rgba8", "bgra8"
        ) else 3

        raw = np.frombuffer(
            msg.data,
            dtype=np.uint8
        )

        if msg.step < msg.width * channels:
            raise ValueError(
                f"Invalid image step: {msg.step}"
            )

        image = raw.reshape(
            msg.height,
            msg.step
        )

        image = image[:, :msg.width * channels]

        image = image.reshape(
            msg.height,
            msg.width,
            channels
        )

        if encoding == "rgb8":
            image = cv2.cvtColor(
                image, cv2.COLOR_RGB2BGR
            )

        elif encoding == "rgba8":
            image = cv2.cvtColor(
                image, cv2.COLOR_RGBA2BGR
            )

        elif encoding == "bgra8":
            image = cv2.cvtColor(
                image, cv2.COLOR_BGRA2BGR
            )

        return np.ascontiguousarray(image)

    def process_next_frame(self):

        uav_id = self.uav_ids[self.next_uav_index]

        self.next_uav_index = (
            self.next_uav_index + 1
        ) % len(self.uav_ids)

        msg = self.latest_frames[uav_id]

        if msg is None:
            return

        stamp = (
            msg.header.stamp.sec,
            msg.header.stamp.nanosec
        )

        if stamp == self.last_processed_stamp[uav_id]:
            return

        self.last_processed_stamp[uav_id] = stamp

        start_time = time.perf_counter()

        try:
            frame = self.convert_image(msg)

            results = self.model.predict(
                source=frame,
                device=0,
                imgsz=self.image_size,
                conf=self.confidence,
                verbose=False
            )

            result = results[0]
            detections = []

            if result.boxes is not None:

                for box in result.boxes:

                    class_id = int(box.cls.item())

                    class_name = self.model.names[class_id]

                    confidence = float(box.conf.item())

                    coordinates = [
                        round(float(value), 2)
                        for value in box.xyxy[0].tolist()
                    ]

                    detections.append({
                        "class_id": class_id,
                        "class_name": class_name,
                        "confidence": round(confidence, 4),
                        "bbox_xyxy": coordinates
                    })

            inference_ms = (
                time.perf_counter() - start_time
            ) * 1000.0

            person_count = sum(
                1 for detection in detections
                if detection["class_name"].lower() == "person"
            )

            payload = {
                "uav_id": uav_id,
                "timestamp": {
                    "sec": stamp[0],
                    "nanosec": stamp[1]
                },
                "frame_id": msg.header.frame_id,
                "image_width": msg.width,
                "image_height": msg.height,
                "inference_ms": round(inference_ms, 2),
                "person_count": person_count,
                "detections": detections
            }

            output = String()
            output.data = json.dumps(payload)

            self._detection_publishers[uav_id].publish(
                output
            )

            self.processed_count[uav_id] += 1

            now = time.monotonic()

            if now - self.last_report_time >= 5.0:

                self.get_logger().info(
                    "Processed frames in last interval: "
                    + str(self.processed_count)
                )

                self.processed_count = {
                    i: 0 for i in self.uav_ids
                }

                self.last_report_time = now

        except Exception as exc:

            self.get_logger().error(
                f"UAV{uav_id} detection failed: {exc}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = MultiCameraPersonDetector()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
