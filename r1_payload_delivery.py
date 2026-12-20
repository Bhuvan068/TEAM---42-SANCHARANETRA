#!/usr/bin/env python3

import json
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String


WORLD = "village"

DRONE = "uav_0"
DETECTION_TOPIC = "/uav_1/detections/person"

ALTITUDE = 5.0
DELIVERY_ALTITUDE = 2.5
APPROACH_OFFSET = 1.5

# Actual starting pose in the current Gazebo world.
HOME = {
    "uav_0": (-12.0, -12.0),
}

# Gazebo ground-truth target position.
# This is not calculated from the YOLO bounding box.
TARGETS = {
    "person_2": (20.0, -12.0),
}

SERVICE_TIMEOUT = 15


def gazebo_service(args, attempts=5):
    for attempt in range(1, attempts + 1):
        try:
            result = subprocess.run(
                args,
                capture_output=True,
                text=True,
                timeout=SERVICE_TIMEOUT + 5,
            )

            output = result.stdout + result.stderr

            if result.returncode == 0 and "data: true" in output:
                print("Gazebo service: SUCCESS")
                return

            print(
                f"Gazebo service attempt {attempt}/{attempts}: "
                f"{output.strip()}"
            )

        except subprocess.TimeoutExpired:
            print(f"Gazebo service attempt {attempt}: timeout")

        time.sleep(1)

    raise RuntimeError("Gazebo service failed after retries")


def move_drone(x, y, z):
    request = (
        f'pose {{ name: "{DRONE}" '
        f'position {{ x: {x:.3f} y: {y:.3f} z: {z:.3f} }} '
        f'orientation {{ w: 1 }} }}'
    )

    print(
        f"[UAV0] Moving to "
        f"x={x:.2f}, y={y:.2f}, z={z:.2f}"
    )

    gazebo_service([
        "gz", "service",
        "-s", f"/world/{WORLD}/set_pose_vector",
        "--reqtype", "gz.msgs.Pose_V",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", str(SERVICE_TIMEOUT * 1000),
        "--req", request,
    ])


def release_kit(person, x, y):
    name = f"supply_kit_{person}_{int(time.time())}"

    sdf = f"""
    <sdf version='1.9'>
      <model name='{name}'>
        <static>false</static>
        <self_collide>false</self_collide>
        <pose>{x} {y} 2.5 0 0 0</pose>
        <link name='kit_link'>
          <gravity>true</gravity>
          <inertial>
            <mass>0.5</mass>
            <inertia>
              <ixx>0.02</ixx>
              <iyy>0.02</iyy>
              <izz>0.02</izz>
            </inertia>
          </inertial>
          <collision name='kit_collision'>
            <geometry>
              <box><size>0.35 0.35 0.25</size></box>
            </geometry>
          </collision>
          <visual name='kit_visual'>
            <geometry>
              <box><size>0.35 0.35 0.25</size></box>
            </geometry>
            <material>
              <ambient>0.1 0.9 0.1 1</ambient>
              <diffuse>0.1 0.9 0.1 1</diffuse>
            </material>
          </visual>
        </link>
      </model>
    </sdf>
    """

    request = (
        "sdf: "
        + '"'
        + sdf.replace("\\", "\\\\")
             .replace('"', '\\"')
             .replace("\n", "")
        + '"'
    )

    print(f"[PAYLOAD] Creating visible supply kit: {name}")

    gazebo_service([
        "gz", "service",
        "-s", f"/world/{WORLD}/create",
        "--reqtype", "gz.msgs.EntityFactory",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", str(SERVICE_TIMEOUT * 1000),
        "--req", request,
    ])

    print("[PAYLOAD] Supply kit spawned successfully.")


class DetectionListener(Node):

    def __init__(self):
        super().__init__("r1_delivery_detection_listener")

        self.detection_event = threading.Event()
        self.lock = threading.Lock()
        self.armed = True

        self.subscription = self.create_subscription(
            String,
            DETECTION_TOPIC,
            self.detection_callback,
            10,
        )

        print(f"[VISION] Listening: {DETECTION_TOPIC}")

    def detection_callback(self, msg):
        try:
            data = json.loads(msg.data)
            count = int(data.get("person_count", 0))

            if count <= 0:
                return

            detections = data.get("detections", [])
            valid = [
                d for d in detections
                if d.get("class") == "person"
                and float(d.get("confidence", 0)) >= 0.35
            ]

            if not valid:
                return

            with self.lock:
                if not self.armed:
                    return

                self.armed = False

                best = max(
                    valid,
                    key=lambda d: float(d.get("confidence", 0))
                )

                confidence = float(best["confidence"])

                print("\n========== PERSON DETECTED ==========")
                print(f"Source UAV: uav_1")
                print(f"Confidence: {confidence:.2%}")
                print(f"Bounding box: {best.get('bbox')}")
                print(f"Image: {data.get('image_width')}x"
                      f"{data.get('image_height')}")
                print("Simulator target: person_2")
                print("Location source: Gazebo ground truth")
                print("=====================================")

                self.detection_event.set()

        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"Invalid detection message: {exc}")


def deliver(person):
    target_x, target_y = TARGETS[person]

    home_x, home_y = HOME[DRONE]

    approach_x = target_x + APPROACH_OFFSET
    approach_y = target_y

    print("\n========== DELIVERY MISSION START ==========")
    print(f"Delivery UAV: {DRONE}")
    print(f"Target: {person}")
    print(f"Target ground-truth location: {target_x}, {target_y}")

    try:
        print("\n[1/6] Travelling to target at safe altitude...")
        move_drone(approach_x, approach_y, ALTITUDE)
        time.sleep(2)

        print("\n[2/6] Descending to delivery altitude...")
        move_drone(approach_x, approach_y, DELIVERY_ALTITUDE)
        time.sleep(2)

        print("\n[3/6] Releasing supply kit...")
        release_kit(person, target_x, target_y)
        time.sleep(3)

        print("\n[4/6] Payload release confirmed in Gazebo.")

        print("\n[5/6] Climbing to safe altitude...")
        move_drone(approach_x, approach_y, ALTITUDE)
        time.sleep(2)

        print("\n[6/6] Returning to home...")
        move_drone(home_x, home_y, ALTITUDE)

        print("\n========== DELIVERY COMPLETED ==========")
        print(f"Target: {person}")
        print("Payload: SIMULATED KIT")
        print("Return-to-home command: SENT")
        print("========================================")

    except Exception as exc:
        print(f"\nDELIVERY ERROR: {exc}")
        print(
            "[SAFETY] Automatic continuation stopped. "
            "Inspect Gazebo before issuing another command."
        )
        raise


def main():
    rclpy.init()

    node = DetectionListener()

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    executor_thread = threading.Thread(
        target=executor.spin,
        daemon=False,
    )
    executor_thread.start()

    print("\n============================================")
    print(" R1 SWARM PAYLOAD DELIVERY CONTROLLER")
    print("============================================")
    print("Detection UAV : uav_1")
    print("Delivery UAV  : uav_0")
    print("Target        : person_2")
    print("Authorization : MANUAL")
    print("--------------------------------------------")
    print("Waiting for a real YOLO person detection...")
    print("============================================")

    try:
        while rclpy.ok():
            if not node.detection_event.wait(timeout=0.5):
                continue

            print("\n[DELIVERY UAV] Delivery request received.")
            print("[DELIVERY UAV] Target location: Gazebo ground truth")
            print("[DELIVERY UAV] Target: person_2")
            print("[OPERATOR] Authorize simulated payload release?")
            print("Type GO to authorize or CANCEL to stop.")

            while True:
                command = input("\nOperator authorization: ").strip().upper()

                if command == "GO":
                    print("\n[OPERATOR] GO AUTHORIZED")
                    deliver("person_2")
                    return

                if command == "CANCEL":
                    print("[OPERATOR] Delivery cancelled.")
                    return

                print("Invalid command. Enter GO or CANCEL.")

    except KeyboardInterrupt:
        print("\nController interrupted.")

    finally:
        print("[ROS] Stopping executor...")
        executor.shutdown(timeout_sec=5.0)
        executor_thread.join(timeout=5.0)

        if executor_thread.is_alive():
            print("[ROS] WARNING: executor thread did not stop cleanly.")

        executor.remove_node(node)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        print("[ROS] Controller shutdown complete.")


if __name__ == "__main__":
    main()
