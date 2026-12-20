import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from px4_msgs.msg import VehicleLocalPosition, VehicleStatus


class SwarmTelemetryMonitor(Node):

    def __init__(self):
        super().__init__('swarm_telemetry_monitor')

        self.declare_parameter('vehicle_count', 4)
        self.declare_parameter('telemetry_timeout', 2.0)

        self.vehicle_count = int(
            self.get_parameter('vehicle_count').value
        )
        self.telemetry_timeout = float(
            self.get_parameter('telemetry_timeout').value
        )

        if self.vehicle_count < 1 or self.vehicle_count > 4:
            raise ValueError('vehicle_count must be between 1 and 4')

        self.qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.vehicles = {}

        for vehicle_id in range(self.vehicle_count):
            namespace = f'/uav_{vehicle_id}'

            self.vehicles[vehicle_id] = {
                'last_status': None,
                'last_position': None,
                'status': None,
                'position': None,
            }

            self.create_subscription(
                VehicleStatus,
                f'{namespace}/fmu/out/vehicle_status_v4',
                lambda msg, i=vehicle_id: self.status_callback(i, msg),
                self.qos,
            )

            self.create_subscription(
                VehicleLocalPosition,
                f'{namespace}/fmu/out/vehicle_local_position_v1',
                lambda msg, i=vehicle_id: self.position_callback(i, msg),
                self.qos,
            )

        self.telemetry_pub = self.create_publisher(
            # JSON status for dashboard and coordinator integration.
            __import__('std_msgs.msg', fromlist=['String']).String,
            '/swarm/telemetry',
            10,
        )

        self.create_timer(0.5, self.publish_telemetry)

        self.get_logger().info(
            f'Monitoring {self.vehicle_count} PX4 namespaces.'
        )
        self.get_logger().info(
            f'Telemetry timeout: {self.telemetry_timeout:.1f} seconds.'
        )
        self.get_logger().info(
            'No arming, takeoff, or movement commands are sent.'
        )

    def status_callback(self, vehicle_id, msg):
        vehicle = self.vehicles[vehicle_id]
        vehicle['last_status'] = time.monotonic()
        vehicle['status'] = msg

    def position_callback(self, vehicle_id, msg):
        vehicle = self.vehicles[vehicle_id]
        vehicle['last_position'] = time.monotonic()
        vehicle['position'] = msg

    def publish_telemetry(self):
        from std_msgs.msg import String

        now = time.monotonic()
        output = {
            'timestamp_monotonic': now,
            'vehicles': [],
        }

        for vehicle_id, vehicle in self.vehicles.items():
            status_age = (
                now - vehicle['last_status']
                if vehicle['last_status'] is not None
                else None
            )
            position_age = (
                now - vehicle['last_position']
                if vehicle['last_position'] is not None
                else None
            )

            status_fresh = (
                status_age is not None
                and status_age <= self.telemetry_timeout
            )
            position_fresh = (
                position_age is not None
                and position_age <= self.telemetry_timeout
            )

            if status_fresh and position_fresh:
                state = 'ONLINE'
            elif status_fresh or position_fresh:
                state = 'STALE'
            else:
                state = 'OFFLINE'

            status_msg = vehicle['status']
            position_msg = vehicle['position']

            entry = {
                'vehicle_id': vehicle_id,
                'namespace': f'/uav_{vehicle_id}',
                'state': state,
                'status_age_s': status_age,
                'position_age_s': position_age,
                'armed': (
                    bool(status_msg.arming_state ==
                         VehicleStatus.ARMING_STATE_ARMED)
                    if status_msg is not None and status_fresh
                    else None
                ),
                'nav_state': (
                    int(status_msg.nav_state)
                    if status_msg is not None and status_fresh
                    else None
                ),
                'position_ned': (
                    {
                        'north': float(position_msg.x),
                        'east': float(position_msg.y),
                        'down': float(position_msg.z),
                    }
                    if (
                        position_msg is not None
                        and position_fresh
                        and position_msg.xy_valid
                        and position_msg.z_valid
                    )
                    else None
                ),
            }

            output['vehicles'].append(entry)

        message = String()
        message.data = json.dumps(output)
        self.telemetry_pub.publish(message)

        summary = ' | '.join(
            f"UAV{v['vehicle_id']}: {v['state']}"
            for v in output['vehicles']
        )
        self.get_logger().info(summary)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmTelemetryMonitor()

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
