#!/usr/bin/env python3

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SwarmDemoSimulator(Node):

    def __init__(self):
        super().__init__('swarm_demo_simulator')

        self.states = {i: 'ONLINE' for i in range(4)}

        self.telemetry_pub = self.create_publisher(
            String, '/swarm/telemetry', 10
        )

        self.failure_sub = self.create_subscription(
            String,
            '/swarm/failure_command',
            self.failure_callback,
            10,
        )

        self.create_timer(0.5, self.publish_telemetry)

        self.get_logger().info(
            'SIMULATION ONLY: four virtual swarm members initialized ONLINE.'
        )
        self.get_logger().info(
            'Failure command: {"vehicle_id":1,"action":"FAIL"}'
        )

    def failure_callback(self, msg):
        try:
            command = json.loads(msg.data)
            vehicle_id = int(command['vehicle_id'])
            action = str(command['action']).upper()

            if vehicle_id not in self.states:
                raise ValueError('vehicle_id must be between 0 and 3')

            if action == 'FAIL':
                self.states[vehicle_id] = 'OFFLINE'
                self.get_logger().warning(
                    f'SIMULATED FAILURE: UAV{vehicle_id} is now OFFLINE.'
                )
            elif action == 'RECOVER':
                self.states[vehicle_id] = 'ONLINE'
                self.get_logger().info(
                    f'SIMULATED RECOVERY: UAV{vehicle_id} is ONLINE.'
                )
            else:
                raise ValueError('action must be FAIL or RECOVER')

        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().error(f'Invalid failure command: {exc}')

    def publish_telemetry(self):
        output = {
            'timestamp_monotonic': time.monotonic(),
            'simulation_only': True,
            'vehicles': [
                {
                    'vehicle_id': i,
                    'namespace': f'/uav_{i}',
                    'state': self.states[i],
                    'status_age_s': 0.0,
                    'position_age_s': 0.0,
                    'armed': False,
                    'nav_state': None,
                    'position_ned': None,
                }
                for i in range(4)
            ],
        }

        msg = String()
        msg.data = json.dumps(output)
        self.telemetry_pub.publish(msg)

        self.get_logger().info(
            'SIM TELEMETRY: ' +
            ' | '.join(f'UAV{i}: {self.states[i]}' for i in range(4))
        )


def main(args=None):
    rclpy.init(args=args)
    node = SwarmDemoSimulator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
