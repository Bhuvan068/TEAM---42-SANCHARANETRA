import math
from collections import deque

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray, String

from drone_perception.navigation_state_machine import NavigationStateMachine


class NavigationNode(Node):

    def __init__(self):
        super().__init__('navigation_node')

        self.horizontal_status = None
        self.last_distance_time = None
        self.last_status_time = None

        self.sensor_timeout_ns = 500_000_000

        self.stop_distance = 1.5
        self.caution_distance = 3.0
        self.turn_clearance = 2.5
        self.clearance_hysteresis = 1.0

        self.horizontal_names = ['front', 'right', 'rear', 'left']

        self.history = {
            name: deque(maxlen=5)
            for name in self.horizontal_names
        }

        self.filtered_distances = None

        self.distance_sub = self.create_subscription(
            Float32MultiArray,
            '/drone/obstacle_distances',
            self.distance_callback,
            10
        )

        self.status_sub = self.create_subscription(
            String,
            '/drone/horizontal_lidar_status',
            self.status_callback,
            10
        )

        self.decision_pub = self.create_publisher(
            String,
            '/drone/navigation_decision',
            10
        )

        self.state_machine = NavigationStateMachine()
        self.timer = self.create_timer(0.1, self.navigation_loop)

        self.log_counter = 0

        self.get_logger().info('Navigation decision node started.')
        self.get_logger().info('Horizontal median filter: 5 samples.')
        self.get_logger().info('Turn clearance hysteresis: 1.0 m.')
        self.get_logger().info('Downward LiDAR is not required for horizontal navigation.')

    def distance_callback(self, msg):
        if len(msg.data) != 5:
            self.filtered_distances = None
            for history in self.history.values():
                history.clear()
            return

        horizontal_values = [
            float(value) for value in msg.data[:4]
        ]

        if not all(
            math.isfinite(value) and value > 0.0
            for value in horizontal_values
        ):
            self.filtered_distances = None
            for history in self.history.values():
                history.clear()
            self.last_distance_time = self.get_clock().now().nanoseconds
            return

        for name, value in zip(
            self.horizontal_names,
            horizontal_values
        ):
            self.history[name].append(value)

        if all(
            len(self.history[name]) == 5
            for name in self.horizontal_names
        ):
            self.filtered_distances = {
                name: float(sorted(self.history[name])[2])
                for name in self.horizontal_names
            }
        else:
            self.filtered_distances = None

        self.last_distance_time = self.get_clock().now().nanoseconds

    def status_callback(self, msg):
        self.horizontal_status = msg.data.strip().upper()
        self.last_status_time = self.get_clock().now().nanoseconds

    def is_fresh(self, timestamp, now):
        return (
            timestamp is not None
            and 0 <= now - timestamp <= self.sensor_timeout_ns
        )

    def get_decision(self):
        now = self.get_clock().now().nanoseconds

        if not self.is_fresh(self.last_distance_time, now):
            return 'HOLD', 'Distance data missing or stale'

        if not self.is_fresh(self.last_status_time, now):
            return 'HOLD', 'Horizontal LiDAR status stale'

        if self.horizontal_status != 'HEALTHY':
            return 'HOLD', 'Horizontal LiDAR degraded'

        if self.filtered_distances is None:
            return 'HOLD', 'Waiting for five valid horizontal samples'

        front = self.filtered_distances['front']
        right = self.filtered_distances['right']
        rear = self.filtered_distances['rear']
        left = self.filtered_distances['left']

        if not all(
            math.isfinite(d) and d > 0.0
            for d in (front, right, rear, left)
        ):
            return 'HOLD', 'Invalid filtered horizontal measurement'

        left_safe = left >= self.turn_clearance
        right_safe = right >= self.turn_clearance
        rear_safe = rear >= self.turn_clearance

        # If the front is blocked, use a clear side first.
        # Reverse is considered only when BOTH sides are blocked.
        if front <= self.caution_distance:

            if left_safe and not right_safe:
                return 'TURN_LEFT', 'Front blocked; left route is clear'

            if right_safe and not left_safe:
                return 'TURN_RIGHT', 'Front blocked; right route is clear'

            if left_safe and right_safe:
                current = self.state_machine.state

                if current == 'TURN_LEFT':
                    if right > left + self.clearance_hysteresis:
                        return 'TURN_RIGHT', 'Right side is significantly clearer'
                    return 'TURN_LEFT', 'Maintaining left turn'

                if current == 'TURN_RIGHT':
                    if left > right + self.clearance_hysteresis:
                        return 'TURN_LEFT', 'Left side is significantly clearer'
                    return 'TURN_RIGHT', 'Maintaining right turn'

                if abs(left - right) <= self.clearance_hysteresis:
                    return 'TURN_LEFT', 'Similar clearance; deterministic left choice'

                if left > right:
                    return 'TURN_LEFT', 'Left side has greater clearance'

                return 'TURN_RIGHT', 'Right side has greater clearance'

            # Both sides are blocked. The rear must be independently clear.
            if not left_safe and not right_safe:
                if rear_safe:
                    return 'BACKWARD', (
                        'Front and both sides blocked; rear clearance confirmed'
                    )

                return 'HOLD', (
                    'U-shaped trap; rear is blocked or insufficiently clear'
                )

        return 'FORWARD', 'Front path is clear'

    def navigation_loop(self):
        candidate, candidate_reason = self.get_decision()

        decision, reason = self.state_machine.update(
            candidate,
            candidate_reason
        )

        msg = String()
        msg.data = decision
        self.decision_pub.publish(msg)

        self.log_counter += 1

        if self.log_counter >= 10:
            self.log_counter = 0
            self.get_logger().info(
                f'STATE: {decision} | REASON: {reason}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()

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
