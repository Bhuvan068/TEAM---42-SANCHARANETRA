import json
import math
import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String


def percentile(values, fraction):
    """Return a linearly interpolated percentile."""
    if not values:
        return None

    ordered = sorted(values)
    position = fraction * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))

    if lower == upper:
        return ordered[lower]

    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def classify_sector(x, y):
    """Classify a point using the LiDAR frame: +X forward, +Y left."""
    angle = math.degrees(math.atan2(y, x))

    if -45.0 <= angle < 45.0:
        return 'front'
    if -135.0 <= angle < -45.0:
        return 'right'
    if angle >= 135.0 or angle < -135.0:
        return 'rear'
    return 'left'


class SwarmLidarAssessmentNode(Node):

    def __init__(self):
        super().__init__('swarm_lidar_assessment_node')

        self.declare_parameter('vehicle_ids', [1, 2, 3])
        self.declare_parameter('range_min', 0.35)
        self.declare_parameter('range_max', 30.0)
        self.declare_parameter('obstacle_z_min', -0.25)
        self.declare_parameter('obstacle_z_max', 1.8)
        self.declare_parameter('sensor_timeout', 0.75)
        self.declare_parameter('minimum_valid_points', 100)
        self.declare_parameter('minimum_sector_points', 5)

        self.vehicle_ids = list(
            self.get_parameter('vehicle_ids').value
        )
        self.range_min = float(
            self.get_parameter('range_min').value
        )
        self.range_max = float(
            self.get_parameter('range_max').value
        )
        self.obstacle_z_min = float(
            self.get_parameter('obstacle_z_min').value
        )
        self.obstacle_z_max = float(
            self.get_parameter('obstacle_z_max').value
        )
        self.sensor_timeout = float(
            self.get_parameter('sensor_timeout').value
        )
        self.minimum_valid_points = int(
            self.get_parameter('minimum_valid_points').value
        )
        self.minimum_sector_points = int(
            self.get_parameter('minimum_sector_points').value
        )

        if not self.vehicle_ids:
            raise ValueError('vehicle_ids cannot be empty')

        if not (0.0 < self.range_min < self.range_max):
            raise ValueError('Invalid LiDAR range limits')

        if self.obstacle_z_min >= self.obstacle_z_max:
            raise ValueError('Invalid obstacle height limits')

        self.sectors = ('front', 'right', 'rear', 'left')
        self.last_message_time = {}
        self.last_publish_time = {}
        self.last_stamp = {}
        self._lidar_subscriptions = []
        self._assessment_publishers = {}

        for uav_id in self.vehicle_ids:
            topic = f'/uav_{uav_id}/lidar/points'
            output = f'/uav_{uav_id}/lidar/assessment'

            self._assessment_publishers[uav_id] = self.create_publisher(
                String, output, 10
            )

            subscription = self.create_subscription(
                PointCloud2,
                topic,
                lambda msg, vehicle=uav_id:
                    self.pointcloud_callback(vehicle, msg),
                10
            )
            self._lidar_subscriptions.append(subscription)

            self.last_message_time[uav_id] = None
            self.last_publish_time[uav_id] = 0.0
            self.last_stamp[uav_id] = None

            self.get_logger().info(
                f'UAV{uav_id}: {topic} -> {output}'
            )

        self.create_timer(0.2, self.check_sensor_health)

        self.get_logger().info(
            'Swarm LiDAR assessment initialized. '
            f'Vehicles={self.vehicle_ids}, '
            f'range={self.range_min:.2f}-{self.range_max:.1f}m'
        )

    def get_field_offsets(self, msg):
        offsets = {}

        for field in msg.fields:
            if field.name in ('x', 'y', 'z'):
                if field.datatype != PointField.FLOAT32:
                    raise ValueError(
                        f'{field.name} must be FLOAT32'
                    )
                offsets[field.name] = field.offset

        if set(offsets) != {'x', 'y', 'z'}:
            raise ValueError('Missing x/y/z point fields')

        for name, offset in offsets.items():
            if offset < 0 or offset + 4 > msg.point_step:
                raise ValueError(
                    f'Invalid {name} offset: {offset}'
                )

        if msg.point_step < 12:
            raise ValueError('Invalid point_step')

        return offsets

    def process_pointcloud(self, msg):
        offsets = self.get_field_offsets(msg)

        if msg.width <= 0 or msg.height <= 0:
            raise ValueError('Empty point cloud')

        if msg.row_step < msg.width * msg.point_step:
            raise ValueError('Invalid row_step')

        if len(msg.data) < msg.row_step * msg.height:
            raise ValueError('Incomplete point cloud data')

        endian = '>' if msg.is_bigendian else '<'
        data = msg.data

        sector_ranges = {name: [] for name in self.sectors}
        sector_counts = {name: 0 for name in self.sectors}
        sector_obstacle_counts = {
            name: 0 for name in self.sectors
        }

        total_valid = 0
        obstacle_points = 0
        ground_return_count = 0
        ground_z_values = []

        for row in range(msg.height):
            row_base = row * msg.row_step

            for column in range(msg.width):
                base = row_base + column * msg.point_step

                x, y, z = struct.unpack_from(
                    endian + 'fff',
                    data,
                    base + offsets['x']
                )

                if not all(map(math.isfinite, (x, y, z))):
                    continue

                distance = math.hypot(x, y)

                # Reject sensor-body returns and out-of-range returns.
                if not self.range_min <= distance <= self.range_max:
                    continue

                total_valid += 1
                sector = classify_sector(x, y)
                sector_counts[sector] += 1

                # Preliminary ground-return statistics only.
                if z < self.obstacle_z_min:
                    ground_return_count += 1
                    ground_z_values.append(z)

                # Only returns in this vertical band are considered
                # potential horizontal obstacles.
                if self.obstacle_z_min <= z <= self.obstacle_z_max:
                    sector_ranges[sector].append(distance)
                    sector_obstacle_counts[sector] += 1
                    obstacle_points += 1

        sector_results = {}

        for sector in self.sectors:
            values = sector_ranges[sector]

            sector_results[sector] = {
                'distance_m': (
                    round(percentile(values, 0.05), 3)
                    if values else self.range_max
                ),
                'nearest_m': (
                    round(min(values), 3) if values else None
                ),
                'valid_returns': sector_counts[sector],
                'obstacle_returns': sector_obstacle_counts[sector],
                'obstacle_detected': bool(values)
            }

        sector_coverage = all(
            sector_counts[name] >= self.minimum_sector_points
            for name in self.sectors
        )

        healthy = (
            total_valid >= self.minimum_valid_points
            and sector_coverage
        )

        return {
            'sensor_status': 'HEALTHY' if healthy else 'DEGRADED',
            'valid_points': total_valid,
            'obstacle_points': obstacle_points,
            'sector_coverage': sector_coverage,
            'sectors': sector_results,
            'preliminary_ground_returns': {
                'count': ground_return_count,
                'mean_z_m': (
                    round(
                        sum(ground_z_values) / len(ground_z_values), 3
                    )
                    if ground_z_values else None
                ),
                'terrain_classification': 'NOT_IMPLEMENTED'
            }
        }

    def publish_result(self, uav_id, result):
        msg = String()
        msg.data = json.dumps(result, separators=(',', ':'))
        self._assessment_publishers[uav_id].publish(msg)

    def pointcloud_callback(self, uav_id, msg):
        now = time.monotonic()
        self.last_message_time[uav_id] = now

        try:
            result = self.process_pointcloud(msg)

        except (ValueError, struct.error) as error:
            self.get_logger().error(
                f'UAV{uav_id} point cloud error: {error}'
            )
            result = {
                'uav_id': uav_id,
                'sensor_status': 'DEGRADED',
                'error': str(error)
            }

        result['uav_id'] = uav_id
        result['frame_id'] = msg.header.frame_id
        result['stamp_sec'] = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        self.publish_result(uav_id, result)

        if now - self.last_publish_time[uav_id] >= 1.0:
            self.last_publish_time[uav_id] = now

            if 'sectors' in result:
                sectors = result['sectors']
                self.get_logger().info(
                    f'UAV{uav_id} '
                    f'F={sectors["front"]["distance_m"]:.2f}m '
                    f'R={sectors["right"]["distance_m"]:.2f}m '
                    f'B={sectors["rear"]["distance_m"]:.2f}m '
                    f'L={sectors["left"]["distance_m"]:.2f}m '
                    f'Points={result["valid_points"]} '
                    f'Status={result["sensor_status"]}'
                )

    def check_sensor_health(self):
        now = time.monotonic()

        for uav_id in self.vehicle_ids:
            last = self.last_message_time[uav_id]

            if last is None or now - last > self.sensor_timeout:
                result = {
                    'uav_id': uav_id,
                    'sensor_status': 'STALE',
                    'valid_points': 0,
                    'error': 'No recent point cloud received'
                }
                self.publish_result(uav_id, result)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmLidarAssessmentNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
