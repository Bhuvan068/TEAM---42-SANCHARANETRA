import math
import struct
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, String


class LidarNode(Node):

    def __init__(self):
        super().__init__('lidar_node')

        self.pointcloud_topic = '/drone/lidar/points'

        self.obstacle_pub = self.create_publisher(
            Float32MultiArray, '/drone/obstacle_distances', 10
        )
        self.lidar_status_pub = self.create_publisher(
            String, '/drone/lidar_status', 10
        )
        self.horizontal_status_pub = self.create_publisher(
            String, '/drone/horizontal_lidar_status', 10
        )
        self.down_status_pub = self.create_publisher(
            String, '/drone/down_lidar_status', 10
        )

        self.pointcloud_sub = self.create_subscription(
            PointCloud2,
            self.pointcloud_topic,
            self.pointcloud_callback,
            10
        )

        self.range_max = 30.0
        self.min_obstacle_distance = 0.25
        self.sensor_timeout = 0.5
        # The observed near-body returns are below the LiDAR plane.
        # Reject those low returns instead of treating the drone itself
        # as an obstacle in the horizontal sectors.
        self.obstacle_min_z = 0.02
        self.obstacle_max_z = 1.8

        self.last_message_time = None
        self.last_log_time = 0.0
        self.sector_names = ['front', 'right', 'rear', 'left']

        self.latest_distances = [-1.0] * 5

        self.create_timer(0.1, self.check_sensor_timeout)

        self.get_logger().info(
            f'3D LiDAR node started. Input: {self.pointcloud_topic}'
        )

    def publish_status(self, overall, horizontal, down):
        for publisher, value in (
            (self.lidar_status_pub, overall),
            (self.horizontal_status_pub, horizontal),
            (self.down_status_pub, down)
        ):
            msg = String()
            msg.data = value
            publisher.publish(msg)

    def publish_distances(self, distances):
        msg = Float32MultiArray()
        msg.data = [float(value) for value in distances]
        self.obstacle_pub.publish(msg)

    def get_xyz_field_offsets(self, msg):
        offsets = {}

        for field in msg.fields:
            if field.name in ('x', 'y', 'z'):
                if field.datatype != PointField.FLOAT32:
                    raise ValueError(
                        f'Field {field.name} is not FLOAT32'
                    )
                offsets[field.name] = field.offset

        if not all(name in offsets for name in ('x', 'y', 'z')):
            raise ValueError('PointCloud2 missing x, y, or z fields')

        return offsets

    def process_pointcloud(self, msg):
        offsets = self.get_xyz_field_offsets(msg)

        if msg.point_step <= 0 or msg.row_step <= 0:
            raise ValueError('Invalid PointCloud2 dimensions')

        if len(msg.data) < msg.row_step * msg.height:
            raise ValueError('Incomplete PointCloud2 data buffer')

        endian = '>' if msg.is_bigendian else '<'
        data = msg.data

        sector_ranges = {
            name: [] for name in self.sector_names
        }
        sector_counts = {
            name: 0 for name in self.sector_names
        }

        total_valid_points = 0

        for row in range(msg.height):
            row_base = row * msg.row_step

            for column in range(msg.width):
                base = row_base + column * msg.point_step

                x = struct.unpack_from(
                    endian + 'f', data, base + offsets['x']
                )[0]
                y = struct.unpack_from(
                    endian + 'f', data, base + offsets['y']
                )[0]
                z = struct.unpack_from(
                    endian + 'f', data, base + offsets['z']
                )[0]

                if not all(map(math.isfinite, (x, y, z))):
                    continue

                distance = math.hypot(x, y)

                if distance < self.min_obstacle_distance or distance > self.range_max:
                    continue

                total_valid_points += 1
                angle = math.degrees(math.atan2(y, x))

                if -45.0 <= angle < 45.0:
                    sector = 'front'
                elif -135.0 <= angle < -45.0:
                    sector = 'right'
                elif angle >= 135.0 or angle < -135.0:
                    sector = 'rear'
                else:
                    sector = 'left'

                sector_counts[sector] += 1

                if self.obstacle_min_z <= z <= self.obstacle_max_z:
                    sector_ranges[sector].append(distance)

        distances = []

        for sector in self.sector_names:
            if sector_counts[sector] == 0:
                distances.append(-1.0)
            elif sector_ranges[sector]:
                distances.append(min(sector_ranges[sector]))
            else:
                distances.append(self.range_max)

        # This LiDAR's vertical scan is not a dedicated ground-distance sensor.
        down_distance = -1.0
        distances.append(down_distance)

        # Require actual scan coverage in every horizontal sector.
        # sector_counts counts finite LiDAR returns before the height
        # filter, while sector_ranges contains obstacle-height returns.
        all_sectors_covered = all(
            sector_counts[name] >= 10 for name in self.sector_names
        )

        horizontal_healthy = (
            total_valid_points >= 100 and all_sectors_covered
        )
        down_healthy = False

        return (
            distances,
            horizontal_healthy,
            down_healthy,
            total_valid_points,
            sector_counts
        )

    def pointcloud_callback(self, msg):
        self.last_message_time = time.monotonic()

        try:
            (
                distances,
                horizontal_healthy,
                down_healthy,
                point_count,
                sector_counts
            ) = self.process_pointcloud(msg)

        except (ValueError, struct.error) as error:
            self.get_logger().error(
                f'PointCloud2 processing failed: {error}'
            )
            self.latest_distances = [-1.0] * 5
            self.publish_distances(self.latest_distances)
            self.publish_status('DEGRADED', 'DEGRADED', 'DEGRADED')
            return

        self.latest_distances = distances
        self.publish_distances(distances)

        horizontal_status = (
            'HEALTHY' if horizontal_healthy else 'DEGRADED'
        )
        down_status = 'HEALTHY' if down_healthy else 'DEGRADED'
        overall_status = (
            'HEALTHY' if horizontal_healthy else 'DEGRADED'
        )

        self.publish_status(
            overall_status, horizontal_status, down_status
        )

        now = time.monotonic()

        if now - self.last_log_time >= 1.0:
            self.last_log_time = now
            self.get_logger().info(
                f'Front={distances[0]:.2f}m | '
                f'Right={distances[1]:.2f}m | '
                f'Rear={distances[2]:.2f}m | '
                f'Left={distances[3]:.2f}m | '
                f'Down={distances[4]:.2f}m | '
                f'Points={point_count} | '
                f'Sectors={sector_counts} | '
                f'Horizontal={horizontal_status}'
            )

    def check_sensor_timeout(self):
        if self.last_message_time is None:
            self.publish_status('DEGRADED', 'DEGRADED', 'DEGRADED')
            return

        if time.monotonic() - self.last_message_time > self.sensor_timeout:
            self.latest_distances = [-1.0] * 5
            self.publish_distances(self.latest_distances)
            self.publish_status('DEGRADED', 'DEGRADED', 'DEGRADED')


def main(args=None):
    rclpy.init(args=args)
    node = LidarNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
