"""Discard returns inside the measured chassis envelope."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):
    def __init__(self):
        super().__init__('navigation_scan_filter')
        self.output = self.create_publisher(LaserScan, '/scan_nav', 5)
        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.filter_scan, qos_profile_sensor_data)

    def filter_scan(self, scan):
        # Matches the zero-yaw base_link -> laser_frame transform in launch.
        for i, distance in enumerate(scan.ranges):
            if math.isfinite(distance):
                angle = scan.angle_min + i * scan.angle_increment
                x = distance * math.cos(angle) - 0.0046412
                y = distance * math.sin(angle)
                # 按车身长 30 cm、宽 20 cm 过滤自身回波。保留束的下标，避免改变后续点的角度。
                if abs(x) <= 0.15 and abs(y) <= 0.10:
                    scan.ranges[i] = math.nan
        self.output.publish(scan)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
