#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


def _is_open_ray(r: float) -> bool:
    return r < 0.0 or math.isinf(r)


class ScanSanitizer(Node):
    def __init__(self):
        super().__init__('scan_sanitizer')

        input_topic = self.declare_parameter('input_topic', '/sim_2d_lidar/scan').value
        output_topic = self.declare_parameter('output_topic', '/sim_2d_lidar/scan_clean').value
        self.min_valid_range = float(self.declare_parameter('min_valid_range', 0.85).value)
        # Strictly between slam_toolbox max_laser_range (29.0) and scan.range_max (30.0)
        self.clear_range = float(self.declare_parameter('clear_range', 29.5).value)
        self.min_open_sector_rays = int(self.declare_parameter('min_open_sector_rays', 20).value)
        self.edge_guard_rays = int(self.declare_parameter('edge_guard_rays', 3).value)
        pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(LaserScan, output_topic, pub_qos)
        self.sub = self.create_subscription(
            LaserScan, input_topic, self.cb, qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Sanitizing {input_topic} -> {output_topic} '
            f'(min_valid={self.min_valid_range}m, clear={self.clear_range}m, '
            f'min_sector={self.min_open_sector_rays}, guard={self.edge_guard_rays})'
        )

    def cb(self, msg: LaserScan):
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = self.min_valid_range
        out.range_max = msg.range_max
        out.intensities = msg.intensities

        raw = msg.ranges
        n = len(raw)
        if n == 0:
            out.ranges = []
            self.pub.publish(out)
            return

        nan = float('nan')
        min_r = self.min_valid_range
        max_r = msg.range_max
        clear_val = min(self.clear_range, max_r - 0.5)
        min_sector = self.min_open_sector_rays
        guard = self.edge_guard_rays

        # Wrap sectors across index n-1 -> 0 only for full 360-degree scans
        fov = abs(msg.angle_max - msg.angle_min)
        is_full_360 = fov >= (2.0 * math.pi - 2.0 * abs(msg.angle_increment))

        offset = 0
        if is_full_360:
            first_non_open = next((idx for idx, r in enumerate(raw) if not _is_open_ray(r)), None)
            if first_non_open is None:
                out.ranges = [clear_val] * n
                self.pub.publish(out)
                return
            offset = first_non_open

        cleaned = [nan] * n
        k = 0
        while k < n:
            idx = (offset + k) % n
            r = raw[idx]
            if _is_open_ray(r):
                run_start = k
                while k < n and _is_open_ray(raw[(offset + k) % n]):
                    k += 1
                if (k - run_start) >= min_sector:
                    for step in range(run_start + guard, k - guard):
                        cleaned[(offset + step) % n] = clear_val
            else:
                if not math.isnan(r) and min_r <= r <= max_r:
                    cleaned[idx] = r
                k += 1

        out.ranges = cleaned
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanSanitizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
