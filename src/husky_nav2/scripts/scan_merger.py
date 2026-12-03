#!/usr/bin/env python3
"""Merge two LaserScans with the same angular grid (front lidar + rear camera) into one: per-beam minimum.

Both inputs come from pointcloud_to_laserscan in base_link with angle_min/max = -pi/+pi and the same
angle_increment (see pointcloud_to_scan.launch.py), so beam i is the same direction in both.
Published on every front scan (header and timing of the front, which drives AMCL and the costmaps), with the
latest rear scan if it is younger than max_age. If the front is silent for more than max_age, the rear scans are
published alone, so the robot is never left without /scan.

    ros2 run husky_nav2 scan_merger.py
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


class ScanMerger(Node):
    def __init__(self):
        super().__init__('scan_merger')
        front = self.declare_parameter('front_topic', '/scan_front').value
        rear = self.declare_parameter('rear_topic', '/scan_rear').value
        out = self.declare_parameter('out_topic', '/scan').value
        self.max_age = float(self.declare_parameter('max_age', 0.5).value)
        self.pub = self.create_publisher(LaserScan, out, qos_profile_sensor_data)
        self.create_subscription(LaserScan, front, self.on_front, qos_profile_sensor_data)
        self.create_subscription(LaserScan, rear, self.on_rear, qos_profile_sensor_data)
        self.rear = self.front_t = None
        self.warned = False
        self.get_logger().info(f'{front} + {rear} -> {out} (per-beam min, max_age {self.max_age} s)')

    def age(self, t):
        return (self.get_clock().now() - t).nanoseconds * 1e-9

    def on_rear(self, m):
        self.rear = (m, self.get_clock().now())
        if self.front_t is None or self.age(self.front_t) > self.max_age:
            self.pub.publish(m)          # front silent: rear alone

    def on_front(self, m):
        self.front_t = self.get_clock().now()
        if self.rear is None or self.age(self.rear[1]) > self.max_age:
            self.pub.publish(m)          # rear silent: front alone
            return
        r = self.rear[0]
        if len(r.ranges) != len(m.ranges) or abs(r.angle_min - m.angle_min) > 1e-4 \
                or abs(r.angle_increment - m.angle_increment) > 1e-6:
            if not self.warned:
                self.get_logger().error(f'front and rear scans have different grids ({len(m.ranges)} vs '
                                        f'{len(r.ranges)} beams): publishing the front only')
                self.warned = True
            self.pub.publish(m)
            return
        out = LaserScan()
        out.header = m.header
        out.angle_min, out.angle_max, out.angle_increment = m.angle_min, m.angle_max, m.angle_increment
        out.time_increment, out.scan_time = 0.0, m.scan_time
        out.range_min = min(m.range_min, r.range_min)
        out.range_max = max(m.range_max, r.range_max)
        # fmin ignores NaN; inf (= nothing seen) loses against any real hit
        out.ranges = np.fmin(np.asarray(m.ranges, np.float32), np.asarray(r.ranges, np.float32)).tolist()
        self.pub.publish(out)


def main():
    rclpy.init()
    n = ScanMerger()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
