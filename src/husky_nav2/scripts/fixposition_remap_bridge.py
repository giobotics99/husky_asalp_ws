#!/usr/bin/env python3
"""Odometry input of the Clearpath EKF (odom -> base_link).

The robot EKF (ekf_node) reads /a300_00062/sensors/ins_0/xvn/odometry_enu_nav2. This node fills that topic from
  - source:=wheels       /a300_00062/platform/odom (wheel odometry): indoors, the Fixposition is not initialised
                         without GNSS and its odometry stays still, so the robot does not move in the map;
  - source:=fixposition  /a300_00062/sensors/ins_0/xvn/odometry_enu (outdoors, with GNSS),
rewriting frame_id = odom and child_frame_id = base_link (REP-105).

    ros2 run husky_nav2 fixposition_remap_bridge.py --ros-args -p source:=wheels
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

SOURCES = {
    'wheels': '/a300_00062/platform/odom',
    'fixposition': '/a300_00062/sensors/ins_0/xvn/odometry_enu',
}


class FixpositionRemapBridge(Node):

    def __init__(self):
        super().__init__('fixposition_remap_bridge')
        source = self.declare_parameter('source', 'wheels').value
        if source not in SOURCES:
            raise ValueError(f"source must be one of {list(SOURCES)}, not '{source}'")
        self.publisher = self.create_publisher(Odometry, '/a300_00062/sensors/ins_0/xvn/odometry_enu_nav2', 10)
        self.subscription = self.create_subscription(Odometry, SOURCES[source], self.odometry_callback, 10)
        self.get_logger().info(f"EKF odometry input: {source} ({SOURCES[source]}) -> "
                               "/a300_00062/sensors/ins_0/xvn/odometry_enu_nav2")

    def odometry_callback(self, msg):
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FixpositionRemapBridge()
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
