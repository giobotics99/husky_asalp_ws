#!/usr/bin/env python3
"""Rebuild /perception/semantic_grid_viz (nav_msgs/OccupancyGrid, what rviz can draw) from
/perception/semantic_grid (salp_msgs/SemanticGrid, what the critic reads), while a bag is replayed.

Bags recorded before 2026-12-11 hold only /perception/semantic_grid: rviz cannot draw that message, so the
semantic field was invisible on replay. Run this ONLY when you need it, next to `ros2 bag play ... --clock`,
in the same isolated ROS environment (see TERMINALI.md, "Rivedere una prova"):

    source /opt/ros/jazzy/setup.bash && source ~/husky_asalp_ws/install/setup.bash     # salp_msgs
    python3 ~/husky_asalp_ws/src/perception_ai/tools/grid_viz.py --ros-args -p use_sim_time:=true

Same conversion as the perception node (asalp_perception_node.py, publish_grid_viz): costs clipped to 0..100,
same header, frame, origin and resolution. In rviz: Map display on /perception/semantic_grid_viz.
Not needed for bags recorded after 2026-12-11 (record_trial.sh records the _viz copy too).
"""
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from salp_msgs.msg import SemanticGrid


class GridViz(Node):

    def __init__(self):
        super().__init__("semantic_grid_viz")
        src = self.declare_parameter("grid_topic", "/perception/semantic_grid").value
        self.pub = self.create_publisher(OccupancyGrid, src + "_viz", 2)
        self.create_subscription(SemanticGrid, src, self.on_grid, 10)
        self.n = 0
        self.get_logger().info(f"{src} -> {src}_viz (rviz Map display); Ctrl+C to stop")

    def on_grid(self, m):
        v = OccupancyGrid()
        v.header = m.header
        v.info.map_load_time = m.header.stamp
        v.info.resolution = m.resolution
        v.info.width, v.info.height = m.width, m.height
        v.info.origin = m.origin
        v.data = np.clip(np.asarray(m.costs, dtype=np.float32), 0, 100).astype(np.int8).tolist()
        self.pub.publish(v)
        self.n += 1
        if self.n % 50 == 0:
            self.get_logger().info(f"{self.n} grids republished")


def main():
    rclpy.init()
    node = GridViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
