#!/usr/bin/env python3
"""Bring the Nav2 lifecycle nodes to ACTIVE, retrying when a service response is lost.

On the A300 (Fast DDS discovery server) the first change_state response of a node is often dropped
("failed to send response ... (timeout)"): nav2_lifecycle_manager sends each transition once and then waits forever.
This script does the same bringup (same order: localization, then navigation) but reads the state back after every
transition and repeats it until the node is active. Launch the lifecycle managers with autostart:=false.

    ros2 run husky_nav2 nav2_lifecycle_up.py [--ns /a300_00062]
"""
import argparse
import sys
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

LOCALIZATION = ["map_server", "amcl"]
NAVIGATION = ["controller_server", "smoother_server", "planner_server", "route_server", "behavior_server",
              "velocity_smoother", "collision_monitor", "bt_navigator", "waypoint_follower", "docking_server"]


class Up(Node):
    def __init__(self, ns):
        super().__init__("nav2_lifecycle_up")
        self.ns = ns.rstrip("/")

    def call(self, cli, req, timeout):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            cli.remove_pending_request(fut)
            return None
        return fut.result()

    def bring_up(self, name, attempts=15, timeout=3.0):
        full = f"{self.ns}/{name}"
        get = self.create_client(GetState, f"{full}/get_state")
        change = self.create_client(ChangeState, f"{full}/change_state")
        if not (get.wait_for_service(timeout_sec=60.0) and change.wait_for_service(timeout_sec=10.0)):
            self.get_logger().error(f"{full}: lifecycle services not found")
            return False
        for _ in range(attempts):
            r = self.call(get, GetState.Request(), timeout)
            if r is None:
                continue
            state = r.current_state.id
            if state == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f"{full}: active")
                return True
            if state == State.PRIMARY_STATE_UNCONFIGURED:
                t = Transition.TRANSITION_CONFIGURE
            elif state == State.PRIMARY_STATE_INACTIVE:
                t = Transition.TRANSITION_ACTIVATE
            else:   # transitioning: wait and read again
                time.sleep(0.5)
                continue
            req = ChangeState.Request()
            req.transition.id = t
            # a lost response is not an error: the state is read back at the next iteration
            self.call(change, req, 30.0 if t == Transition.TRANSITION_ACTIVATE else 15.0)
        self.get_logger().error(f"{full}: not active after {attempts} attempts")
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="/a300_00062")
    ap.add_argument("--only", choices=["all", "localization", "navigation"], default="all")
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    n = Up(a.ns)
    nodes = {"all": LOCALIZATION + NAVIGATION, "localization": LOCALIZATION, "navigation": NAVIGATION}[a.only]
    ok = all([n.bring_up(x) for x in nodes])
    n.get_logger().info("Nav2 is ACTIVE: set the initial pose in rviz (2D Pose Estimate)" if ok else
                        "some Nav2 nodes are not active (see the errors above)")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
