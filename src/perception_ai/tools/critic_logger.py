#!/usr/bin/env python3
"""Does the SemanticCritic actually steer the robot? One CSV row per DWB control cycle.

Reads the DWB evaluation (/a300_00062/evaluation, publish_evaluation: true), the semantic grid and the robot pose,
and for every cycle writes:
  - the scaled score of every critic on the CHOSEN trajectory (Critic_<name>);
  - sem_chosen: SemanticCritic score of the chosen trajectory; sem_max / sem_n_pos: highest semantic score among the
    candidates and how many candidates the semantic critic penalised;
  - changed: 1 if, WITHOUT the SemanticCritic, DWB would have chosen ANOTHER trajectory (the semantic term changed
    the command), with the command it would have sent (v_nosem, w_nosem);
  - grid_max, grid_cells, grid_age_ms: highest cost, occupied cells and age of the last semantic grid;
  - x, y, yaw of the robot in odom.
Every 2 s it prints a summary; at Ctrl+C the totals.

    python3 ~/husky_asalp_ws/src/perception_ai/tools/critic_logger.py --name prova_closed
    -> ~/asalp/logs/critics_prova_closed_<date>.csv
"""
import argparse
import csv
import math
import os
import time
from datetime import datetime

import rclpy
from dwb_msgs.msg import LocalPlanEvaluation
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from salp_msgs.msg import SemanticGrid

SEM = "SemanticCritic"


class CriticLogger(Node):
    def __init__(self, a):
        super().__init__("critic_logger")
        os.makedirs(os.path.expanduser(a.dir), exist_ok=True)
        self.path = os.path.join(os.path.expanduser(a.dir),
                                 f"critics_{a.name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
        self.f = open(self.path, "w", newline="")
        self.w = None
        self.critics = None
        self.pose = (math.nan, math.nan, math.nan)
        self.grid = (math.nan, 0, math.nan)
        self.n = self.n_sem = self.n_changed = 0
        self.win = [0, 0, 0]
        self.create_subscription(LocalPlanEvaluation, a.evaluation, self.on_eval, 10)
        self.create_subscription(SemanticGrid, a.grid, self.on_grid, 2)
        self.create_subscription(Odometry, a.odom, self.on_odom, 10)
        self.create_timer(2.0, self.summary)
        self.get_logger().info(f"writing {self.path} | evaluation {a.evaluation} | grid {a.grid}")

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_grid(self, m):
        c = m.costs
        age = (self.get_clock().now() - Time.from_msg(m.header.stamp)).nanoseconds * 1e-6
        self.grid = (max(c) if len(c) else 0.0, sum(1 for v in c if v > 0), age)

    def on_eval(self, m):
        legal = [(i, t) for i, t in enumerate(m.twists) if t.total >= 0]
        if not legal:
            return
        if self.critics is None:
            self.critics = [s.name for s in legal[0][1].scores]
            self.w = csv.writer(self.f)
            self.w.writerow(["t", "x", "y", "yaw", "n_traj", "v", "w", "total", *[f"Critic_{c}" for c in self.critics],
                             "sem_chosen", "sem_max", "sem_n_pos", "changed", "v_nosem", "w_nosem",
                             "grid_max", "grid_cells", "grid_age_ms"])
            if SEM not in self.critics:
                self.get_logger().warn(f"{SEM} is NOT among the critics: {self.critics} (perception:=none?)")

        def sc(t, name):
            return sum(s.raw_score * s.scale for s in t.scores if s.name == name)

        best_i = m.best_index if 0 <= m.best_index < len(m.twists) else min(legal, key=lambda it: it[1].total)[0]
        best = m.twists[best_i]
        sems = [sc(t, SEM) for _, t in legal]
        nosem_i = min(legal, key=lambda it: it[1].total - sc(it[1], SEM))[0]
        nosem = m.twists[nosem_i]
        changed = int(nosem_i != best_i and abs(nosem.total - sc(nosem, SEM) - (best.total - sc(best, SEM))) > 1e-9)
        sem_pos = sum(1 for s in sems if s > 0)
        v, w = best.traj.velocity.x, best.traj.velocity.theta
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.w.writerow([f"{t:.3f}", *[f"{p:.3f}" for p in self.pose], len(legal), f"{v:.3f}", f"{w:.3f}",
                         f"{best.total:.3f}", *[f"{sc(best, c):.3f}" for c in self.critics],
                         f"{sc(best, SEM):.3f}", f"{max(sems):.3f}", sem_pos, changed,
                         f"{nosem.traj.velocity.x:.3f}", f"{nosem.traj.velocity.theta:.3f}",
                         f"{self.grid[0]:.0f}", self.grid[1], f"{self.grid[2]:.0f}"])
        self.n += 1
        self.n_sem += sem_pos > 0
        self.n_changed += changed
        self.win[0] += 1
        self.win[1] += sem_pos > 0
        self.win[2] += changed

    def summary(self):
        self.f.flush()
        c, s, ch = self.win
        if c:
            self.get_logger().info(f"last 2 s: {c} cycles | semantic critic active in {s} | changed the command in "
                                   f"{ch} | grid max {self.grid[0]:.0f}, {self.grid[1]} cells, "
                                   f"age {self.grid[2]:.0f} ms")
        self.win = [0, 0, 0]

    def close(self):
        self.f.close()
        print(f"\n{self.n} cycles | semantic critic active in {self.n_sem} | changed the command in "
              f"{self.n_changed}\nCSV: {self.path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="run")
    ap.add_argument("--dir", default="~/asalp/logs")
    ap.add_argument("--evaluation", default="/a300_00062/evaluation")
    ap.add_argument("--grid", default="/perception/semantic_grid")
    ap.add_argument("--odom", default="/a300_00062/platform/odom/filtered")
    a = ap.parse_args()
    rclpy.init()
    n = CriticLogger(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
