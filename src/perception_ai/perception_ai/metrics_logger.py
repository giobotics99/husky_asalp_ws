import rclpy
from rclpy.node import Node
import csv
import os
import time
import math
import numpy as np
from datetime import datetime

from nav_msgs.msg import Odometry, OccupancyGrid, Path
from geometry_msgs.msg import Twist, PoseStamped, Point
from dwb_msgs.msg import LocalPlanEvaluation
from action_msgs.msg import GoalStatusArray
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA


# All DWB critic names in the order we log them.
# When a critic is not present (e.g. SemanticCritic in the baseline run),
# the column simply stays 0.0, giving perfectly aligned CSVs.
CRITIC_NAMES = [
    'BaseObstacle',
    'PathAlign',
    'PathDist',
    'GoalAlign',
    'GoalDist',
    'RotateToGoal',
    'Oscillation',
    'SemanticCritic',
]


class MetricsLoggerNode(Node):
    def __init__(self):
        super().__init__('metrics_logger_node')

        # ── Parameters ───────────────────────────────────────────
        self.declare_parameter('log_dir', '/tmp/')
        self.declare_parameter('run_name', 'dwb_test')
        self.declare_parameter('odom_topic', 'platform/odom/filtered')

        self.log_dir = self.get_parameter('log_dir').value
        self.run_name = self.get_parameter('run_name').value
        odom_topic = self.get_parameter('odom_topic').value

        # ── State variables ──────────────────────────────────────
        self.latest_odom = None
        self.latest_cmd_vel = None
        self.latest_clearance = float('inf')
        self.total_path_length = 0.0
        self.last_pose = None
        self.start_time = None

        # Evaluation state
        self.latest_margin = 0.0
        self.latest_best_score = 0.0
        self.latest_num_trajectories = 0
        self.latest_mean_total = 0.0
        self.latest_critic_scores = {name: 0.0 for name in CRITIC_NAMES}

        # Plan state
        self.latest_global_plan_length = 0.0
        self.latest_local_plan_length = 0.0

        # Goal state
        self.current_goal_id = ''
        self.current_goal_status = ''
        self.goal_start_time = None

        # Performance & Health metrics
        self.total_energy = 0.0
        self.smoothness_cost = 0.0
        self.prev_cmd_v = 0.0
        self.prev_cmd_w = 0.0
        self.latest_semantic_clearance = float('inf')
        self.semantic_violation_count = 0
        self.safety_threshold = 0.5  # meters

        # Dynamic critics discovered during run
        self.discovered_critics = set(CRITIC_NAMES)
        self.topics_last_received = {
            'odom': 0.0,
            'costmap': 0.0,
            'yolo': 0.0,
            'plan': 0.0,
            'eval': 0.0
        }

        # ── Setup CSV ────────────────────────────────────────────
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_filename = os.path.join(
            self.log_dir, f'nav_metrics_{self.run_name}_{timestamp}.csv')
        self.get_logger().info(f"Logging metrics to: {self.csv_filename}")

        self.csv_file = open(self.csv_filename, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)

        # Build header
        critic_cols = [f'Critic_{name}' for name in CRITIC_NAMES]
        self.csv_writer.writerow([
            'Timestamp', 'TimeElapsed',
            'GoalID', 'GoalStatus',
            'Odom_X', 'Odom_Y', 'Odom_Theta', 'Odom_V', 'Odom_W',
            'Cmd_V', 'Cmd_W',
            'PathLength_Traveled',
            'GlobalPlan_Length', 'LocalPlan_Length',
            'Clearance_to_Obstacle',
            'Semantic_Clearance',
            'Semantic_Violations',
            'Energy_Cumulative',
            'Smoothness_Cost',
            'Best_Trajectory_Score', 'Num_Trajectories',
            'Margin_Best_to_Second', 'Mean_Total_Score',
            'Rate_Odom', 'Rate_Costmap', 'Rate_YOLO',
            *critic_cols,
        ])

        # ── Subscriptions ────────────────────────────────────────

        # 1. Odometry (single subscription — your robot publishes here)
        self.create_subscription(
            Odometry, odom_topic, self.odom_callback, 10)

        # 2. Commanded velocity
        self.create_subscription(
            Twist, 'cmd_vel', self.cmd_vel_callback, 10)

        # 3. Local costmap (for clearance)
        self.create_subscription(
            OccupancyGrid, 'local_costmap/costmap',
            self.costmap_callback, 1)

        # 3b. YOLO Semantic Grid (for semantic clearance)
        self.create_subscription(
            OccupancyGrid, 'perception/occupancy_grid',
            self.yolo_callback, 1)

        # 4. DWB trajectory evaluation (enabled by publish_evaluation: true)
        self.create_subscription(
            LocalPlanEvaluation, 'controller_server/evaluation',
            self.evaluation_callback, 10)

        # 5. Local plan (enabled by publish_local_plan: true)
        self.create_subscription(
            Path, 'local_plan', self.local_plan_callback, 10)

        # 6. Global plan from planner_server
        self.create_subscription(
            Path, 'plan', self.global_plan_callback, 10)

        # 7. Nav2 action status (goal lifecycle)
        self.create_subscription(
            GoalStatusArray,
            'navigate_to_pose/_action/status',
            self.goal_status_callback, 10)

        # ── Publisher for Trajectory Visualization ────────────────
        self.marker_pub = self.create_publisher(
            MarkerArray, 'visualization/semantic_trajectories', 1)

        # ── Timer for logging at 10 Hz ───────────────────────────
        self.create_timer(0.1, self.log_metrics)

        self.get_logger().info("Metrics Logger Node initialized.")

    # ─────────────────────────────────────────────────────────────
    #  CALLBACKS
    # ─────────────────────────────────────────────────────────────

    def odom_callback(self, msg):
        self.latest_odom = msg
        self.topics_last_received['odom'] = time.time()

        # Accumulate path length
        pos = msg.pose.pose.position
        if self.last_pose is not None:
            dx = pos.x - self.last_pose.x
            dy = pos.y - self.last_pose.y
            self.total_path_length += math.sqrt(dx * dx + dy * dy)
        self.last_pose = pos

        if self.start_time is None:
            self.start_time = time.time()

    def cmd_vel_callback(self, msg):
        self.latest_cmd_vel = msg
        self.topics_last_received['cmd_vel'] = time.time()  # New entry if needed, but not in health map yet

        # Energy: integral(v^2 + w^2)
        dt = 0.05  # Approximate (20Hz)
        self.total_energy += (msg.linear.x**2 + msg.angular.z**2) * dt

        # Smoothness: integral(|dv| + |dw|)
        self.smoothness_cost += (abs(msg.linear.x - self.prev_cmd_v) + 
                                abs(msg.angular.z - self.prev_cmd_w))
        self.prev_cmd_v = msg.linear.x
        self.prev_cmd_w = msg.angular.z

    # ── Costmap clearance (numpy-optimized) ──────────────────────
    def costmap_callback(self, msg):
        self.topics_last_received['costmap'] = time.time()
        self.latest_clearance = self._compute_clearance(msg)

    # ── YOLO clearance ──────────────────────────────────────────
    def yolo_callback(self, msg):
        self.topics_last_received['yolo'] = time.time()
        clearance = self._compute_clearance(msg)
        self.latest_semantic_clearance = clearance
        if clearance < self.safety_threshold:
            self.semantic_violation_count += 1

    def _compute_clearance(self, msg):
        width = msg.info.width
        height = msg.info.height
        res = msg.info.resolution

        # Convert to numpy array once
        data = np.array(msg.data, dtype=np.int8).reshape((height, width))

        # Find lethal cells (cost >= 253 in unsigned = -3..-1 in signed int8)
        # OccupancyGrid data is int8: 0-100 for costs, -1 (=255 unsigned) unknown
        # Nav2 costmap values: 253=INSCRIBED, 254=LETHAL, 255=NO_INFO
        # In int8: 253 wraps to -3, 254 to -2, 255 to -1
        lethal_mask = (data <= -3) | (data >= 253)  # handles both signed and unsigned interpretation

        if not np.any(lethal_mask):
            self.latest_clearance = float('inf')
            return

        # Get obstacle cell coordinates
        obs_y, obs_x = np.where(lethal_mask)

        # Robot is at center of rolling costmap
        center_x = width / 2.0
        center_y = height / 2.0

        # Vectorized distance calculation
        distances = np.sqrt(
            (obs_x - center_x) ** 2 + (obs_y - center_y) ** 2)

        return float(np.min(distances)) * res

    # ── DWB evaluation ───────────────────────────────────────────
    def evaluation_callback(self, msg):
        self.topics_last_received['eval'] = time.time()
        if not msg.twists:
            return

        best_idx = msg.best_index
        num_traj = len(msg.twists)

        # Build per-critic map for the best trajectory
        critic_map = {name: 0.0 for name in CRITIC_NAMES}
        best_score = 0.0

        scores_list = []

        for i, twist_eval in enumerate(msg.twists):
            total = twist_eval.total
            scores_list.append(total)

            if i == best_idx:
                best_score = total
                for cs in twist_eval.scores:
                    # to the total is raw_score * scale.
                    name = cs.name
                    if name not in self.discovered_critics:
                        self.discovered_critics.add(name)
                        self.get_logger().info(f"Discovered new critic: {name}")

                    critic_map[name] = cs.raw_score * cs.scale

        # Margin: difference between best (lowest cost) and second-best
        ordered = sorted(scores_list)
        if len(ordered) > 1:
            margin = ordered[1] - ordered[0]
        else:
            margin = 0.0

        mean_total = sum(scores_list) / len(scores_list) if scores_list else 0.0

        # Update state
        self.latest_best_score = best_score
        self.latest_margin = margin
        self.latest_num_trajectories = num_traj
        self.latest_mean_total = mean_total
        self.latest_critic_scores = critic_map

        # Visualization (re-use existing logic, color by semantic cost)
        sem_scores = []
        max_sem = 0.001
        for twist_eval in msg.twists:
            sem = 0.0
            for cs in twist_eval.scores:
                if cs.name == 'SemanticCritic':
                    sem = cs.raw_score * cs.scale
                    break
            sem_scores.append(sem)
            if sem > max_sem:
                max_sem = sem

        self.publish_visualization(msg, sem_scores, max_sem)

    # ── Local plan ───────────────────────────────────────────────
    def local_plan_callback(self, msg):
        self.latest_local_plan_length = self._path_length(msg)

    # ── Global plan from planner_server ──────────────────────────
    def global_plan_callback(self, msg):
        self.topics_last_received['plan'] = time.time()
        self.latest_global_plan_length = self._path_length(msg)

    # ── Goal lifecycle tracking ──────────────────────────────────
    def goal_status_callback(self, msg):
        """Track the latest goal status from Nav2 NavigateToPose action."""
        if not msg.status_list:
            return

        # Take the most recent goal (last in list)
        latest = msg.status_list[-1]

        # Convert UUID bytes to hex string
        goal_id = ''.join(f'{b:02x}' for b in latest.goal_info.goal_id.uuid)

        status_map = {
            0: 'UNKNOWN',
            1: 'ACCEPTED',
            2: 'EXECUTING',
            4: 'SUCCEEDED',
            5: 'CANCELED',
            6: 'ABORTED',
        }
        status_str = status_map.get(latest.status, f'STATUS_{latest.status}')

        # Detect new goal
        if goal_id != self.current_goal_id:
            self.current_goal_id = goal_id
            self.goal_start_time = time.time()
            self.get_logger().info(
                f"New goal detected: {goal_id[:8]}... status={status_str}")

        prev_status = self.current_goal_status
        self.current_goal_status = status_str

        # Log transitions
        if status_str != prev_status:
            elapsed = ''
            if self.goal_start_time and status_str in ('SUCCEEDED', 'ABORTED', 'CANCELED'):
                elapsed = f" (took {time.time() - self.goal_start_time:.1f}s)"
            self.get_logger().info(
                f"Goal {goal_id[:8]}... → {status_str}{elapsed}")
            # Flush CSV on status change
            self.csv_file.flush()

    # ─────────────────────────────────────────────────────────────
    #  VISUALIZATION
    # ─────────────────────────────────────────────────────────────

    def publish_visualization(self, msg, semantic_scores, max_semantic_score):
        marker_array = MarkerArray()

        for i, twist_eval in enumerate(msg.twists):
            # Sub-sample: show every 5th + best
            if i % 5 != 0 and i != msg.best_index:
                continue

            traj = twist_eval.traj
            sem_score = semantic_scores[i]

            marker = Marker()
            marker.header = msg.header
            marker.ns = "semantic_trajectories"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0

            if i == msg.best_index:
                marker.scale.x = 0.05
                marker.color = ColorRGBA(
                    r=0.0, g=1.0, b=0.0, a=1.0)
                marker.ns = "best_trajectory"
            else:
                marker.scale.x = 0.01
                ratio = sem_score / max_semantic_score
                marker.color = ColorRGBA(
                    r=float(ratio), g=0.0,
                    b=float(1.0 - ratio), a=0.5)

            for pose in traj.poses:
                p = Point()
                p.x = pose.x
                p.y = pose.y
                p.z = 0.05
                marker.points.append(p)

            marker_array.markers.append(marker)

        # Set lifetime so stale markers auto-expire
        for m in marker_array.markers:
            m.lifetime = rclpy.duration.Duration(seconds=0.5).to_msg()

        self.marker_pub.publish(marker_array)

    # ─────────────────────────────────────────────────────────────
    #  PERIODIC CSV LOGGING (10 Hz)
    # ─────────────────────────────────────────────────────────────

    def log_metrics(self):
        if self.start_time is None or self.latest_odom is None:
            return

        t_elapsed = time.time() - self.start_time
        now_str = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]

        # Odometry
        odom_x = self.latest_odom.pose.pose.position.x
        odom_y = self.latest_odom.pose.pose.position.y
        q = self.latest_odom.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        odom_theta = math.atan2(siny_cosp, cosy_cosp)
        odom_v = self.latest_odom.twist.twist.linear.x
        odom_w = self.latest_odom.twist.twist.angular.z

        # Commanded velocity
        cmd_v = self.latest_cmd_vel.linear.x if self.latest_cmd_vel else 0.0
        cmd_w = self.latest_cmd_vel.angular.z if self.latest_cmd_vel else 0.0

        # Clearance
        clearance = self.latest_clearance
        if clearance == float('inf'): clearance = -1.0
        sem_clearance = self.latest_semantic_clearance
        if sem_clearance == float('inf'): sem_clearance = -1.0

        # Topic Health (Rates in Hz over last second)
        now = time.time()
        rates = {}
        for key, last_t in self.topics_last_received.items():
            dt = now - last_t
            rates[key] = min(100.0, 1.0 / dt) if dt > 0 and dt < 2.0 else 0.0

        # Critic scores for best trajectory
        critic_vals = [
            self.latest_critic_scores.get(name, 0.0) for name in CRITIC_NAMES
        ]

        self.csv_writer.writerow([
            now_str, f"{t_elapsed:.3f}",
            self.current_goal_id[:8] if self.current_goal_id else '',
            self.current_goal_status,
            f"{odom_x:.4f}", f"{odom_y:.4f}", f"{odom_theta:.4f}",
            f"{odom_v:.4f}", f"{odom_w:.4f}",
            f"{cmd_v:.4f}", f"{cmd_w:.4f}",
            f"{self.total_path_length:.4f}",
            f"{self.latest_global_plan_length:.4f}",
            f"{self.latest_local_plan_length:.4f}",
            f"{clearance:.4f}",
            f"{sem_clearance:.4f}",
            self.semantic_violation_count,
            f"{self.total_energy:.4f}",
            f"{self.smoothness_cost:.4f}",
            f"{self.latest_best_score:.4f}",
            self.latest_num_trajectories,
            f"{self.latest_margin:.4f}",
            f"{self.latest_mean_total:.4f}",
            f"{rates['odom']:.1f}", f"{rates['costmap']:.1f}", f"{rates['yolo']:.1f}",
            *[f"{v:.4f}" for v in critic_vals],
        ])

        # Flush every 2 seconds
        if int(t_elapsed * 10) % 20 == 0:
            self.csv_file.flush()

    # ─────────────────────────────────────────────────────────────
    #  HELPERS
    # ─────────────────────────────────────────────────────────────

    @staticmethod
    def _path_length(path_msg):
        """Compute the total length of a nav_msgs/Path in meters."""
        poses = path_msg.poses
        length = 0.0
        for i in range(1, len(poses)):
            p0 = poses[i - 1].pose.position
            p1 = poses[i].pose.position
            dx = p1.x - p0.x
            dy = p1.y - p0.y
            length += math.sqrt(dx * dx + dy * dy)
        return length


def main(args=None):
    rclpy.init(args=args)
    node = MetricsLoggerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Close file first so data is definitely saved
        if hasattr(node, 'csv_file') and not node.csv_file.closed:
            node.csv_file.close()
            # Use standard print if ROS context is already shutting down
            print(f"[metrics_logger] Saved metrics to {node.csv_filename}")
        
        node.destroy_node()
        # Only shutdown if not already shut down by launch/other signal
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


# Usage:
# ros2 run perception_ai metrics_logger --ros-args -p run_name:=dwb_baseline
# ros2 run perception_ai metrics_logger --ros-args -p run_name:=dwb_semantic
