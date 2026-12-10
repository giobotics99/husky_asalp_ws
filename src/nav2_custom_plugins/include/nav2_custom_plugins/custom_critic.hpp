// SALP semantic critic for the Nav2 DWB controller (ROS 2 Jazzy).
//
// Reads the robot-centred salp_msgs/SemanticGrid published by the perception node and adds, to every
// candidate trajectory, the semantic cost accumulated along its poses:
//     J_sem(T_i) = sum_k S(x_ik, y_ik)        (or max_k with sum_scores: false)
// With use_footprint: true the field is read on the robot FOOTPRINT of every pose, not only under its centre:
//     J_sem(T_i) = sum_k max_{q in F} S(R(theta_ik) q + (x_ik, y_ik))
// F = centre + points every footprint_step along the edges of the costmap footprint (padded polygon, as
// ObstacleFootprint does for the geometric costmap). The clearances r_n of the field are then kept from the
// robot's EDGE (a wheel cannot roll over a cable while the centre stays outside its band); the field itself
// stays robot-independent, the robot shape enters only here, from the costmap footprint.
// DWB multiplies it by the critic `scale` (alpha_sem in the paper) and adds it to the other critics.
//
// Conventions (REP 103, no sign tricks):
//   - the grid is expressed in grid.header.frame_id (base_footprint), x forward, y left;
//   - costs are row-major: index = gy * width + gx, gx along x, gy along y;
//   - the trajectory poses are in the costmap global frame (odom) and are transformed into the grid frame
//     AT THE GRID TIMESTAMP, so an object stays where it was when the image was taken even if the robot
//     has moved since (falls back to the latest transform, with a warning, if that stamp is not available).
#ifndef NAV2_CUSTOM_PLUGINS__CUSTOM_CRITIC_HPP_
#define NAV2_CUSTOM_PLUGINS__CUSTOM_CRITIC_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "dwb_core/trajectory_critic.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_2d_msgs/msg/path2_d.hpp"
#include "nav_2d_msgs/msg/twist2_d.hpp"
#include "rclcpp/rclcpp.hpp"
#include "salp_msgs/msg/semantic_grid.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace nav2_custom_plugins
{

class CustomCritic : public dwb_core::TrajectoryCritic
{
public:
  CustomCritic() = default;
  ~CustomCritic() override = default;

  void onInit() override;
  bool prepare(
    const geometry_msgs::msg::Pose2D & pose,
    const nav_2d_msgs::msg::Twist2D & vel,
    const geometry_msgs::msg::Pose2D & goal,
    const nav_2d_msgs::msg::Path2D & global_plan) override;
  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override;
  void debrief(const nav_2d_msgs::msg::Twist2D & cmd_vel) override;

protected:
  void semanticGridCallback(const salp_msgs::msg::SemanticGrid::SharedPtr msg);

  // parameters
  std::string grid_topic_ {"perception/semantic_grid"};
  double max_grid_age_ {3.0};        // s, SALP t_thresh: older grids are ignored (critic returns 0)
  bool sum_scores_ {true};           // true: sum along the trajectory (SALP); false: max
  bool use_grid_stamp_tf_ {true};    // transform at the grid stamp (recommended)
  double tf_timeout_ {0.02};         // s, how long prepare() may wait for the stamped transform
  bool publish_debug_ {false};       // publish the scored poses of the best cycle (costly, debug only)
  bool use_footprint_ {false};       // true: max of the field over the footprint of each pose (default: centre)
  double footprint_step_ {0.10};     // m, spacing of the sample points along the footprint edges

  // footprint sample points in the robot frame (x forward, y left), built once from the costmap footprint
  std::vector<std::pair<double, double>> fp_samples_;
  void buildFootprintSamples();
  double lookup(double x, double y) const;   // field value at a point of the trajectory frame (0 outside)

  // state, refreshed once per control cycle in prepare()
  rclcpp::Subscription<salp_msgs::msg::SemanticGrid>::SharedPtr grid_sub_;
  salp_msgs::msg::SemanticGrid::SharedPtr last_grid_;   // written by the callback
  salp_msgs::msg::SemanticGrid::SharedPtr cycle_grid_;  // snapshot used for the whole cycle
  std::mutex grid_mutex_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  tf2::Transform traj_to_grid_;
  // traj_to_grid_ as a 2D affine map (the frames share the floor plane), cheap per sample point
  double t_cos_ {1.0}, t_sin_ {0.0}, t_x_ {0.0}, t_y_ {0.0};
  bool active_ {false};
  double inv_res_ {20.0};
  double origin_x_ {0.0};
  double origin_y_ {0.0};
  rclcpp::Logger logger_ {rclcpp::get_logger("SemanticCritic")};
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr debug_pub_;
  std::vector<geometry_msgs::msg::Point32> debug_points_;
};

}  // namespace nav2_custom_plugins

#endif  // NAV2_CUSTOM_PLUGINS__CUSTOM_CRITIC_HPP_
