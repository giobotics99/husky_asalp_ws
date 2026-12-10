#include "nav2_custom_plugins/custom_critic.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_custom_plugins
{

namespace
{
template<typename T>
T param(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & full_name,
  const T & default_value)
{
  if (!node->has_parameter(full_name)) {
    node->declare_parameter(full_name, rclcpp::ParameterValue(default_value));
  }
  T value = default_value;
  node->get_parameter(full_name, value);
  return value;
}
}  // namespace

void CustomCritic::onInit()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"SemanticCritic: failed to lock node"};
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  const std::string p = dwb_plugin_name_ + "." + name_ + ".";
  grid_topic_ = param<std::string>(node, p + "grid_topic", grid_topic_);
  max_grid_age_ = param<double>(node, p + "max_grid_age", max_grid_age_);
  sum_scores_ = param<bool>(node, p + "sum_scores", sum_scores_);
  use_grid_stamp_tf_ = param<bool>(node, p + "use_grid_stamp_tf", use_grid_stamp_tf_);
  tf_timeout_ = param<double>(node, p + "tf_timeout", tf_timeout_);
  publish_debug_ = param<bool>(node, p + "publish_debug", publish_debug_);
  use_footprint_ = param<bool>(node, p + "use_footprint", use_footprint_);
  footprint_step_ = std::max(0.02, param<double>(node, p + "footprint_step", footprint_step_));

  grid_sub_ = node->create_subscription<salp_msgs::msg::SemanticGrid>(
    grid_topic_, rclcpp::SystemDefaultsQoS(),
    std::bind(&CustomCritic::semanticGridCallback, this, std::placeholders::_1));
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(clock_);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  if (publish_debug_) {
    debug_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud>(
      "perception/semantic_debug_hits", rclcpp::SystemDefaultsQoS());
  }
  RCLCPP_INFO(
    logger_, "SemanticCritic '%s': topic %s, max age %.1f s, %s, tf at %s, scored on the %s", name_.c_str(),
    grid_topic_.c_str(), max_grid_age_, sum_scores_ ? "sum" : "max",
    use_grid_stamp_tf_ ? "grid stamp" : "latest", use_footprint_ ? "robot footprint" : "robot centre");
}

void CustomCritic::buildFootprintSamples()
{
  fp_samples_.clear();
  fp_samples_.emplace_back(0.0, 0.0);  // the centre: footprint scoring is never below centre scoring
  const auto fp = costmap_ros_->getRobotFootprint();  // padded polygon in the robot frame
  if (fp.size() < 3) {
    RCLCPP_WARN(logger_, "SemanticCritic: footprint with %zu points, scoring the centre only", fp.size());
    return;
  }
  double perimeter = 0.0;
  for (size_t i = 0; i < fp.size(); ++i) {
    const auto & a = fp[i];
    const auto & b = fp[(i + 1) % fp.size()];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    perimeter += len;
    const int n = std::max(1, static_cast<int>(std::ceil(len / footprint_step_)));
    for (int k = 0; k < n; ++k) {  // a included, b is the first point of the next edge
      const double t = static_cast<double>(k) / n;
      fp_samples_.emplace_back(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
    }
  }
  RCLCPP_INFO(
    logger_, "SemanticCritic: footprint of %zu vertices (perimeter %.2f m) -> %zu sample points every %.2f m",
    fp.size(), perimeter, fp_samples_.size(), footprint_step_);
}

double CustomCritic::lookup(double x, double y) const
{
  const auto & g = *cycle_grid_;
  const double gxw = t_cos_ * x - t_sin_ * y + t_x_;
  const double gyw = t_sin_ * x + t_cos_ * y + t_y_;
  const int gx = static_cast<int>(std::floor((gxw - origin_x_) * inv_res_));
  const int gy = static_cast<int>(std::floor((gyw - origin_y_) * inv_res_));
  if (gx < 0 || gy < 0 || gx >= static_cast<int>(g.width) || gy >= static_cast<int>(g.height)) {
    return 0.0;
  }
  return g.costs[static_cast<size_t>(gy) * g.width + gx];
}

void CustomCritic::semanticGridCallback(const salp_msgs::msg::SemanticGrid::SharedPtr msg)
{
  if (msg->width == 0 || msg->height == 0 || msg->resolution <= 0.0f ||
    msg->costs.size() != static_cast<size_t>(msg->width) * msg->height)
  {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "SemanticCritic: malformed grid ignored");
    return;
  }
  std::lock_guard<std::mutex> lock(grid_mutex_);
  last_grid_ = msg;
}

bool CustomCritic::prepare(
  const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Twist2D &,
  const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D &)
{
  active_ = false;
  {
    std::lock_guard<std::mutex> lock(grid_mutex_);
    cycle_grid_ = last_grid_;  // one snapshot per cycle: every candidate sees the same grid
  }
  if (!cycle_grid_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "SemanticCritic: no SemanticGrid received yet");
    return true;  // the critic simply contributes nothing: standard DWB behaviour
  }
  const rclcpp::Time grid_time(cycle_grid_->header.stamp, clock_->get_clock_type());
  const double age = (clock_->now() - grid_time).seconds();
  if (age > max_grid_age_) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "SemanticCritic: grid too old (%.2f s > %.2f s), ignored", age,
      max_grid_age_);
    return true;
  }

  const std::string grid_frame = cycle_grid_->header.frame_id;
  const std::string traj_frame = costmap_ros_->getGlobalFrameID();
  geometry_msgs::msg::TransformStamped tf_msg;
  try {
    if (use_grid_stamp_tf_ &&
      tf_buffer_->canTransform(
        grid_frame, traj_frame, grid_time, rclcpp::Duration::from_seconds(tf_timeout_)))
    {
      tf_msg = tf_buffer_->lookupTransform(grid_frame, traj_frame, grid_time);
    } else {
      if (use_grid_stamp_tf_) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 5000,
          "SemanticCritic: transform at the grid stamp not available, using the latest one");
      }
      tf_msg = tf_buffer_->lookupTransform(grid_frame, traj_frame, tf2::TimePointZero);
    }
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, 5000, "SemanticCritic: TF failed: %s", ex.what());
    return true;
  }
  tf2::fromMsg(tf_msg.transform, traj_to_grid_);
  {
    const tf2::Matrix3x3 & r = traj_to_grid_.getBasis();
    double roll, pitch, yaw;
    r.getRPY(roll, pitch, yaw);
    t_cos_ = std::cos(yaw);
    t_sin_ = std::sin(yaw);
    t_x_ = traj_to_grid_.getOrigin().x();
    t_y_ = traj_to_grid_.getOrigin().y();
  }
  if (use_footprint_ && fp_samples_.empty()) {
    buildFootprintSamples();
  }
  inv_res_ = 1.0 / cycle_grid_->resolution;
  origin_x_ = cycle_grid_->origin.position.x;
  origin_y_ = cycle_grid_->origin.position.y;
  active_ = true;
  return true;
}

double CustomCritic::scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj)
{
  if (!active_) {
    return 0.0;
  }
  double score = 0.0;
  for (const auto & pose : traj.poses) {
    double c = 0.0;
    double hx = pose.x, hy = pose.y;   // point where c was found (debug)
    if (use_footprint_ && !fp_samples_.empty()) {
      const double co = std::cos(pose.theta), si = std::sin(pose.theta);
      for (const auto & q : fp_samples_) {
        const double x = pose.x + co * q.first - si * q.second;
        const double y = pose.y + si * q.first + co * q.second;
        const double v = lookup(x, y);
        if (v > c) {
          c = v;
          hx = x;
          hy = y;
        }
      }
    } else {
      c = lookup(pose.x, pose.y);
    }
    if (sum_scores_) {
      score += c;
    } else if (c > score) {
      score = c;
    }
    if (publish_debug_ && c > 0.0) {
      geometry_msgs::msg::Point32 q;
      q.x = static_cast<float>(t_cos_ * hx - t_sin_ * hy + t_x_);
      q.y = static_cast<float>(t_sin_ * hx + t_cos_ * hy + t_y_);
      q.z = static_cast<float>(c / 100.0);
      debug_points_.push_back(q);
    }
  }
  return score;
}

void CustomCritic::debrief(const nav_2d_msgs::msg::Twist2D &)
{
  if (publish_debug_ && debug_pub_ && cycle_grid_ && !debug_points_.empty()) {
    sensor_msgs::msg::PointCloud pc;
    pc.header.frame_id = cycle_grid_->header.frame_id;
    pc.header.stamp = clock_->now();
    pc.points.swap(debug_points_);
    debug_pub_->publish(pc);
  }
  debug_points_.clear();
}

}  // namespace nav2_custom_plugins

PLUGINLIB_EXPORT_CLASS(nav2_custom_plugins::CustomCritic, dwb_core::TrajectoryCritic)
