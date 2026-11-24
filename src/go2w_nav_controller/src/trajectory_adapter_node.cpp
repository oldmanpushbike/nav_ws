// Copyright 2026
// Publishes /local_trajectory from whichever planner is active.
//
// Sources (mutually exclusive, selected by `source`):
//   "path"    : nav_msgs/Path        (global A* polyline)      -> default
//   "bspline" : scan_planner_msgs/Bspline (SCAN local planner) -> sampled
//
// Having one adapter keeps the controller unaware of which planner produced
// the path, so indoor/outdoor/local avoidance all share the same controller.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

#include "go2w_nav_msgs/msg/timed_trajectory.hpp"
#include "go2w_nav_controller/trajectory_adapter.hpp"

#ifdef HAVE_SCAN_BSPLINE
#include "scan_planner_msgs/msg/bspline.hpp"
#include "bspline_opt/uniform_bspline.h"
#endif

namespace go2w_nav_controller
{

class TrajectoryAdapterNode : public rclcpp::Node
{
public:
  TrajectoryAdapterNode()
  : Node("trajectory_adapter")
  {
    source_ = declare_parameter<std::string>("source", "path");
    path_topic_ = declare_parameter<std::string>("path_topic", "/planned_path");
    bspline_topic_ = declare_parameter<std::string>("bspline_topic", "/planning/bspline");
    output_topic_ = declare_parameter<std::string>("output_topic", "/local_trajectory");
    cruise_speed_ = declare_parameter<double>("cruise_speed", 0.35);
    min_spacing_ = declare_parameter<double>("min_spacing", 0.05);
    sample_dt_ = declare_parameter<double>("bspline_sample_dt", 0.1);

    if (source_ != "path" && source_ != "bspline") {
      throw std::runtime_error("source must be 'path' or 'bspline'");
    }

    pub_ = create_publisher<go2w_nav_msgs::msg::TimedTrajectory>(
      output_topic_, rclcpp::QoS(1).transient_local().reliable());

    if (source_ == "path") {
      // jie_path_node publishes /planned_path as TRANSIENT_LOCAL (latched),
      // while test tools and some planners use VOLATILE. A VOLATILE subscriber
      // is compatible with both publishers, so use that here.
      path_sub_ = create_subscription<nav_msgs::msg::Path>(
        path_topic_, 10,
        [this](const nav_msgs::msg::Path::SharedPtr msg) {onPath(msg);});
    } else {
#ifdef HAVE_SCAN_BSPLINE
      bspline_sub_ = create_subscription<scan_planner_msgs::msg::Bspline>(
        bspline_topic_, 10,
        [this](const scan_planner_msgs::msg::Bspline::SharedPtr msg) {onBspline(msg);});
#else
      throw std::runtime_error(
        "source=bspline requires building with SCAN-Planner available");
#endif
    }

    RCLCPP_INFO(
      get_logger(), "trajectory_adapter: source=%s -> %s (cruise %.2f m/s)",
      source_.c_str(), output_topic_.c_str(), cruise_speed_);
  }

private:
  void publish(go2w_nav_msgs::msg::TimedTrajectory & msg)
  {
    if (msg.points.size() < 2) {
      RCLCPP_WARN(get_logger(), "trajectory too short (%zu points), not published",
        msg.points.size());
      return;
    }
    msg.traj_id = ++traj_id_;
    msg.header.stamp = now();
    pub_->publish(msg);
    RCLCPP_INFO(
      get_logger(), "published trajectory %ld: %zu points, %.2fs",
      static_cast<long>(msg.traj_id), msg.points.size(),
      msg.times.empty() ? 0.0 : msg.times.back());
  }

  // ------------------------------------------------------- global A* polyline
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg || msg->poses.empty()) {
      return;
    }
    auto traj = fromPath(*msg, cruise_speed_, min_spacing_);
    // Preserve the final heading requested by the planner.
    if (!msg->poses.empty()) {
      const auto & q = msg->poses.back().pose.orientation;
      const double yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      traj.goal_yaw = yaw;
    }
    publish(traj);
  }

#ifdef HAVE_SCAN_BSPLINE
  // -------------------------------------------------------- SCAN B-spline
  void onBspline(const scan_planner_msgs::msg::Bspline::SharedPtr msg)
  {
    if (!msg || msg->pos_pts.empty() || msg->knots.empty() || msg->order <= 0) {
      RCLCPP_WARN(get_logger(), "invalid B-spline, ignored");
      return;
    }
    Eigen::MatrixXd points(3, msg->pos_pts.size());
    for (std::size_t i = 0; i < msg->pos_pts.size(); ++i) {
      points.col(static_cast<Eigen::Index>(i)) <<
        msg->pos_pts[i].x, msg->pos_pts[i].y, msg->pos_pts[i].z;
    }
    Eigen::VectorXd knots(static_cast<Eigen::Index>(msg->knots.size()));
    for (std::size_t i = 0; i < msg->knots.size(); ++i) {
      knots(static_cast<Eigen::Index>(i)) = msg->knots[i];
    }
    UniformBspline spline(points, msg->order, 0.1);
    spline.setKnot(knots);
    const double duration = spline.getTimeSum();

    go2w_nav_msgs::msg::TimedTrajectory out;
    out.header.frame_id = "map";
    out.cruise_speed = cruise_speed_;
    out.source = 2;   // SCAN B-spline

    const double dt = std::max(0.02, sample_dt_);
    std::vector<Eigen::Vector3d> sampled;
    for (double t = 0.0; t <= duration + 1e-9; t += dt) {
      sampled.push_back(spline.evaluateDeBoorT(std::min(t, duration)));
    }
    if (sampled.empty()) {
      return;
    }
    // Resample with constant time spacing (we already have uniform t).
    for (std::size_t i = 0; i < sampled.size(); ++i) {
      geometry_msgs::msg::Point p;
      p.x = sampled[i].x();
      p.y = sampled[i].y();
      p.z = sampled[i].z();
      out.points.push_back(p);
      out.times.push_back(std::min(duration, static_cast<double>(i) * dt));
    }
    publish(out);
  }

#else
  // SCAN-Planner not available at build time: B-spline input disabled.
  void onBspline(...) {}
#endif

  std::string source_;
  std::string path_topic_;
  std::string bspline_topic_;
  std::string output_topic_;
  double cruise_speed_ {0.35};
  double min_spacing_ {0.05};
  double sample_dt_ {0.1};
  int64_t traj_id_ {0};

  rclcpp::Publisher<go2w_nav_msgs::msg::TimedTrajectory>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
#ifdef HAVE_SCAN_BSPLINE
  rclcpp::Subscription<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_sub_;
#endif
};

}  // namespace go2w_nav_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<go2w_nav_controller::TrajectoryAdapterNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("trajectory_adapter"), "startup failed: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
