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
#include <limits>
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

    // In SCAN mode the global path supplies the terminal pose, not a drive trajectory.
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      path_topic_, 10,
      [this](const nav_msgs::msg::Path::SharedPtr msg) {onPath(msg);});
    if (source_ == "bspline") {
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

  void clearTrajectory(int source, const std::string & frame)
  {
    go2w_nav_msgs::msg::TimedTrajectory clear;
    clear.header.frame_id = frame;
    clear.header.stamp = now();
    clear.source = source;
    clear.traj_id = ++traj_id_;
    clear.goal_yaw = std::numeric_limits<double>::quiet_NaN();
    pub_->publish(clear);
  }

  // ------------------------------------------------------- global A* polyline
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    const auto frame = msg->header.frame_id.empty() ? "map" : msg->header.frame_id;
    if (source_ == "bspline") {
      const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
      if (stamp < reference_stamp_) {
        return;
      }
      reference_stamp_ = stamp;
      have_reference_ = msg->poses.size() >= 2 && frame == "map";
      if (have_reference_) {
        reference_goal_ = msg->poses.back().pose;
      }
      clearTrajectory(2, "map");
      return;
    }
    if (msg->poses.size() < 2) {
      clearTrajectory(1, frame);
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
    if (!msg || !have_reference_ ||
      rclcpp::Time(msg->start_time).nanoseconds() < reference_stamp_)
    {
      return;
    }
    const auto order = static_cast<std::size_t>(msg->order);
    if (msg->order <= 0 || order >= msg->pos_pts.size() ||
      msg->knots.size() != msg->pos_pts.size() + order + 1 ||
      !std::is_sorted(msg->knots.begin(), msg->knots.end()) ||
      !std::all_of(msg->knots.begin(), msg->knots.end(), [](double v) {return std::isfinite(v);}) ||
      !std::all_of(msg->pos_pts.begin(), msg->pos_pts.end(), [](const auto & p) {
        return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
      }))
    {
      RCLCPP_WARN(get_logger(), "invalid B-spline, clearing the drive trajectory");
      clearTrajectory(2, "map");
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
    scan_planner::UniformBspline spline(points, msg->order, 0.1);
    spline.setKnot(knots);
    const double duration = spline.getTimeSum();
    if (!std::isfinite(duration) || duration <= 0.0 || duration > 120.0) {
      clearTrajectory(2, "map");
      return;
    }

    go2w_nav_msgs::msg::TimedTrajectory out;
    out.header.frame_id = "map";
    out.cruise_speed = cruise_speed_;
    out.source = 2;   // SCAN B-spline

    const double dt = std::max(0.02, sample_dt_);
    const auto sample = [&](double t) {
      const auto xyz = spline.evaluateDeBoorT(t);
      geometry_msgs::msg::Point p;
      p.x = xyz.x();
      p.y = xyz.y();
      p.z = xyz.z();
      out.points.push_back(p);
      out.times.push_back(t);
    };
    for (double t = 0.0; t < duration - 1e-9; t += dt) {
      sample(t);
    }
    sample(duration);
    const auto & first = out.points.front();
    if (std::none_of(out.points.begin(), out.points.end(), [&](const auto & p) {
        return std::hypot(p.x - first.x, p.y - first.y) > 0.01;
      }))
    {
      // SCAN can publish a stationary stop spline. Never chase its origin.
      clearTrajectory(2, "map");
      return;
    }
    out.goal_yaw = std::numeric_limits<double>::quiet_NaN();
    const auto & end = out.points.back();
    if (std::hypot(end.x - reference_goal_.position.x, end.y - reference_goal_.position.y) < 0.08) {
      const auto & q = reference_goal_.orientation;
      out.goal_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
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
  int64_t reference_stamp_ {0};
  bool have_reference_ {false};
  geometry_msgs::msg::Pose reference_goal_;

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
