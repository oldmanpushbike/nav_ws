// Copyright 2026
// Trajectory format adapters.
//
// Converts the three trajectory sources into go2w_nav_msgs/TimedTrajectory so a
// single controller can track all of them:
//
//   * nav_msgs/Path (global A* polyline)  -> paramPolyline()
//   * scan_planner_msgs/Bspline (B-spline) -> sampled from evaluateDeBoorT
//   * outdoor route polyline               -> paramPolyline() as well
//
// Time parameterisation for a polyline: constant cruise speed along arc length,
// so each point gets t = accumulated_distance / speed.

#pragma once

#include <vector>

#include <Eigen/Core>
#include <nav_msgs/msg/path.hpp>

#include "go2w_nav_msgs/msg/timed_trajectory.hpp"

namespace go2w_nav_controller
{

// Accumulated arc length from point i to the end of the polyline.
double remainingLength(const std::vector<Eigen::Vector3d> & pts, std::size_t from);

// Convert a polyline into a time-parameterised trajectory at constant speed.
// Points closer than `min_spacing` to the previous kept point are dropped so
// the controller does not see jitter from A* grid steps.
go2w_nav_msgs::msg::TimedTrajectory paramPolyline(
  const std::vector<Eigen::Vector3d> & pts,
  double cruise_speed,
  const std::string & frame_id,
  double min_spacing = 0.05);

// Convenience wrapper for nav_msgs/Path.
go2w_nav_msgs::msg::TimedTrajectory fromPath(
  const nav_msgs::msg::Path & path,
  double cruise_speed,
  double min_spacing = 0.05);

}  // namespace go2w_nav_controller
