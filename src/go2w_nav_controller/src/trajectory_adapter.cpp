// Copyright 2026
#include "go2w_nav_controller/trajectory_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace go2w_nav_controller
{

double remainingLength(const std::vector<Eigen::Vector3d> & pts, std::size_t from)
{
  double total = 0.0;
  for (std::size_t i = from; i + 1 < pts.size(); ++i) {
    total += (pts[i + 1] - pts[i]).norm();
  }
  return total;
}

go2w_nav_msgs::msg::TimedTrajectory paramPolyline(
  const std::vector<Eigen::Vector3d> & pts,
  double cruise_speed,
  const std::string & frame_id,
  double min_spacing)
{
  go2w_nav_msgs::msg::TimedTrajectory out;
  out.header.frame_id = frame_id;
  out.cruise_speed = cruise_speed;
  out.source = 1;   // A* / polyline

  if (pts.size() < 2) {
    return out;
  }
  const double speed = cruise_speed > 1e-3 ? cruise_speed : 0.3;

  // Keep the first point, then drop points that are too close to the last kept
  // one, and always keep the final point.
  std::vector<Eigen::Vector3d> kept;
  kept.reserve(pts.size());
  kept.push_back(pts.front());
  for (std::size_t i = 1; i < pts.size(); ++i) {
    if ((pts[i] - kept.back()).norm() >= min_spacing) {
      kept.push_back(pts[i]);
    }
  }
  if ((pts.back() - kept.back()).norm() > 1e-6) {
    kept.push_back(pts.back());
  }
  if (kept.size() < 2) {
    return out;
  }

  // Pass 1: arc length from each point to the end.
  std::vector<double> remaining(kept.size(), 0.0);
  for (std::size_t i = kept.size() - 1; i-- > 0; ) {
    remaining[i] = remaining[i + 1] + (kept[i + 1] - kept[i]).norm();
  }
  const double total = remaining.front();

  geometry_msgs::msg::Point p;
  for (std::size_t i = 0; i < kept.size(); ++i) {
    p.x = kept[i].x();
    p.y = kept[i].y();
    p.z = kept[i].z();
    out.points.push_back(p);
    // t = distance travelled from the start / speed
    out.times.push_back((total - remaining[i]) / speed);
  }
  return out;
}

go2w_nav_msgs::msg::TimedTrajectory fromPath(
  const nav_msgs::msg::Path & path,
  double cruise_speed,
  double min_spacing)
{
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(path.poses.size());
  for (const auto & ps : path.poses) {
    pts.emplace_back(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z);
  }
  const std::string frame = path.header.frame_id.empty() ? "map" : path.header.frame_id;
  auto out = paramPolyline(pts, cruise_speed, frame, min_spacing);
  out.header.stamp = path.header.stamp;
  return out;
}

}  // namespace go2w_nav_controller
