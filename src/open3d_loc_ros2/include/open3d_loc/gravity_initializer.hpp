#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>
#include <Eigen/Core>

namespace open3d_loc
{
// The MID360's internal IMU and FAST-LIO body share axes. Samples must be taken
// while stationary. Supports both Livox g units and SI acceleration units.
class GravityInitializer
{
public:
  explicit GravityInitializer(int minimum_samples = 50)
  : minimum_samples_(std::max(10, minimum_samples)) {}

  std::optional<Eigen::Vector3d> add(
    const Eigen::Vector3d & acceleration, const Eigen::Vector3d & angular_velocity,
    const Eigen::Matrix3d & odom_body_rotation, double odometry_age)
  {
    const double norm = acceleration.norm();
    const bool magnitude_ok = std::abs(norm - 1.0) < 0.12 || std::abs(norm - 9.80665) < 1.2;
    if (!acceleration.allFinite() || !angular_velocity.allFinite() ||
      !odom_body_rotation.allFinite() || !std::isfinite(odometry_age) ||
      !magnitude_ok || angular_velocity.norm() > 0.08 || odometry_age < 0.0 || odometry_age > 0.3)
    {
      samples_.clear();
      return std::nullopt;
    }
    samples_.push_back(odom_body_rotation * acceleration.normalized());
    if (samples_.size() < static_cast<std::size_t>(minimum_samples_)) {return std::nullopt;}
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto & sample : samples_) {mean += sample;}
    mean /= samples_.size();
    samples_.clear();
    if (!mean.allFinite() || 1.0 - mean.squaredNorm() > 0.0004 || mean.norm() < 1e-6) {
      return std::nullopt;
    }
    return mean.normalized();
  }

private:
  int minimum_samples_;
  std::vector<Eigen::Vector3d> samples_;
};
}  // namespace open3d_loc
