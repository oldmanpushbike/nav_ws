#pragma once

#include <cmath>
#include <optional>
#include <stdexcept>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace open3d_loc
{
// All angles are radians. T_parent_child maps child coordinates into parent.
inline Eigen::Matrix4d poseFromRpy(
  double x, double y, double z, double roll, double pitch, double yaw)
{
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
  pose.block<3, 3>(0, 0) = (
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  pose.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
  return pose;
}

// Without gravity, desired is the full map-frame IMU/body pose.
// With gravity, desired supplies IMU/body position and horizontal heading only;
// roll/pitch come from the measured up direction, not an assumed mounting angle.
inline Eigen::Matrix4d initialMapToOdom(
  const Eigen::Matrix4d & desired, const Eigen::Matrix4d & odom_body,
  const std::optional<Eigen::Vector3d> & up_odom = std::nullopt)
{
  if (!desired.allFinite() || !odom_body.allFinite()) {
    throw std::invalid_argument("initial pose or odometry is not finite");
  }
  if (!up_odom) {
    return desired * odom_body.inverse();
  }
  if (!up_odom->allFinite() || up_odom->norm() < 1e-6) {
    throw std::invalid_argument("invalid gravity direction");
  }
  const Eigen::Matrix3d level = Eigen::Quaterniond::FromTwoVectors(
    up_odom->normalized(), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d heading = level * odom_body.block<3, 1>(0, 0);
  const Eigen::Vector3d desired_heading = desired.block<3, 1>(0, 0);
  if (heading.head<2>().norm() < 1e-6 || desired_heading.head<2>().norm() < 1e-6) {
    throw std::invalid_argument("body heading is vertical");
  }
  const double yaw = std::atan2(desired_heading.y(), desired_heading.x()) -
    std::atan2(heading.y(), heading.x());
  Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
  result.block<3, 3>(0, 0) =
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * level;
  result.block<3, 1>(0, 3) = desired.block<3, 1>(0, 3) -
    result.block<3, 3>(0, 0) * odom_body.block<3, 1>(0, 3);
  return result;
}
}  // namespace open3d_loc
