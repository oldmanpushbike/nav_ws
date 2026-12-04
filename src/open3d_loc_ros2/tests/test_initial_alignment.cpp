#include <cmath>
#include <iostream>
#include <stdexcept>
#include "open3d_loc/initial_alignment.hpp"
#include "open3d_loc/gravity_initializer.hpp"

using namespace open3d_loc;

void require(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

int main()
{
  const double pi = std::acos(-1.0);
  for (double tilt : {-13.0, 13.0}) {
    for (double yaw : {0.0, pi / 2.0, -pi / 2.0}) {
      const auto mounted_body = poseFromRpy(4.0, -2.0, 0.4, 0.0, tilt * pi / 180.0, yaw);
      const Eigen::Vector3d up_body = mounted_body.block<3, 3>(0, 0).transpose() * Eigen::Vector3d::UnitZ();
      const auto odom_body = poseFromRpy(1.2, 0.6, -0.1, 0.03, -0.02, 0.4);
      const Eigen::Vector3d up_odom = odom_body.block<3, 3>(0, 0) * up_body;
      const auto desired = poseFromRpy(4.0, -2.0, 0.4, 0.0, 0.0, yaw);
      const auto transform = initialMapToOdom(desired, odom_body, up_odom);
      require((transform.block<3, 3>(0, 0) * up_odom - Eigen::Vector3d::UnitZ()).norm() < 1e-10,
        "gravity must be vertical after correction");
      const Eigen::Matrix4d actual_body = transform * odom_body;
      require((actual_body.block<3, 1>(0, 3) - desired.block<3, 1>(0, 3)).norm() < 1e-10,
        "initial position must account for nonzero odometry");
      const auto forward = actual_body.block<3, 1>(0, 0);
      require(std::abs(std::remainder(std::atan2(forward.y(), forward.x()) - yaw, 2.0 * pi)) < 1e-10,
        "yaw must be radians, not degrees");
      require((initialMapToOdom(mounted_body, odom_body) * odom_body - mounted_body).norm() < 1e-10,
        "full-pose mode must compose inverse odometry");
      for (double units : {1.0, 9.80665}) {
        GravityInitializer gravity(50);
        std::optional<Eigen::Vector3d> estimated;
        for (int i = 0; i < 49; ++i) {
          estimated = gravity.add(up_body * units, Eigen::Vector3d::Zero(),
            odom_body.block<3, 3>(0, 0), 0.01);
          require(!estimated, "not enough static IMU samples");
        }
        estimated = gravity.add(up_body * units, Eigen::Vector3d::Zero(),
          odom_body.block<3, 3>(0, 0), 0.01);
        require(estimated && (*estimated - up_odom).norm() < 1e-10,
          "gravity initialization must support both g and SI units");
      }
    }
  }
  GravityInitializer moving(10);
  for (int i = 0; i < 30; ++i) {
    require(!moving.add(Eigen::Vector3d::UnitZ(), Eigen::Vector3d(0.0, 0.0, 0.3),
      Eigen::Matrix3d::Identity(), 0.01), "moving IMU must not initialize gravity");
    require(!moving.add(Eigen::Vector3d::UnitZ(), Eigen::Vector3d::Zero(),
      Eigen::Matrix3d::Identity(), 1.0), "stale odometry must not initialize gravity");
  }
  GravityInitializer vibrating(10);
  for (int i = 0; i < 10; ++i) {
    const double angle = (i % 2 ? -0.1 : 0.1);
    const Eigen::Vector3d acceleration(std::sin(angle), 0.0, std::cos(angle));
    require(!vibrating.add(acceleration, Eigen::Vector3d::Zero(),
      Eigen::Matrix3d::Identity(), 0.0), "unstable gravity samples must be rejected");
  }
  std::cout << "initial alignment and static gravity: passed\n";
}
