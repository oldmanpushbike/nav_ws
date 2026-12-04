#include <cmath>
#include <chrono>
#include <fstream>
#include <open3d/io/PointCloudIO.h>
#include <open3d/geometry/BoundingVolume.h>
#include <iostream>
#include <stdexcept>
#include "open3d_loc/initial_alignment.hpp"
#include "open3d_loc/registration.hpp"

int main(int argc, char ** argv)
{
  using namespace open3d_loc;
  if (argc == 4) {
    // Read-only performance probe: map, captured scan, and 4x4 initial matrix.
    auto map = std::make_shared<open3d::geometry::PointCloud>();
    auto scan = std::make_shared<open3d::geometry::PointCloud>();
    if (!open3d::io::ReadPointCloud(argv[1], *map) || !open3d::io::ReadPointCloud(argv[2], *scan)) {
      throw std::runtime_error("benchmark input missing");
    }
    Eigen::Matrix4d initial;
    std::ifstream matrix(argv[3]);
    for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) matrix >> initial(r, c);
    if (!matrix || !initial.allFinite()) {throw std::runtime_error("invalid initial matrix");}
    map = map->VoxelDownSample(0.3);
    open3d::geometry::OrientedBoundingBox box;
    box.center_ = initial.block<3, 1>(0, 3);
    box.R_ = Eigen::Matrix3d::Identity();
    box.extent_ = Eigen::Vector3d(40.0, 40.0, 20.0);
    auto target = map->Crop(box);
    for (int i = 0; i < 3; ++i) {
      const auto started = std::chrono::steady_clock::now();
      const auto result = registrationMultiScaleIcp(scan, target, 0.3, 1, {1.0, 4.0, 6.0}, initial);
      const auto score = registrationEvaluate(scan, target, 0.3, result);
      const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
      std::cout << "probe " << i << ": target=" << target->points_.size() << " source=" << scan->points_.size()
                << " compute_ms=" << ms << " fitness=" << score.fitness_ << " rmse=" << score.inlier_rmse_ << "\n";
    }
    return 0;
  }
  auto source = std::make_shared<open3d::geometry::PointCloud>();
  // Three perpendicular surfaces constrain translation and all rotation axes.
  for (int i = -15; i <= 15; ++i) {
    for (int j = -15; j <= 15; ++j) {
      source->points_.emplace_back(i * 0.13, j * 0.13, 0.0);
      source->points_.emplace_back(i * 0.13, 2.7, j * 0.13 + 2.0);
      source->points_.emplace_back(2.3, i * 0.13, j * 0.13 + 2.0);
    }
  }
  const auto truth = poseFromRpy(3.0, -1.7, 0.4, 0.0, -13.0 * std::acos(-1.0) / 180.0, 1.5707963267948966);
  auto target = std::make_shared<open3d::geometry::PointCloud>(*source);
  target->Transform(truth);
  // An exact nonidentity initial alignment must remain a full absolute result,
  // never be returned/treated as an incremental correction and multiplied twice.
  const auto result = registrationMultiScaleIcp(source, target, 0.05, 1, {1.0, 2.0, 4.0}, truth);
  if (!result.allFinite() || (result - truth).norm() > 0.03) {
    throw std::runtime_error("ICP must return the absolute map<-odom transform");
  }
  const auto score = registrationEvaluate(source, target, 0.05, result);
  if (score.fitness_ < 0.99 || score.inlier_rmse_ > 0.02) {
    throw std::runtime_error("13-degree scan must align to the leveled map");
  }
  std::cout << "absolute ICP transform and tilted scan: passed\n";
}
