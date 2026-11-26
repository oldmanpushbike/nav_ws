// Copyright 2026
// Ported from deepglint/FAST_LIO_LOCALIZATION_HUMANOID (Apache-2.0).
// ROS 1 -> ROS 2 / Open3D 0.18 adaptation.

#include "open3d_loc/registration.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace open3d_loc
{

namespace reg = open3d::pipelines::registration;

RegistrationResult registrationFpfh(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  const FeaturePtr & source_fpfh,
  const FeaturePtr & target_fpfh,
  double voxel_size,
  bool mutual_filter)
{
  const double distance_threshold = 1.5 * voxel_size;

  std::vector<std::reference_wrapper<const reg::CorrespondenceChecker>> checkers;
  reg::CorrespondenceCheckerBasedOnEdgeLength checker_edge(0.9);
  reg::CorrespondenceCheckerBasedOnDistance checker_dist(distance_threshold);
  checkers.push_back(checker_edge);
  checkers.push_back(checker_dist);

  return reg::RegistrationRANSACBasedOnFeatureMatching(
    *source, *target, *source_fpfh, *target_fpfh,
    mutual_filter, distance_threshold,
    reg::TransformationEstimationPointToPoint(false),
    4, checkers,
    reg::RANSACConvergenceCriteria(1000000, 0.999));
}

RegistrationResult registrationIcp(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  double icp_distance_threshold,
  const Eigen::Matrix4d & init_matrix,
  int icp_method,
  int icp_iteration)
{
  auto source_transformed = std::make_shared<open3d::geometry::PointCloud>(*source);
  source_transformed->Transform(init_matrix);

  const auto criteria = reg::ICPConvergenceCriteria(1e-6, 1e-6, icp_iteration);

  switch (icp_method) {
    case 0:
      return reg::RegistrationICP(
        *source_transformed, *target, icp_distance_threshold, Eigen::Matrix4d::Identity(),
        reg::TransformationEstimationPointToPoint(), criteria);
    case 2:
      return reg::RegistrationGeneralizedICP(
        *source_transformed, *target, icp_distance_threshold, Eigen::Matrix4d::Identity(),
        reg::TransformationEstimationForGeneralizedICP(), criteria);
    case 1:
    default:
      return reg::RegistrationICP(
        *source_transformed, *target, icp_distance_threshold, Eigen::Matrix4d::Identity(),
        reg::TransformationEstimationPointToPlane(), criteria);
  }
}

Eigen::Matrix4d registrationMultiScaleIcp(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  double voxel_size,
  int icp_method,
  const std::vector<double> & scales,
  const Eigen::Matrix4d & initial)
{
  if (scales.empty()) {
    return Eigen::Matrix4d::Identity();
  }

  struct PcdPair
  {
    PointCloudPtr src;
    PointCloudPtr tgt;
    double voxel_size;
    double icp_threshold;
  };
  std::vector<PcdPair> pairs;
  pairs.reserve(scales.size());
  for (double s : scales) {
    PcdPair p;
    p.voxel_size = voxel_size * s;
    p.icp_threshold = p.voxel_size * 1.5;
    pairs.push_back(p);
  }

  // Preprocess coarse -> fine. Done serially: the extra threads in the
  // original implementation mainly helped wall-clock time, and this node runs
  // at a few Hz at most.
  for (auto & p : pairs) {
    p.src = source->VoxelDownSample(p.voxel_size);
    p.tgt = target->VoxelDownSample(p.voxel_size);
    p.tgt->EstimateNormals(
      open3d::geometry::KDTreeSearchParamHybrid(p.voxel_size * 2, 30));
  }

  // Run from the largest scale (most tolerant) down to the finest, starting
  // from the caller's guess. Using identity here made registration fail
  // whenever the scan frame and the map frame did not already coincide.
  Eigen::Matrix4d matrix_icp = initial;
  for (int i = static_cast<int>(pairs.size()) - 1; i >= 0; --i) {
    const auto & p = pairs[static_cast<std::size_t>(i)];
    if (p.src->IsEmpty() || p.tgt->IsEmpty()) {
      continue;
    }
    auto result = registrationIcp(
      p.src, p.tgt, p.icp_threshold, matrix_icp, icp_method, 30);
    matrix_icp = result.transformation_ * matrix_icp;
  }
  return matrix_icp;
}

RegistrationResult registrationEvaluate(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  double voxel_size,
  const Eigen::Matrix4d & transformation)
{
  auto src_down = source->VoxelDownSample(voxel_size);
  auto tgt_down = target->VoxelDownSample(voxel_size);
  return reg::EvaluateRegistration(
    *src_down, *tgt_down, voxel_size * 1.5, transformation);
}

std::pair<PointCloudPtr, FeaturePtr> preprocessPointCloud(
  const PointCloudPtr & cloud,
  double voxel_size,
  bool statistical_filter,
  int neighbors,
  double std_ratio)
{
  if (!cloud || cloud->IsEmpty()) {
    return {cloud, std::make_shared<reg::Feature>()};
  }

  PointCloudPtr pcd = cloud;
  // RemoveNonFinitePoints returns a PointCloud by value in Open3D 0.18.
  pcd = std::make_shared<open3d::geometry::PointCloud>(
    pcd->RemoveNonFinitePoints(true, true));

  if (statistical_filter) {
    auto filtered = pcd->RemoveStatisticalOutliers(
      static_cast<std::size_t>(neighbors), std_ratio, false);
    pcd = std::get<0>(filtered);
  }

  pcd = pcd->VoxelDownSample(voxel_size);

  pcd->EstimateNormals(
    open3d::geometry::KDTreeSearchParamHybrid(voxel_size * 2, 30));
  pcd->OrientNormalsToAlignWithDirection();

  auto fpfh = reg::ComputeFPFHFeature(
    *pcd, open3d::geometry::KDTreeSearchParamHybrid(voxel_size * 5, 100));

  return {pcd, fpfh};
}

}  // namespace open3d_loc
