// Copyright 2026
// Ported from deepglint/FAST_LIO_LOCALIZATION_HUMANOID (Apache-2.0).
// Adapted from ROS 1 to ROS 2 / Open3D 0.18.
//
// Registration helpers: FPFH coarse alignment, multi-scale ICP, and a final
// overlap evaluation. Kept free of ROS types so they can be unit tested.

#pragma once

#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>
// Only pull in the modules we need: <open3d/Open3D.h> drags in the
// visualization module, which requires GLFW headers we do not want to depend on.
#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/BoundingVolume.h>
#include <open3d/pipelines/registration/Feature.h>
#include <open3d/pipelines/registration/Registration.h>
#include <open3d/pipelines/registration/GeneralizedICP.h>

namespace open3d_loc
{

using PointCloudPtr = std::shared_ptr<open3d::geometry::PointCloud>;
using FeaturePtr = std::shared_ptr<open3d::pipelines::registration::Feature>;
using RegistrationResult = open3d::pipelines::registration::RegistrationResult;

// FPFH + RANSAC coarse alignment.
RegistrationResult registrationFpfh(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  const FeaturePtr & source_fpfh,
  const FeaturePtr & target_fpfh,
  double voxel_size,
  bool mutual_filter);

// Single-scale ICP.
// icp_method: 0 point-to-point, 1 point-to-plane, 2 generalized ICP
RegistrationResult registrationIcp(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  double icp_distance_threshold,
  const Eigen::Matrix4d & init_matrix,
  int icp_method,
  int icp_iteration);

// Multi-scale ICP: runs ICP repeatedly, shrinking the correspondence distance
// each pass. Coarse passes absorb large initial errors, fine passes refine.
// Multi-scale ICP. `initial` is the pose that already brings `source` close to
// `target`; the scan and the map live in different frames (odom vs map), so
// starting from identity only works when the two happen to coincide.
Eigen::Matrix4d registrationMultiScaleIcp(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  double voxel_size,
  int icp_method,
  const std::vector<double> & scales,
  const Eigen::Matrix4d & initial = Eigen::Matrix4d::Identity());

// Overlap (fitness) of two clouds under a given transform, measured at the
// given voxel size. Used as the acceptance score.
RegistrationResult registrationEvaluate(
  const PointCloudPtr & source,
  const PointCloudPtr & target,
  double voxel_size,
  const Eigen::Matrix4d & transformation);

// Downsample (+ optional statistical filter and crop) and compute FPFH.
std::pair<PointCloudPtr, FeaturePtr> preprocessPointCloud(
  const PointCloudPtr & cloud,
  double voxel_size,
  bool statistical_filter,
  int neighbors,
  double std_ratio);

}  // namespace open3d_loc
