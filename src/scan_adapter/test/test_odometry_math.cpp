// Copyright 2026
// Unit tests for the pure TF -> Odometry conversion helper.
#include <gtest/gtest.h>

#include <limits>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "scan_adapter/tf_to_odometry_node.hpp"

namespace
{

geometry_msgs::msg::TransformStamped makeTransform(
  double tx, double ty, double tz, double qz, double qw)
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "map";
  tf.header.stamp.sec = 123;
  tf.header.stamp.nanosec = 456;
  tf.child_frame_id = "body";
  tf.transform.translation.x = tx;
  tf.transform.translation.y = ty;
  tf.transform.translation.z = tz;
  tf.transform.rotation.x = 0.0;
  tf.transform.rotation.y = 0.0;
  tf.transform.rotation.z = qz;
  tf.transform.rotation.w = qw;
  return tf;
}

TEST(TfToOdometry, CopiesTranslationRotationAndFrames)
{
  const auto tf = makeTransform(1.5, -2.5, 0.75, 0.38268343, 0.92387953);
  nav_msgs::msg::Odometry out;
  scan_adapter::transformToOdometry(tf, "body", out);

  EXPECT_EQ(out.header.frame_id, "map");
  EXPECT_EQ(out.child_frame_id, "body");
  EXPECT_EQ(out.header.stamp.sec, 123);
  EXPECT_EQ(out.header.stamp.nanosec, 456u);

  EXPECT_DOUBLE_EQ(out.pose.pose.position.x, 1.5);
  EXPECT_DOUBLE_EQ(out.pose.pose.position.y, -2.5);
  EXPECT_DOUBLE_EQ(out.pose.pose.position.z, 0.75);
  EXPECT_NEAR(out.pose.pose.orientation.z, 0.38268343, 1e-8);
  EXPECT_NEAR(out.pose.pose.orientation.w, 0.92387953, 1e-8);
}

TEST(TfToOdometry, ChildFrameIsCallerSupplied)
{
  const auto tf = makeTransform(0.0, 0.0, 0.0, 0.0, 1.0);
  nav_msgs::msg::Odometry out;
  scan_adapter::transformToOdometry(tf, "livox_frame", out);
  EXPECT_EQ(out.child_frame_id, "livox_frame");
}

TEST(TfToOdometry, CovarianceDiagonalIsPositive)
{
  const auto tf = makeTransform(0.0, 0.0, 0.0, 0.0, 1.0);
  nav_msgs::msg::Odometry out;
  scan_adapter::transformToOdometry(tf, "body", out);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_GT(out.pose.covariance[i * 6 + i], 0.0);
    EXPECT_GT(out.twist.covariance[i * 6 + i], 0.0);
  }
}

TEST(TfToOdometry, DoesNotMutateOtherCovarianceEntries)
{
  const auto tf = makeTransform(0.0, 0.0, 0.0, 0.0, 1.0);
  nav_msgs::msg::Odometry out;
  scan_adapter::transformToOdometry(tf, "body", out);
  // Off-diagonal entries stay zero.
  EXPECT_DOUBLE_EQ(out.pose.covariance[1], 0.0);
  EXPECT_DOUBLE_EQ(out.pose.covariance[6], 0.0);
}

TEST(TfToOdometry, HandlesLargeCoordinates)
{
  const auto tf = makeTransform(1.0e3, -1.0e3, 5.0, 0.0, 1.0);
  nav_msgs::msg::Odometry out;
  scan_adapter::transformToOdometry(tf, "body", out);
  EXPECT_DOUBLE_EQ(out.pose.pose.position.x, 1.0e3);
  EXPECT_DOUBLE_EQ(out.pose.pose.position.y, -1.0e3);
}

}  // namespace
