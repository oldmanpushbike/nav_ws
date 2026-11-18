// Copyright 2026
#include "scan_adapter/tf_to_odometry_node.hpp"

namespace scan_adapter
{

void transformToOdometry(
  const geometry_msgs::msg::TransformStamped & tf,
  const std::string & child_frame,
  nav_msgs::msg::Odometry & out)
{
  out.header.stamp = tf.header.stamp;
  out.header.frame_id = tf.header.frame_id;
  out.child_frame_id = child_frame;

  out.pose.pose.position.x = tf.transform.translation.x;
  out.pose.pose.position.y = tf.transform.translation.y;
  out.pose.pose.position.z = tf.transform.translation.z;
  out.pose.pose.orientation = tf.transform.rotation;

  // SCAN-Planner does not fuse these values, but a non-zero diagonal keeps any
  // downstream consumer from treating the covariance as zero (unknown).
  for (std::size_t i = 0; i < 6; ++i) {
    out.pose.covariance[i * 6 + i] = 1.0e-3;
    out.twist.covariance[i * 6 + i] = 1.0e-3;
  }
}

}  // namespace scan_adapter
