// Copyright 2026
// TF -> Odometry adapter for SCAN-Planner integration.
//
// SCAN-Planner subscribes to Odometry topics (body_pose / sensor_pose) instead
// of reading TF. This node republishes the existing TF tree as Odometry so the
// planner can consume the pose without touching the rest of the stack.
//
// Publishes:
//   <body_pose_topic>    : map -> body   (or configured body frame)
//   <sensor_pose_topic>  : map -> sensor frame
//
// Both messages carry the same stamp so downstream message_filters based
// consumers stay in sync.

#ifndef SCAN_ADAPTER__TF_TO_ODOMETRY_NODE_HPP_
#define SCAN_ADAPTER__TF_TO_ODOMETRY_NODE_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace scan_adapter
{

// Pure helper: copy a transform into an Odometry message.
// Defined in src/odometry_math.cpp so unit tests can link it without a node.
void transformToOdometry(
  const geometry_msgs::msg::TransformStamped & tf,
  const std::string & child_frame,
  nav_msgs::msg::Odometry & out);

class TfToOdometryNode : public rclcpp::Node
{
public:
  TfToOdometryNode();

private:
  void publishOnce();
  geometry_msgs::msg::TransformStamped lookupPose(const std::string & frame);

  std::string map_frame_;
  std::string odom_frame_;
  std::string body_frame_;
  std::string sensor_frame_;
  double publish_rate_;
  double warn_period_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr body_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr sensor_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool body_warned_ {false};
  bool sensor_warned_ {false};
};

}  // namespace scan_adapter

#endif  // SCAN_ADAPTER__TF_TO_ODOMETRY_NODE_HPP_
