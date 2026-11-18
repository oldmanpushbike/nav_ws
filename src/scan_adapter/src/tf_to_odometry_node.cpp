// Copyright 2026
#include "scan_adapter/tf_to_odometry_node.hpp"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/exceptions.h"

namespace scan_adapter
{

TfToOdometryNode::TfToOdometryNode()
: Node("tf_to_odometry_node")
{
  map_frame_ = declare_parameter<std::string>("map_frame", "map");
  body_frame_ = declare_parameter<std::string>("body_frame", "body");
  sensor_frame_ = declare_parameter<std::string>("sensor_frame", "livox_frame");
  publish_rate_ = declare_parameter<double>("publish_rate", 50.0);
  warn_period_ = declare_parameter<double>("warn_period", 5.0);
  const auto body_topic = declare_parameter<std::string>("body_pose_topic", "/body_pose");
  const auto sensor_topic = declare_parameter<std::string>("sensor_pose_topic", "/sensor_pose");

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  body_pub_ = create_publisher<nav_msgs::msg::Odometry>(body_topic, 10);
  sensor_pub_ = create_publisher<nav_msgs::msg::Odometry>(sensor_topic, 10);

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_));
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&TfToOdometryNode::publishOnce, this));

  RCLCPP_INFO(
    get_logger(),
    "TF->Odometry adapter: %s -> %s => %s ; %s -> %s => %s ; rate=%.1f Hz",
    map_frame_.c_str(), body_frame_.c_str(), body_topic.c_str(),
    map_frame_.c_str(), sensor_frame_.c_str(), sensor_topic.c_str(),
    publish_rate_);
}

void TfToOdometryNode::publishOnce()
{
  // Body pose
  try {
    const auto tf = tf_buffer_->lookupTransform(
      map_frame_, body_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
    nav_msgs::msg::Odometry msg;
    transformToOdometry(tf, body_frame_, msg);
    body_pub_->publish(msg);
    if (body_warned_) {
      RCLCPP_INFO(get_logger(), "Body TF available again.");
      body_warned_ = false;
    }
  } catch (const tf2::TransformException & ex) {
    if (!body_warned_) {
      RCLCPP_WARN(
        get_logger(), "Cannot resolve %s -> %s: %s",
        map_frame_.c_str(), body_frame_.c_str(), ex.what());
      body_warned_ = true;
    }
  }

  // Sensor pose
  try {
    const auto tf = tf_buffer_->lookupTransform(
      map_frame_, sensor_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
    nav_msgs::msg::Odometry msg;
    transformToOdometry(tf, sensor_frame_, msg);
    sensor_pub_->publish(msg);
    if (sensor_warned_) {
      RCLCPP_INFO(get_logger(), "Sensor TF available again.");
      sensor_warned_ = false;
    }
  } catch (const tf2::TransformException & ex) {
    if (!sensor_warned_) {
      RCLCPP_WARN(
        get_logger(), "Cannot resolve %s -> %s: %s",
        map_frame_.c_str(), sensor_frame_.c_str(), ex.what());
      sensor_warned_ = true;
    }
  }
}

}  // namespace scan_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scan_adapter::TfToOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
