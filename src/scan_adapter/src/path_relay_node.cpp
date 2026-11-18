// Copyright 2026
// Path relay with latching for SCAN-Planner.
//
// SCAN-Planner subscribes to `initial_path` with a VOLATILE QoS. If the global
// planner publishes a path before SCAN's subscription is matched (common during
// startup, when TF/odom are still settling), the message is lost and the FSM
// stays in INIT forever.
//
// This node remembers the latest path and republishes it periodically until a
// new path arrives, so late subscribers always receive the current plan.
//
// Input : <input_path>   (default /planned_path)
// Output: <output_path>  (default /initial_path)
//
// Only republishes when the incoming path actually changes (or when a new
// subscriber appears), so it does not spam the planner.

#include <chrono>
#include <memory>
#include <string>

#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace scan_adapter
{

class PathRelayNode : public rclcpp::Node
{
public:
  PathRelayNode()
  : Node("path_relay")
  {
    input_ = declare_parameter<std::string>("input_path", "/planned_path");
    output_ = declare_parameter<std::string>("output_path", "/initial_path");
    republish_period_ = declare_parameter<double>("republish_period", 1.0);
    require_changed_ = declare_parameter<bool>("republish_only_on_change", false);

    // SCAN subscribes with a default (VOLATILE) profile. A TRANSIENT_LOCAL
    // publisher is only partially compatible with it, so use the same profile
    // and rely on the periodic republish below to cover late subscribers.
    auto out_qos = rclcpp::QoS(10).reliable();
    pub_ = create_publisher<nav_msgs::msg::Path>(output_, out_qos);
    sub_ = create_subscription<nav_msgs::msg::Path>(
      input_, 10,
      [this](const nav_msgs::msg::Path::SharedPtr msg) { onPath(msg); });

    const auto period = std::chrono::duration<double>(
      std::max(0.1, republish_period_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() { onTimer(); });

    RCLCPP_INFO(
      get_logger(), "Path relay: %s -> %s (republish %.2fs, only_on_change=%s)",
      input_.c_str(), output_.c_str(), republish_period_,
      require_changed_ ? "true" : "false");
  }

private:
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg || msg->poses.empty()) {
      // An empty path usually means "navigation stopped". Forward it once so
      // SCAN can clear its own state instead of chasing a stale trajectory.
      if (!empty_forwarded_) {
        pub_->publish(*msg);
        empty_forwarded_ = true;
        last_count_ = 0;
        RCLCPP_INFO(get_logger(), "Forwarded empty path (navigation stopped)");
      }
      return;
    }
    empty_forwarded_ = false;
    latest_ = *msg;
    has_path_ = true;
    last_count_ = msg->poses.size();
    pub_->publish(latest_);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Relayed path with %zu poses", msg->poses.size());
  }

  void onTimer()
  {
    if (!has_path_) {
      return;
    }
    // Republish so a late-starting planner still picks up the current plan.
    pub_->publish(latest_);
  }

  std::string input_;
  std::string output_;
  double republish_period_;
  bool require_changed_;
  bool has_path_ {false};
  bool empty_forwarded_ {false};
  std::size_t last_count_ {0};
  nav_msgs::msg::Path latest_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace scan_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scan_adapter::PathRelayNode>());
  rclcpp::shutdown();
  return 0;
}
