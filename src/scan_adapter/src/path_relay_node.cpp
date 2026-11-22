// Copyright 2026
// Path relay for SCAN-Planner with bounded retransmission.
//
// Why this exists
// ---------------
// SCAN subscribes to `initial_path` with a default (VOLATILE) QoS. If the global
// planner publishes a path while SCAN's subscription is still being matched,
// the message is lost and the FSM stays in INIT forever.
//
// A naive fix is to republish forever, but that is harmful: **every message on
// `initial_path` triggers a new global trajectory plan inside SCAN**, which
// resets the controller's execution timer. Observed symptom: trajectory
// duration oscillating between 1.8 s and 83.8 s on the same route, and the
// robot spinning in place.
//
// The compromise implemented here: republish the *new* path a few times over a
// short window (default 5 times / 400 ms), enough to cover DDS discovery, then
// stop. A path that has already been delivered is never re-sent.
//
// Input : <input_path>   (default /planned_path)
// Output: <output_path>  (default /initial_path)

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
    repeat_count_ = declare_parameter<int>("repeat_count", 5);
    repeat_period_ms_ = declare_parameter<int>("repeat_period_ms", 400);

    auto out_qos = rclcpp::QoS(10).reliable();
    pub_ = create_publisher<nav_msgs::msg::Path>(output_, out_qos);
    sub_ = create_subscription<nav_msgs::msg::Path>(
      input_, 10,
      [this](const nav_msgs::msg::Path::SharedPtr msg) {onPath(msg);});

    // Timer only runs while a burst is in progress.
    timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(50, repeat_period_ms_)),
      [this]() {onTimer();});
    timer_->cancel();

    RCLCPP_INFO(
      get_logger(),
      "Path relay: %s -> %s (repeat %d times @ %d ms, then stop)",
      input_.c_str(), output_.c_str(), repeat_count_, repeat_period_ms_);
  }

private:
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg) {
      return;
    }

    if (msg->poses.empty()) {
      // An empty path means "navigation stopped". Forward once so SCAN can
      // clear its own state, but do not burst.
      pub_->publish(*msg);
      leftover_ = 0;
      has_path_ = false;
      timer_->cancel();
      RCLCPP_INFO(get_logger(), "Forwarded empty path (navigation stopped)");
      return;
    }

    latest_ = *msg;
    has_path_ = true;
    // First copy goes out immediately, the rest via the timer.
    pub_->publish(latest_);
    leftover_ = std::max(0, repeat_count_ - 1);
    if (leftover_ > 0) {
      timer_->reset();
    } else {
      timer_->cancel();
    }
    RCLCPP_INFO(
      get_logger(), "Relayed path with %zu poses (repeat %d more)",
      msg->poses.size(), leftover_);
  }

  void onTimer()
  {
    if (!has_path_ || leftover_ <= 0) {
      timer_->cancel();
      return;
    }
    pub_->publish(latest_);
    --leftover_;
    if (leftover_ <= 0) {
      timer_->cancel();
      RCLCPP_INFO(get_logger(), "Path relay burst finished");
    }
  }

  std::string input_;
  std::string output_;
  int repeat_count_ {5};
  int repeat_period_ms_ {400};
  int leftover_ {0};
  bool has_path_ {false};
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
