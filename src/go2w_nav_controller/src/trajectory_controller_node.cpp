// Copyright 2026
// Unified trajectory controller.
//
// One implementation tracks every trajectory source:
//   * global A* polyline (converted to TimedTrajectory upstream)
//   * SCAN-Planner B-spline  (converted by scan_trajectory_adapter)
//   * outdoor Gaode route     (converted upstream)
//
// Inputs
//   /local_trajectory              go2w_nav_msgs/TimedTrajectory  (latched)
//   TF map -> base_frame           robot pose
//   /navigation/localization_valid std_msgs/Bool   (optional gate)
//   /go2w_cmd_enabled              std_msgs/Bool   (optional gate)
//   /web_cmd_vel                   Twist           manual override
//   /nav_speed_limit               Float32MultiArray [vx, wz]
//
// Outputs
//   /cmd_vel                       Twist
//   /controller/status             std_msgs/String (JSON, for the web UI)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <Eigen/Geometry>

#include "geometry_msgs/msg/twist.hpp"
#include "go2w_nav_msgs/msg/timed_trajectory.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "go2w_nav_controller/trajectory_tracker.hpp"

namespace go2w_nav_controller
{

class TrajectoryControllerNode : public rclcpp::Node
{
public:
  TrajectoryControllerNode()
  : Node("trajectory_controller")
  {
    // ---- parameters ----
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    control_rate_ = declare_parameter<double>("control_rate", 20.0);

    params_.time_forward = declare_parameter<double>("time_forward", 0.8);
    params_.heading_error_threshold =
      declare_parameter<double>("heading_error_threshold", 0.8);
    params_.kp_pos = declare_parameter<double>("kp_pos", 0.8);
    params_.kp_yaw = declare_parameter<double>("kp_yaw", 1.5);
    params_.max_vx = declare_parameter<double>("max_vx", 0.35);
    params_.max_vy = declare_parameter<double>("max_vy", 0.10);
    params_.max_vyaw = declare_parameter<double>("max_vyaw", 0.6);
    params_.finish_dist = declare_parameter<double>("finish_dist", 0.15);
    params_.goal_yaw_tolerance = declare_parameter<double>("goal_yaw_tolerance", 0.15);

    smooth_enabled_ = declare_parameter<bool>("smooth_cmd_vel", true);
    max_lin_accel_ = declare_parameter<double>("max_lin_accel", 0.6);
    max_ang_accel_ = declare_parameter<double>("max_ang_accel", 1.5);
    filter_alpha_ = declare_parameter<double>("cmd_filter_alpha", 0.35);
    manual_timeout_ = declare_parameter<double>("manual_timeout", 0.5);
    require_localization_ = declare_parameter<bool>("require_localization", false);
    require_bridge_enabled_ = declare_parameter<bool>("require_bridge_enabled", false);
    trajectory_timeout_ = declare_parameter<double>("trajectory_timeout", 3.0);

    // ---- TF ----
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ---- pubs / subs ----
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/controller/status", 10);

    // Trajectories are latched: a late subscriber still receives the last plan.
    traj_sub_ = create_subscription<go2w_nav_msgs::msg::TimedTrajectory>(
      "/local_trajectory", rclcpp::QoS(1).transient_local().reliable(),
      [this](const go2w_nav_msgs::msg::TimedTrajectory::SharedPtr msg) {onTrajectory(msg);});

    manual_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/web_cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {onManual(msg);});

    loc_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/navigation/localization_valid", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        localization_valid_ = msg->data;
        localization_received_ = now();
      });

    bridge_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/go2w_cmd_enabled", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        bridge_enabled_ = msg->data;
        bridge_received_ = now();
      });

    speed_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "/nav_speed_limit", 10,
      [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (msg->data.size() >= 1 && msg->data[0] > 0.0F) {
          runtime_max_vx_ = msg->data[0];
        }
        if (msg->data.size() >= 2 && msg->data[1] > 0.0F) {
          runtime_max_vyaw_ = msg->data[1];
        }
      });

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() {onTimer();});

    last_tick_ = now();
    RCLCPP_INFO(
      get_logger(),
      "trajectory_controller ready: %.0f Hz, look-ahead %.2fs, vx<=%.2f vy<=%.2f wz<=%.2f",
      control_rate_, params_.time_forward, params_.max_vx, params_.max_vy, params_.max_vyaw);
  }

private:
  // ---------------------------------------------------------------- callbacks
  void onTrajectory(const go2w_nav_msgs::msg::TimedTrajectory::SharedPtr msg)
  {
    Trajectory traj;
    traj.points.reserve(msg->points.size());
    if (msg->points.size() != msg->times.size()) {
      RCLCPP_WARN(get_logger(), "trajectory points/times size mismatch, ignoring");
      return;
    }
    for (std::size_t i = 0; i < msg->points.size(); ++i) {
      TrajectoryPoint p;
      p.x = msg->points[i].x;
      p.y = msg->points[i].y;
      p.z = msg->points[i].z;
      p.t = msg->times[i];
      traj.points.push_back(p);
    }
    traj.goal_yaw = msg->goal_yaw;
    traj.cruise_speed = msg->cruise_speed;
    traj.traj_id = msg->traj_id;
    if (!traj.valid()) {
      RCLCPP_WARN(get_logger(), "rejecting invalid trajectory (id=%ld)",
        static_cast<long>(msg->traj_id));
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    traj_ = traj;
    has_traj_ = true;
    traj_received_ = now();
    // Continue from the closest point instead of restarting at t=0, otherwise
    // the target jumps backwards and the robot spins in place on every replan.
    Pose2D pose;
    if (lookupPoseLocked(pose)) {
      exec_time_ = closestTime(traj_, pose);
    } else {
      exec_time_ = 0.0;
    }
    smoothed_ = Twist{};
    RCLCPP_INFO(
      get_logger(), "trajectory %ld accepted: %zu pts, %.2fs, resume at t=%.2fs",
      static_cast<long>(msg->traj_id), traj.points.size(), traj.duration(), exec_time_);
  }

  void onManual(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    manual_cmd_ = *msg;
    manual_received_ = now();
  }

  // ------------------------------------------------------------------- helpers
  bool lookupPoseLocked(Pose2D & pose)
  {
    if (!tf_buffer_) {
      return false;
    }
    const std::string frame = base_frame_.empty() ? "base_link" : base_frame_;
    try {
      const auto tf = tf_buffer_->lookupTransform(
        map_frame_, frame, tf2::TimePointZero, tf2::durationFromSec(0.05));
      pose.x = tf.transform.translation.x;
      pose.y = tf.transform.translation.y;
      pose.yaw = std::atan2(
        2.0 * (tf.transform.rotation.w * tf.transform.rotation.z +
        tf.transform.rotation.x * tf.transform.rotation.y),
        1.0 - 2.0 * (tf.transform.rotation.y * tf.transform.rotation.y +
        tf.transform.rotation.z * tf.transform.rotation.z));
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  bool localizationOkLocked() const
  {
    if (!require_localization_) {
      return true;
    }
    const double age = (now() - localization_received_).seconds();
    return localization_valid_ && age < 1.5;
  }

  bool bridgeOkLocked() const
  {
    if (!require_bridge_enabled_) {
      return true;
    }
    const double age = (now() - bridge_received_).seconds();
    return bridge_enabled_ && age < 1.5;
  }

  void publishTwist(const Twist & twist, bool smooth)
  {
    const auto stamp = now();
    const double dt = std::max(0.0, (stamp - last_tick_).seconds());
    last_tick_ = stamp;

    Twist out = twist;
    if (smooth && smooth_enabled_) {
      out = smoothCommand(twist, smoothed_, dt, max_lin_accel_, max_ang_accel_, filter_alpha_);
    }
    smoothed_ = out;

    geometry_msgs::msg::Twist msg;
    msg.linear.x = out.vx;
    msg.linear.y = out.vy;
    msg.angular.z = out.wz;
    cmd_pub_->publish(msg);
  }

  void publishStatus(const std::string & mode, double vx, double wz, const std::string & reason)
  {
    std_msgs::msg::String msg;
    msg.data = "{\"mode\":\"" + mode + "\",\"vx\":" + std::to_string(vx) +
      ",\"wz\":" + std::to_string(wz) + ",\"reason\":\"" + reason + "\"}";
    status_pub_->publish(msg);
  }

  // ---------------------------------------------------------------------- tick
  void onTimer()
  {
    try {
      onTimerImpl();
    } catch (const std::exception & ex) {
      publishTwist(Twist{}, false);
      RCLCPP_ERROR(get_logger(), "control loop exception: %s", ex.what());
    }
  }

  void onTimerImpl()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto stamp = now();

    // ① Manual override has absolute priority.
    if ((stamp - manual_received_).seconds() < manual_timeout_) {
      const bool nonzero = std::abs(manual_cmd_.linear.x) > 1e-6 ||
        std::abs(manual_cmd_.linear.y) > 1e-6 ||
        std::abs(manual_cmd_.angular.z) > 1e-6;
      if (nonzero) {
        publishTwist(Twist{manual_cmd_.linear.x, manual_cmd_.linear.y,
          manual_cmd_.angular.z}, false);
        publishStatus("manual", manual_cmd_.linear.x, manual_cmd_.angular.z, "");
        return;
      }
    }

    // ② Safety gates.
    if (!localizationOkLocked()) {
      publishTwist(Twist{}, false);
      publishStatus("blocked", 0.0, 0.0, "localization invalid");
      return;
    }
    if (!bridgeOkLocked()) {
      publishTwist(Twist{}, false);
      publishStatus("blocked", 0.0, 0.0, "bridge disabled");
      return;
    }

    // ③ Trajectory freshness.
    if (!has_traj_ || (stamp - traj_received_).seconds() > trajectory_timeout_) {
      publishTwist(Twist{}, false);
      publishStatus("idle", 0.0, 0.0, has_traj_ ? "trajectory stale" : "no trajectory");
      return;
    }

    Pose2D pose;
    if (!lookupPoseLocked(pose)) {
      publishTwist(Twist{}, false);
      publishStatus("blocked", 0.0, 0.0, "no TF");
      return;
    }

    // Runtime speed limits are applied on top of the configured ones.
    ControlParams params = params_;
    if (runtime_max_vx_ > 0.0) {
      params.max_vx = std::min(params.max_vx, runtime_max_vx_);
    }
    if (runtime_max_vyaw_ > 0.0) {
      params.max_vyaw = std::min(params.max_vyaw, runtime_max_vyaw_);
    }

    const auto dt = std::max(0.0, (stamp - last_tick_).seconds());
    const auto out = computeControl(traj_, pose, exec_time_, dt, params, false);

    const char * mode_name = "track";
    switch (out.mode) {
      case ControlMode::Idle: mode_name = "idle"; break;
      case ControlMode::Rotate: mode_name = "rotate"; break;
      case ControlMode::Track: mode_name = "track"; break;
      case ControlMode::Finished: mode_name = "finished"; break;
    }
    publishTwist(out.cmd, out.mode == ControlMode::Track);
    publishStatus(mode_name, out.cmd.vx, out.cmd.wz, "");
  }

  // ---------------------------------------------------------------- members
  std::string map_frame_;
  std::string base_frame_;
  double control_rate_ {20.0};
  ControlParams params_;

  bool smooth_enabled_ {true};
  double max_lin_accel_ {0.6};
  double max_ang_accel_ {1.5};
  double filter_alpha_ {0.35};
  double manual_timeout_ {0.5};
  bool require_localization_ {false};
  bool require_bridge_enabled_ {false};
  double trajectory_timeout_ {3.0};

  Trajectory traj_;
  bool has_traj_ {false};
  double exec_time_ {0.0};
  rclcpp::Time traj_received_ {0, 0, RCL_ROS_TIME};

  Twist smoothed_{};
  rclcpp::Time last_tick_ {0, 0, RCL_ROS_TIME};

  geometry_msgs::msg::Twist manual_cmd_;
  rclcpp::Time manual_received_ {0, 0, RCL_ROS_TIME};

  bool localization_valid_ {false};
  rclcpp::Time localization_received_ {0, 0, RCL_ROS_TIME};
  bool bridge_enabled_ {false};
  rclcpp::Time bridge_received_ {0, 0, RCL_ROS_TIME};

  double runtime_max_vx_ {0.0};
  double runtime_max_vyaw_ {0.0};

  std::mutex mutex_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<go2w_nav_msgs::msg::TimedTrajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr loc_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr bridge_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr speed_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2w_nav_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2w_nav_controller::TrajectoryControllerNode>());
  rclcpp::shutdown();
  return 0;
}
