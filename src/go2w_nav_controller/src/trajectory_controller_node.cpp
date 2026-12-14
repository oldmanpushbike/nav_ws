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
#include <limits>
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
    odom_frame_ = declare_parameter<std::string>("tracking_odom_frame", "");
    control_rate_ = declare_parameter<double>("control_rate", 20.0);

    params_.time_forward = declare_parameter<double>("time_forward", 0.8);
    params_.heading_error_threshold =
      declare_parameter<double>("heading_error_threshold", 0.8);
    params_.heading_resume_threshold = declare_parameter<double>("heading_resume_threshold", 0.45);
    params_.kp_pos = declare_parameter<double>("kp_pos", 0.8);
    params_.kp_yaw = declare_parameter<double>("kp_yaw", 1.5);
    params_.max_vx = declare_parameter<double>("max_vx", 0.35);
    params_.max_vy = declare_parameter<double>("max_vy", 0.10);
    params_.max_vyaw = declare_parameter<double>("max_vyaw", 0.6);
    params_.finish_dist = declare_parameter<double>("finish_dist", 0.15);
    params_.goal_yaw_tolerance = declare_parameter<double>("goal_yaw_tolerance", 0.15);
    params_.direct_line_tracking = declare_parameter<bool>("direct_line_tracking", false);
    params_.scan_forward_tracking = declare_parameter<bool>("scan_forward_tracking", false);
    params_.line_lookahead_m = declare_parameter<double>("line_lookahead_m", 0.55);
    params_.line_max_error_m = declare_parameter<double>("line_max_error_m", 0.40);
    trace_tracking_ = declare_parameter<bool>("trace_tracking", false);

    smooth_enabled_ = declare_parameter<bool>("smooth_cmd_vel", true);
    max_lin_accel_ = declare_parameter<double>("max_lin_accel", 0.6);
    max_ang_accel_ = declare_parameter<double>("max_ang_accel", 1.5);
    filter_alpha_ = declare_parameter<double>("cmd_filter_alpha", 0.35);
    manual_timeout_ = declare_parameter<double>("manual_timeout", 0.5);
    allow_manual_override_ = declare_parameter<bool>("allow_manual_override", true);
    require_localization_ = declare_parameter<bool>("require_localization", false);
    localization_timeout_ = declare_parameter<double>("localization_timeout", 1.5);
    require_bridge_enabled_ = declare_parameter<bool>("require_bridge_enabled", false);
    trajectory_timeout_ = declare_parameter<double>("trajectory_timeout", 3.0);
    allow_retained_path_ = declare_parameter<bool>("allow_retained_path", false);
    preview_only_ = declare_parameter<bool>("preview_only", false);
    if (declare_parameter<bool>("scan_execution_feedback", false)) {
      scan_frozen_pub_ = create_publisher<std_msgs::msg::Bool>("/planning/go2_execution_frozen", 10);
    }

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
    if (msg->header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "trajectory is not in the tracking frame, ignoring");
      return;
    }
    if (msg->points.empty() && msg->times.empty()) {
      std::lock_guard<std::mutex> lock(mutex_);
      has_traj_ = false;
      retained_path_ = false;
      tracking_state_ = TrackingState{};
      trace_has_pose_ = false;
      return;
    }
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
    traj.final_segment = msg->source != 2 || std::isfinite(msg->goal_yaw);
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
    corridor_fault_ = false;
    trace_has_pose_ = false;
    if (params_.direct_line_tracking) tracking_state_ = TrackingState{};
    retained_path_ = allow_retained_path_ && msg->source == 1;
    traj_received_ = now();
    // SCAN plans from current odometry. Join near the beginning so a later
    // segment passing close to the robot cannot skip the intervening detour.
    Pose2D pose;
    if (lookupPoseLocked(pose)) {
      exec_time_ = (msg->source == 2 || retained_path_) ?
        closestTime(traj_, pose, 0.6) : closestTime(traj_, pose);
    } else {
      exec_time_ = 0.0;
    }
    // Keep command filter state across replans to avoid a periodic speed dip.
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
      const auto toEigen = [](const auto & message) {
        const auto & t = message.transform.translation;
        const auto & q = message.transform.rotation;
        Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
        const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
        if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-6) {
          throw std::runtime_error("invalid pose quaternion");
        }
        result.linear() = rotation.normalized().toRotationMatrix();
        result.translation() = Eigen::Vector3d(t.x, t.y, t.z);
        return result;
      };
      Eigen::Isometry3d map_base;
      if (odom_frame_.empty()) {
        map_base = toEigen(tf_buffer_->lookupTransform(
          map_frame_, frame, tf2::TimePointZero, tf2::durationFromSec(0.05)));
      } else {
        // A single latest TF lookup uses the latest *common* time for the chain,
        // so the slow ICP transform freezes the otherwise fast body odometry.
        const auto map_odom = tf_buffer_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
        const auto odom_base = tf_buffer_->lookupTransform(odom_frame_, frame, tf2::TimePointZero);
        const auto stamp = now();
        const double odom_age = (stamp - rclcpp::Time(odom_base.header.stamp)).seconds();
        const double loc_age = (stamp - rclcpp::Time(map_odom.header.stamp)).seconds();
        if (odom_age < -0.05 || odom_age > 0.30 || loc_age < -0.05 || loc_age > 2.5) {
          return false;
        }
        map_base = toEigen(map_odom) * toEigen(odom_base);
      }
      pose.x = map_base.translation().x();
      pose.y = map_base.translation().y();
      pose.yaw = std::atan2(map_base.linear()(1, 0), map_base.linear()(0, 0));
      return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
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
    return localization_valid_ && age >= 0.0 && age < localization_timeout_;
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
    if (!smooth) {
      tracking_state_.aligning = false;
    }

    geometry_msgs::msg::Twist msg;
    msg.linear.x = out.vx;
    msg.linear.y = out.vy;
    msg.angular.z = out.wz;
    cmd_pub_->publish(msg);
  }

  void publishStatus(const std::string & mode, double vx, double wz, const std::string & reason,
    bool scan_frozen = true, const ControlOutput * tracking = nullptr)
  {
    if (scan_frozen_pub_) {
      std_msgs::msg::Bool frozen;
      frozen.data = scan_frozen;
      scan_frozen_pub_->publish(frozen);
    }
    std_msgs::msg::String msg;
    msg.data = "{\"mode\":\"" + mode + "\",\"vx\":" + std::to_string(vx) +
      ",\"wz\":" + std::to_string(wz) + ",\"reason\":\"" + reason + "\"";
    if (tracking && tracking->has_lookahead && tracking->lookahead.allFinite()) {
      const auto & p = tracking->lookahead;
      msg.data += ",\"lookahead\":{\"frame_id\":\"" + map_frame_ + "\",\"traj_id\":" +
        std::to_string(traj_.traj_id) + ",\"x\":" + std::to_string(p.x()) +
        ",\"y\":" + std::to_string(p.y()) + ",\"z\":" + std::to_string(p.z()) + "}";
      msg.data += ",\"vy\":" + std::to_string(smoothed_.vy) +
        ",\"heading_error\":" + std::to_string(tracking->heading_error);
    }
    msg.data += "}";
    status_pub_->publish(msg);
  }

  void traceTracking(const Pose2D & pose, const ControlOutput & output,
    const char * mode, const rclcpp::Time & stamp)
  {
    if (!trace_tracking_) return;
    const double elapsed = trace_has_pose_ ? (stamp - trace_stamp_).seconds() : 0.0;
    if (trace_has_pose_ && elapsed >= 0.0 && elapsed < 0.095) return;
    const double yaw_rate = elapsed >= 0.095 && elapsed <= 0.35 ?
      normalizeAngle(pose.yaw - trace_yaw_) / elapsed : std::numeric_limits<double>::quiet_NaN();
    trace_has_pose_ = true;
    trace_stamp_ = stamp;
    trace_yaw_ = pose.yaw;
    RCLCPP_INFO(get_logger(),
      "Tracking trace: traj=%ld mode=%s pose=(%.3f,%.3f,%.3f) yaw_rate=%.3f "
      "cross_or_pos_err=%.3f heading_err=%.3f target_valid=%d target=(%.3f,%.3f) "
      "raw=(%.3f,%.3f,%.3f) sent=(%.3f,%.3f,%.3f)",
      static_cast<long>(traj_.traj_id), mode, pose.x, pose.y, pose.yaw, yaw_rate,
      output.position_error, output.heading_error, static_cast<int>(output.has_lookahead),
      output.lookahead.x(), output.lookahead.y(), output.cmd.vx, output.cmd.vy, output.cmd.wz,
      smoothed_.vx, smoothed_.vy, smoothed_.wz);
  }

  // ---------------------------------------------------------------------- tick
  void onTimer()
  {
    try {
      onTimerImpl();
    } catch (const std::exception & ex) {
      publishTwist(Twist{}, false);
      publishStatus("blocked", 0.0, 0.0, "control loop exception");
      RCLCPP_ERROR(get_logger(), "control loop exception: %s", ex.what());
    }
  }

  void onTimerImpl()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto stamp = now();
    if (preview_only_) {
      // No drive command, even if a bridge is already enabled by another client.
      publishTwist(Twist{}, false);
      publishStatus("blocked", 0.0, 0.0, "SCAN preview only");
      return;
    }

    // ① Manual override has absolute priority.
    if (allow_manual_override_ && (stamp - manual_received_).seconds() < manual_timeout_) {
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

    // ③ Trajectory freshness and corridor fault (latched until a new plan).
    if (corridor_fault_) {
      publishTwist(Twist{}, false);
      publishStatus("blocked", 0.0, 0.0, "tracking corridor exceeded");
      return;
    }
    if (!has_traj_ || (!retained_path_ && (stamp - traj_received_).seconds() > trajectory_timeout_)) {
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
    const auto out = computeControl(traj_, pose, exec_time_, dt, params, false, &tracking_state_);

    const char * mode_name = "track";
    const char * reason = "";
    switch (out.mode) {
      case ControlMode::Idle: mode_name = "idle"; break;
      case ControlMode::Rotate: mode_name = "rotate"; break;
      case ControlMode::Track: mode_name = "track"; break;
      case ControlMode::WaitingForSegment: mode_name = "waiting_segment"; break;
      case ControlMode::OffPath:
        corridor_fault_ = true;
        mode_name = "blocked";
        reason = "tracking corridor exceeded";
        break;
      case ControlMode::Finished: mode_name = "finished"; break;
    }
    if ((params_.direct_line_tracking || params_.scan_forward_tracking) &&
      smoothed_.wz * out.cmd.wz <= 0.0)
    {
      // Do not carry angular velocity from the previous steering direction.
      smoothed_.wz = 0.0;
    }
    if (out.mode == ControlMode::Rotate) {
      // Stop translating immediately; ramp only the yaw command.
      smoothed_.vx = smoothed_.vy = 0.0;
    }
    publishTwist(out.cmd, out.mode == ControlMode::Track || out.mode == ControlMode::Rotate);
    publishStatus(mode_name, smoothed_.vx, smoothed_.wz, reason, out.frozen, &out);
    traceTracking(pose, out, mode_name, stamp);
  }

  // ---------------------------------------------------------------- members
  std::string map_frame_;
  std::string base_frame_;
  std::string odom_frame_;
  double control_rate_ {20.0};
  ControlParams params_;

  bool smooth_enabled_ {true};
  double max_lin_accel_ {0.6};
  double max_ang_accel_ {1.5};
  double filter_alpha_ {0.35};
  double manual_timeout_ {0.5};
  bool allow_manual_override_ {true};
  bool require_localization_ {false};
  double localization_timeout_ {1.5};
  bool require_bridge_enabled_ {false};
  double trajectory_timeout_ {3.0};
  bool allow_retained_path_ {false};
  bool retained_path_ {false};
  bool corridor_fault_ {false};
  bool trace_tracking_ {false};
  bool trace_has_pose_ {false};
  double trace_yaw_ {0.0};
  rclcpp::Time trace_stamp_ {0, 0, RCL_ROS_TIME};
  bool preview_only_ {false};

  Trajectory traj_;
  bool has_traj_ {false};
  double exec_time_ {0.0};
  TrackingState tracking_state_;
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
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr scan_frozen_pub_;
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
