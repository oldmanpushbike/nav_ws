// Copyright 2026
// Pure trajectory-following math for the unified controller.
//
// No ROS types here so the behaviour can be unit tested deterministically.
// The ROS node in trajectory_controller_node.cpp is a thin wrapper.
//
// Tracking model (derived from SCAN-Planner's closed_loop_controller):
//   1. A time-parameterised trajectory gives both a position and a velocity.
//   2. Desired heading comes from the direction between the current point and
//      the point `time_forward` seconds ahead ("look-ahead by time", not by a
//      fixed distance — a fixed distance makes the target lurch when the speed
//      changes).
//   3. When heading error is large the robot rotates in place first.
//   4. Otherwise velocity = feed-forward trajectory velocity + position feedback.

#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Core>

namespace go2w_nav_controller
{

struct TrajectoryPoint
{
  double x {0.0};
  double y {0.0};
  double z {0.0};
  double t {0.0};    // seconds since trajectory start
};

struct Trajectory
{
  std::vector<TrajectoryPoint> points;
  double goal_yaw {std::numeric_limits<double>::quiet_NaN()};
  double cruise_speed {0.0};
  int64_t traj_id {0};
  bool final_segment {true};  // local rolling segments must not signal arrival

  bool valid() const
  {
    if (points.size() < 2) {
      return false;
    }
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto & p = points[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(p.t) || p.t < 0.0 || (i > 0 && p.t <= points[i - 1].t))
      {
        return false;
      }
    }
    return std::isnan(goal_yaw) || std::isfinite(goal_yaw);
  }

  double duration() const {return points.empty() ? 0.0 : points.back().t;}
};

struct Pose2D
{
  double x {0.0};
  double y {0.0};
  double yaw {0.0};
};

struct ControlParams
{
  double time_forward {0.8};              // s, heading look-ahead
  double heading_error_threshold {0.8};   // rad, enter rotate-in-place above this
  double heading_resume_threshold {0.45}; // rad, resume translation below this
  double kp_pos {0.8};                    // position feedback gain
  double kp_yaw {1.5};                    // heading gain
  double max_vx {0.35};
  double max_vy {0.10};
  double max_vyaw {0.6};
  double finish_dist {0.15};
  double goal_yaw_tolerance {0.15};       // rad
  bool direct_line_tracking {false};      // forward-only, one segment of the polyline at a time
  double line_lookahead_m {0.55};
  double line_max_error_m {0.40};
  bool scan_forward_tracking {false};
};

struct Twist
{
  double vx {0.0};
  double vy {0.0};
  double wz {0.0};
};

// Linear interpolation of position at time t (clamped to the trajectory ends).
Eigen::Vector3d positionAt(const Trajectory & traj, double t);

// Velocity at time t via central difference on the sampled points.
Eigen::Vector3d velocityAt(const Trajectory & traj, double t);

// Time on `traj` whose position is closest to `pose`. Used when a new
// trajectory arrives: instead of resetting the progress to 0 (which makes the
// target jump and the robot spin in place), we continue from the closest point.
double closestTime(const Trajectory & traj, const Pose2D & pose,
  double max_time = std::numeric_limits<double>::infinity(), double min_time = 0.0);

// Desired heading = direction from `pos_now` to the point `time_forward` ahead.
// Falls back to the velocity direction, then to the current heading.
double desiredYaw(const Trajectory & traj, double t, const Eigen::Vector3d & pos_now,
  double time_forward, double fallback_yaw);

enum class ControlMode
{
  Idle,          // no trajectory
  Rotate,        // heading error too large: rotate in place
  Track,         // normal tracking
  WaitingForSegment, // rolling segment ended; hold until the planner sends another
  OffPath,       // outside the tracking corridor; require another plan
  Finished,      // at goal, within tolerances
};

struct TrackingState
{
  bool aligning {false};
  bool aligning_goal {false};
  std::size_t segment {0};
};

struct ControlOutput
{
  Twist cmd;
  ControlMode mode {ControlMode::Idle};
  double heading_error {0.0};
  double position_error {0.0};
  bool has_lookahead {false};
  Eigen::Vector3d lookahead {Eigen::Vector3d::Zero()};
  bool frozen {false};   // ask the planner to pause replanning
};

// One control tick. `exec_time` is advanced by dt unless the robot is rotating
// in place (so the trajectory does not run away while the robot turns).
ControlOutput computeControl(
  const Trajectory & traj, const Pose2D & pose, double & exec_time, double dt,
  const ControlParams & params, bool at_goal_by_planner, TrackingState * state = nullptr);

// Slew-rate limit + first-order filter, shared with the legacy controller.
Twist smoothCommand(
  const Twist & target, const Twist & previous, double dt,
  double max_lin_accel, double max_ang_accel, double alpha);

double normalizeAngle(double angle);

}  // namespace go2w_nav_controller
