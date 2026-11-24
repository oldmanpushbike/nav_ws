// Copyright 2026
#include "go2w_nav_controller/trajectory_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace go2w_nav_controller
{

namespace
{
constexpr double kEps = 1e-9;

std::size_t segmentIndexAt(const Trajectory & traj, double t)
{
  const auto & pts = traj.points;
  if (t <= pts.front().t) {
    return 0;
  }
  if (t >= pts.back().t) {
    return pts.size() - 2;
  }
  // Linear scan: trajectories are short (tens of points).
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    if (t <= pts[i + 1].t) {
      return i;
    }
  }
  return pts.size() - 2;
}
}  // namespace

double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

Eigen::Vector3d positionAt(const Trajectory & traj, double t)
{
  if (traj.points.empty()) {
    return Eigen::Vector3d::Zero();
  }
  const auto & pts = traj.points;
  if (t <= pts.front().t) {
    return {pts.front().x, pts.front().y, pts.front().z};
  }
  if (t >= pts.back().t) {
    return {pts.back().x, pts.back().y, pts.back().z};
  }
  const std::size_t i = segmentIndexAt(traj, t);
  const auto & a = pts[i];
  const auto & b = pts[i + 1];
  const double span = b.t - a.t;
  const double u = span > kEps ? (t - a.t) / span : 0.0;
  return {
    a.x + (b.x - a.x) * u,
    a.y + (b.y - a.y) * u,
    a.z + (b.z - a.z) * u};
}

Eigen::Vector3d velocityAt(const Trajectory & traj, double t)
{
  if (traj.points.size() < 2) {
    return Eigen::Vector3d::Zero();
  }
  const std::size_t i = segmentIndexAt(traj, t);
  const auto & a = traj.points[i];
  const auto & b = traj.points[i + 1];
  const double span = b.t - a.t;
  if (span <= kEps) {
    return Eigen::Vector3d::Zero();
  }
  return {
    (b.x - a.x) / span,
    (b.y - a.y) / span,
    (b.z - a.z) / span};
}

double closestTime(const Trajectory & traj, const Pose2D & pose)
{
  if (traj.points.empty()) {
    return 0.0;
  }
  double best_t = traj.points.front().t;
  double best_d2 = std::numeric_limits<double>::max();
  for (const auto & p : traj.points) {
    const double dx = p.x - pose.x;
    const double dy = p.y - pose.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_t = p.t;
    }
  }
  return best_t;
}

double desiredYaw(const Trajectory & traj, double t, const Eigen::Vector3d & pos_now,
  double time_forward, double fallback_yaw)
{
  const double t_look = std::min(traj.duration(), t + std::max(0.0, time_forward));
  const Eigen::Vector3d ahead = positionAt(traj, t_look);
  Eigen::Vector2d dir = ahead.head<2>() - pos_now.head<2>();
  if (dir.squaredNorm() > 1e-4) {
    return std::atan2(dir.y(), dir.x());
  }
  // Too close to the look-ahead point: use the instantaneous velocity.
  const Eigen::Vector3d vel = velocityAt(traj, t);
  if (vel.head<2>().squaredNorm() > 1e-4) {
    return std::atan2(vel.y(), vel.x());
  }
  return fallback_yaw;
}

ControlOutput computeControl(
  const Trajectory & traj, const Pose2D & pose, double & exec_time, double dt,
  const ControlParams & params, bool at_goal_by_planner)
{
  ControlOutput out;
  if (!traj.valid()) {
    out.mode = ControlMode::Idle;
    return out;
  }

  const double duration = traj.duration();
  exec_time = std::clamp(exec_time, 0.0, duration);

  const Eigen::Vector3d pos_des = positionAt(traj, exec_time);
  const double yaw_des = desiredYaw(
    traj, exec_time, pos_des, params.time_forward, pose.yaw);
  const double yaw_err = normalizeAngle(yaw_des - pose.yaw);
  out.heading_error = yaw_err;

  const Eigen::Vector2d pos_err(
    pos_des.x() - pose.x, pos_des.y() - pose.y);
  out.position_error = pos_err.norm();

  // --- rotate in place when heading is badly off -------------------------
  if (std::abs(yaw_err) > params.heading_error_threshold) {
    out.mode = ControlMode::Rotate;
    out.frozen = true;
    out.cmd.wz = std::clamp(
      params.kp_yaw * yaw_err, -params.max_vyaw, params.max_vyaw);
    return out;   // do NOT advance exec_time while rotating
  }

  // --- finished? ---------------------------------------------------------
  const bool reached_end = exec_time >= duration - kEps;
  const bool at_goal = at_goal_by_planner ||
    (reached_end && out.position_error < params.finish_dist);
  if (at_goal) {
    // Optional final yaw alignment.
    if (!std::isnan(traj.goal_yaw)) {
      const double goal_err = normalizeAngle(traj.goal_yaw - pose.yaw);
      if (std::abs(goal_err) > params.goal_yaw_tolerance) {
        out.mode = ControlMode::Rotate;
        out.frozen = true;
        out.heading_error = goal_err;
        out.cmd.wz = std::clamp(
          params.kp_yaw * goal_err, -params.max_vyaw, params.max_vyaw);
        return out;
      }
    }
    out.mode = ControlMode::Finished;
    return out;   // zero twist
  }

  // --- normal tracking ---------------------------------------------------
  out.mode = ControlMode::Track;
  exec_time = std::min(duration, exec_time + std::max(0.0, dt));

  const Eigen::Vector3d pos_now = positionAt(traj, exec_time);
  const Eigen::Vector3d vel_des = velocityAt(traj, exec_time);
  const Eigen::Vector2d err(
    pos_now.x() - pose.x, pos_now.y() - pose.y);

  Eigen::Vector2d vel = vel_des.head<2>() + params.kp_pos * err;

  // Clamp the world-frame speed.
  const double speed_cap = std::max(params.max_vx, params.max_vy);
  const double norm = vel.norm();
  if (norm > speed_cap && norm > kEps) {
    vel *= speed_cap / norm;
  }

  // World -> body.
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  out.cmd.vx = std::clamp(c * vel.x() + s * vel.y(), -params.max_vx, params.max_vx);
  out.cmd.vy = std::clamp(-s * vel.x() + c * vel.y(), -params.max_vy, params.max_vy);
  out.cmd.wz = std::clamp(
    params.kp_yaw * yaw_err, -params.max_vyaw, params.max_vyaw);

  // The look-ahead used exec_time before advancing; recompute for the new time
  // so heading and translation stay consistent within one tick.
  const double yaw_des2 = desiredYaw(
    traj, exec_time, pos_now, params.time_forward, pose.yaw);
  out.cmd.wz = std::clamp(
    params.kp_yaw * normalizeAngle(yaw_des2 - pose.yaw),
    -params.max_vyaw, params.max_vyaw);
  return out;
}

namespace
{
double slewStep(double target, double current, double max_delta)
{
  const double delta = target - current;
  if (std::abs(delta) <= max_delta) {
    return target;
  }
  return current + std::copysign(max_delta, delta);
}
}  // namespace

Twist smoothCommand(
  const Twist & target, const Twist & previous, double dt,
  double max_lin_accel, double max_ang_accel, double alpha)
{
  const bool is_zero = std::abs(target.vx) < kEps && std::abs(target.vy) < kEps &&
    std::abs(target.wz) < kEps;
  if (is_zero) {
    // Zero commands bypass smoothing so stopping latency is unchanged.
    return target;
  }
  dt = std::clamp(dt, 1e-3, 0.2);
  alpha = std::clamp(alpha, 0.05, 1.0);
  const auto apply = [&](double tgt, double cur, double accel) {
      const double limited = slewStep(tgt, cur, accel * dt);
      return alpha * limited + (1.0 - alpha) * cur;
    };
  Twist out;
  out.vx = apply(target.vx, previous.vx, max_lin_accel);
  out.vy = apply(target.vy, previous.vy, max_lin_accel);
  out.wz = apply(target.wz, previous.wz, max_ang_accel);
  return out;
}

}  // namespace go2w_nav_controller
