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

double closestTime(const Trajectory & traj, const Pose2D & pose, double max_time, double min_time)
{
  if (traj.points.empty()) {
    return 0.0;
  }
  double best_t = std::clamp(min_time, traj.points.front().t, traj.duration());
  double best_d2 = std::numeric_limits<double>::max();
  const Eigen::Vector2d position(pose.x, pose.y);
  for (std::size_t i = 0; i + 1 < traj.points.size(); ++i) {
    const auto & a = traj.points[i];
    const auto & b = traj.points[i + 1];
    if (a.t > max_time) {
      break;
    }
    if (b.t < min_time) {
      continue;
    }
    const Eigen::Vector2d origin(a.x, a.y);
    const Eigen::Vector2d delta(b.x - a.x, b.y - a.y);
    const double span = b.t - a.t;
    const double bound = std::clamp((max_time - a.t) / span, 0.0, 1.0);
    const double lower = std::clamp((min_time - a.t) / span, 0.0, bound);
    const double u = delta.squaredNorm() > kEps ?
      std::clamp((position - origin).dot(delta) / delta.squaredNorm(), lower, bound) : lower;
    const double d2 = (position - origin - u * delta).squaredNorm();
    if (d2 < best_d2) {
      best_d2 = d2;
      best_t = a.t + u * span;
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

namespace
{
ControlOutput trackPolyline(
  const Trajectory & traj, const Pose2D & pose, double & progress,
  const ControlParams & params, TrackingState * state)
{
  ControlOutput out;
  const Eigen::Vector2d robot(pose.x, pose.y);
  const std::size_t last = traj.points.size() - 2;
  std::size_t segment = state ? std::min(state->segment, last) : segmentIndexAt(traj, progress);
  while (segment < last) {
    const auto & waypoint = traj.points[segment + 1];
    if ((robot - Eigen::Vector2d(waypoint.x, waypoint.y)).norm() > std::min(0.10, params.finish_dist)) {
      break;
    }
    ++segment;
    if (state) {
      state->segment = segment;
      state->aligning = true;
    }
  }
  const auto & a = traj.points[segment];
  const auto & b = traj.points[segment + 1];
  const Eigen::Vector2d start(a.x, a.y), end(b.x, b.y);
  const Eigen::Vector2d delta = end - start;
  const double length = delta.norm();
  if (length < kEps) {
    return out;
  }
  const Eigen::Vector2d direction = delta / length;
  const double projected = std::clamp((robot - start).dot(direction), 0.0, length);
  out.position_error = (robot - (start + projected * direction)).norm();
  if (out.position_error > params.line_max_error_m) {
    out.mode = ControlMode::OffPath;
    return out;
  }
  const double goal_distance = (end - robot).norm();
  // Small shifts while turning must not restart the position approach.
  const double goal_gate = params.finish_dist + (state && state->aligning_goal ? 0.12 : 0.0);
  const bool at_goal = segment == last && goal_distance <= goal_gate;
  if (state) state->aligning_goal = at_goal;
  if (at_goal) {
    if (state) state->aligning = false;
    progress = b.t;
    const double error = std::isfinite(traj.goal_yaw) ? normalizeAngle(traj.goal_yaw - pose.yaw) : 0.0;
    if (std::abs(error) > params.goal_yaw_tolerance) {
      out.mode = ControlMode::Rotate;
      out.frozen = true;
      out.heading_error = error;
      out.cmd.wz = std::clamp(params.kp_yaw * error, -params.max_vyaw, params.max_vyaw);
    } else {
      out.mode = ControlMode::Finished;
    }
    return out;
  }

  // Progress follows the measured projection, not wall time. Aim from the
  // robot toward a point on the line, so the heading itself corrects lateral error.
  progress = a.t + projected / length * (b.t - a.t);
  const double look = std::min(length, projected + std::max(0.20, params.line_lookahead_m));
  const Eigen::Vector2d target = start + look * direction;
  out.has_lookahead = true;
  out.lookahead = {target.x(), target.y(), a.z + look / length * (b.z - a.z)};
  const auto offset = target - robot;
  out.heading_error = normalizeAngle(std::atan2(offset.y(), offset.x()) - pose.yaw);
  const double enter = std::max(0.0, params.heading_error_threshold);
  const double resume = std::clamp(params.heading_resume_threshold, 0.0, enter);
  const bool aligning = std::abs(out.heading_error) > (state && state->aligning ? resume : enter);
  if (state) state->aligning = aligning;
  if (aligning) {
    out.mode = ControlMode::Rotate;
    out.frozen = true;
    out.cmd.wz = std::clamp(params.kp_yaw * out.heading_error, -params.max_vyaw, params.max_vyaw);
    return out;
  }
  out.mode = ControlMode::Track;
  const double cruise = traj.cruise_speed > 0.0 ? std::min(traj.cruise_speed, params.max_vx) : params.max_vx;
  const double speed = std::min(cruise, 0.8 * goal_distance) *
    std::max(0.0, std::cos(out.heading_error));
  out.cmd.vx = speed;
  // Pure pursuit curvature; no sideways velocity fighting the yaw correction.
  out.cmd.wz = std::clamp(2.0 * speed * std::sin(out.heading_error) /
    std::max(0.20, offset.norm()), -params.max_vyaw, params.max_vyaw);
  return out;
}
}  // namespace

ControlOutput computeControl(
  const Trajectory & traj, const Pose2D & pose, double & exec_time, double dt,
  const ControlParams & params, bool at_goal_by_planner, TrackingState * state)
{
  ControlOutput out;
  if (!traj.valid()) {
    out.mode = ControlMode::Idle;
    return out;
  }
  if (params.direct_line_tracking) {
    return trackPolyline(traj, pose, exec_time, params, state);
  }

  const double duration = traj.duration();
  exec_time = std::clamp(exec_time, 0.0, duration);

  const Eigen::Vector2d robot(pose.x, pose.y);
  double observed = exec_time;
  if (params.scan_forward_tracking) {
    observed = closestTime(traj, pose, exec_time + 1.5, std::max(0.0, exec_time - 1.0));
    const Eigen::Vector2d nearest = positionAt(traj, observed).head<2>();
    out.position_error = (nearest - robot).norm();
    if (out.position_error > params.line_max_error_m) {
      out.mode = ControlMode::OffPath;
      return out;
    }
  }
  const Eigen::Vector3d pos_des = positionAt(traj, exec_time);
  const double yaw_des = desiredYaw(
    traj, exec_time, pos_des, params.time_forward, pose.yaw);
  const double yaw_err = normalizeAngle(yaw_des - pose.yaw);
  out.heading_error = yaw_err;

  const Eigen::Vector2d pos_err(
    pos_des.x() - pose.x, pos_des.y() - pose.y);
  if (!params.scan_forward_tracking) out.position_error = pos_err.norm();

  // Handle the terminal yaw before path-tangent alignment. Otherwise these
  // two heading targets can fight each other at the final waypoint.
  // --- finished? ---------------------------------------------------------
  const bool reached_end = exec_time >= duration - kEps;
  if (reached_end && !traj.final_segment && !at_goal_by_planner) {
    if (state) {
      state->aligning = false;
    }
    out.mode = ControlMode::WaitingForSegment;
    return out;
  }
  const double goal_gate = params.finish_dist + (state && state->aligning_goal ? 0.12 : 0.0);
  const auto final_point = positionAt(traj, duration);
  const Eigen::Vector2d final_error = final_point.head<2>() - robot;
  const bool at_goal = at_goal_by_planner ||
    (traj.final_segment && (reached_end || (state && state->aligning_goal)) && final_error.norm() < goal_gate);
  if (state) state->aligning_goal = at_goal;
  if (at_goal) {
    if (state) {
      state->aligning = false;
    }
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

  // Hysteresis avoids flipping between braking to turn and accelerating to walk.
  // Past the nominal end, steer to the actual goal position rather than its tangent.
  const auto ahead = [&](double time) {
    return positionAt(traj, std::min(duration, time + std::max(0.0, params.time_forward)));
  };
  const auto yawToPoint = [&](const Eigen::Vector3d & point, double fallback) {
    const Eigen::Vector2d offset = point.head<2>() - robot;
    return offset.squaredNorm() > 1e-4 ?
      normalizeAngle(std::atan2(offset.y(), offset.x()) - pose.yaw) : fallback;
  };
  const double drive_yaw_err = params.scan_forward_tracking ? yawToPoint(ahead(exec_time), yaw_err) :
    reached_end ? normalizeAngle(std::atan2(pos_err.y(), pos_err.x()) - pose.yaw) : yaw_err;
  const double enter = std::max(0.0, params.heading_error_threshold);
  const double resume = std::clamp(params.heading_resume_threshold, 0.0, enter);
  const double threshold = state && state->aligning ? resume : enter;
  const bool aligning = std::abs(drive_yaw_err) > threshold;
  if (state) {
    state->aligning = aligning;
  }
  if (aligning) {
    out.has_lookahead = true;
    out.lookahead = positionAt(traj, std::min(duration, exec_time + std::max(0.0, params.time_forward)));
    out.mode = ControlMode::Rotate;
    out.frozen = true;
    out.heading_error = drive_yaw_err;
    out.cmd.wz = std::clamp(params.kp_yaw * drive_yaw_err, -params.max_vyaw, params.max_vyaw);
    return out;
  }

  // --- normal tracking ---------------------------------------------------
  out.mode = ControlMode::Track;
  const double step = std::isfinite(dt) && dt > 0.0 && dt <= 0.2 ? dt : 0.0;
  const double lead = std::max(exec_time, observed + 0.4);
  const double next = std::min(duration, exec_time + step);
  if (!params.scan_forward_tracking || next <= lead) {
    exec_time = next;
  } else {
    out.frozen = true;
  }
  out.has_lookahead = true;
  out.lookahead = positionAt(traj, std::min(duration, exec_time + std::max(0.0, params.time_forward)));

  const Eigen::Vector3d pos_now = positionAt(traj, exec_time);
  const Eigen::Vector3d vel_des = exec_time < duration ?
    velocityAt(traj, exec_time) : Eigen::Vector3d::Zero();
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
  if (params.scan_forward_tracking) {
    const double error = yawToPoint(out.lookahead, drive_yaw_err);
    const Eigen::Vector2d offset = out.lookahead.head<2>() - robot;
    out.heading_error = error;
    // Never keep translating if the new lookahead crossed the rotate threshold.
    if (std::abs(error) > enter) {
      out.mode = ControlMode::Rotate;
      out.frozen = true;
      if (state) state->aligning = true;
      out.cmd.wz = std::clamp(params.kp_yaw * error, -params.max_vyaw, params.max_vyaw);
    } else {
      out.cmd.vx = std::clamp(c * vel.x() + s * vel.y(), 0.0, params.max_vx) *
        std::max(0.0, std::cos(error));
      out.cmd.wz = std::clamp(2.0 * out.cmd.vx * std::sin(error) /
        std::max(0.25, offset.norm()), -params.max_vyaw, params.max_vyaw);
    }
    return out;
  }
  out.cmd.vx = std::clamp(c * vel.x() + s * vel.y(), -params.max_vx, params.max_vx);
  out.cmd.vy = std::clamp(-s * vel.x() + c * vel.y(), -params.max_vy, params.max_vy);
  const double yaw_des2 = exec_time >= duration ?
    (err.norm() >= params.finish_dist ? std::atan2(err.y(), err.x()) : pose.yaw) :
    desiredYaw(traj, exec_time, pos_now, params.time_forward, pose.yaw);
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
