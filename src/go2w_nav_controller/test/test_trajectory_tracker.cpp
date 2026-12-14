// Copyright 2026
// Unit tests for the pure trajectory tracking math.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "go2w_nav_controller/trajectory_tracker.hpp"

using namespace go2w_nav_controller;  // NOLINT

namespace
{

// Straight line from (0,0) to (len,0) at 0.5 m/s, sampled every 0.5 s.
Trajectory makeStraight(double len, double speed)
{
  Trajectory t;
  const double total = len / speed;
  const double step = 0.5;
  for (double time = 0.0; time <= total + 1e-9; time += step) {
    TrajectoryPoint p;
    p.x = std::min(len, speed * time);
    p.y = 0.0;
    p.t = time;
    t.points.push_back(p);
  }
  t.cruise_speed = speed;
  return t;
}

ControlParams defaultParams()
{
  ControlParams p;
  p.time_forward = 0.8;
  p.heading_error_threshold = 0.8;
  p.kp_pos = 0.8;
  p.kp_yaw = 1.5;
  p.max_vx = 0.35;
  p.max_vy = 0.10;
  p.max_vyaw = 0.6;
  p.finish_dist = 0.15;
  return p;
}

}  // namespace

// ---------------------------------------------------------------- validation
TEST(Trajectory, ValidRequiresTwoPointsAndIncreasingTime)
{
  Trajectory t;
  EXPECT_FALSE(t.valid());
  t.points.push_back({0, 0, 0, 0.0});
  EXPECT_FALSE(t.valid());
  t.points.push_back({1, 0, 0, 0.0});
  EXPECT_FALSE(t.valid());          // duplicate time
  t.points[1].t = 0.5;
  EXPECT_TRUE(t.valid());
  EXPECT_DOUBLE_EQ(t.duration(), 0.5);
}

// ------------------------------------------------------------- interpolation
TEST(Interpolation, PositionAtEndpointsAndMiddle)
{
  const auto traj = makeStraight(4.0, 0.5);   // 4 m over 8 s
  EXPECT_DOUBLE_EQ(positionAt(traj, 0.0).x(), 0.0);
  EXPECT_NEAR(positionAt(traj, 4.0).x(), 2.0, 1e-9);
  EXPECT_NEAR(positionAt(traj, traj.duration()).x(), 4.0, 1e-9);
  // Clamped outside the range.
  EXPECT_DOUBLE_EQ(positionAt(traj, -5.0).x(), 0.0);
  EXPECT_NEAR(positionAt(traj, 999.0).x(), 4.0, 1e-9);
}

TEST(Interpolation, VelocityIsConstantOnStraightLine)
{
  const auto traj = makeStraight(4.0, 0.5);
  const auto v = velocityAt(traj, 2.0);
  EXPECT_NEAR(v.x(), 0.5, 1e-9);
  EXPECT_NEAR(v.y(), 0.0, 1e-9);
}

// -------------------------------------------------- replanning time alignment
TEST(Replanning, ClosestTimeFindsProjectionNotZero)
{
  const auto traj = makeStraight(10.0, 0.5);   // 0..20 s
  Pose2D pose;
  pose.x = 4.0;                                // 4 m along => t = 8 s
  pose.y = 0.0;
  const double t = closestTime(traj, pose);
  EXPECT_NEAR(t, 8.0, 0.51);                   // sampled every 0.5 s
  EXPECT_GT(t, 1.0);                           // crucially NOT reset to 0
}

TEST(Replanning, ClosestTimeHandlesLateralOffset)
{
  const auto traj = makeStraight(10.0, 0.5);
  Pose2D pose;
  pose.x = 6.0;
  pose.y = 1.5;                                // 1.5 m to the side
  EXPECT_NEAR(closestTime(traj, pose), 12.0, 0.51);
}

// ------------------------------------------------------------------- heading
TEST(Heading, LookAheadUsesTimeNotDistance)
{
  const auto traj = makeStraight(20.0, 0.5);
  const auto pos = positionAt(traj, 2.0);
  // 0.8 s ahead of a 0.5 m/s straight line is still +x.
  EXPECT_NEAR(desiredYaw(traj, 2.0, pos, 0.8, 99.0), 0.0, 1e-6);
}

TEST(Heading, FallsBackToCurrentYawWhenDegenerate)
{
  Trajectory traj;
  traj.points = {{0, 0, 0, 0.0}, {0, 0, 0, 1.0}};   // zero motion
  const Eigen::Vector3d pos(0, 0, 0);
  EXPECT_NEAR(desiredYaw(traj, 0.0, pos, 0.8, 1.23), 1.23, 1e-9);
}

// ------------------------------------------------------------------ control
TEST(Control, RotatesInPlaceWhenHeadingErrorLarge)
{
  auto traj = makeStraight(5.0, 0.5);
  Pose2D pose;
  pose.x = 0.0;
  pose.y = 0.0;
  pose.yaw = M_PI / 2;            // facing +y while path goes +x (90 deg off)
  double exec_time = 0.0;
  const auto out = computeControl(traj, pose, exec_time, 0.05, defaultParams(), false);

  EXPECT_EQ(out.mode, ControlMode::Rotate);
  EXPECT_TRUE(out.frozen);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.vy, 0.0);
  EXPECT_LT(out.cmd.wz, 0.0);      // turn right (negative yaw)
  EXPECT_DOUBLE_EQ(exec_time, 0.0);  // time must NOT advance while rotating
}

TEST(Control, AlignmentHasHysteresisAcrossTicks)
{
  auto traj = makeStraight(5.0, 0.5);
  Pose2D pose{0.0, 0.0, 0.85};
  double t = 0.0;
  TrackingState state;
  auto tick = [&]() {return computeControl(traj, pose, t, 0.05, defaultParams(), false, &state);};
  EXPECT_EQ(tick().mode, ControlMode::Rotate);
  pose.yaw = 0.65;
  EXPECT_EQ(tick().mode, ControlMode::Rotate);
  EXPECT_DOUBLE_EQ(t, 0.0);
  pose.yaw = 0.4;
  EXPECT_EQ(tick().mode, ControlMode::Track);
  EXPECT_GT(t, 0.0);
  pose.yaw = 0.65;
  EXPECT_EQ(tick().mode, ControlMode::Track);
}

TEST(Replanning, ProjectionInterpolatesAndCanLimitTheJoinWindow)
{
  Trajectory traj;
  traj.points = {{0, 0, 0, 0.0}, {1, 0, 0, 1.0}, {1, 1, 0, 2.0}, {0, 0.1, 0, 3.0}};
  EXPECT_NEAR(closestTime(traj, {0.37, 0, 0}), 0.37, 1e-9);
  EXPECT_NEAR(closestTime(traj, {0, 0.1, 0}, 0.6), 0.0, 1e-9);
  EXPECT_NEAR(closestTime(traj, {0.9, 0, 0}, 0.6), 0.6, 1e-9);
}

TEST(Control, DoesNotAdvanceAfterLongTickGap)
{
  auto traj = makeStraight(5.0, 0.5);
  double t = 0.0;
  computeControl(traj, Pose2D{}, t, 1.0, defaultParams(), false);
  EXPECT_DOUBLE_EQ(t, 0.0);
}

TEST(Control, TracksStraightLine)
{
  auto traj = makeStraight(5.0, 0.5);
  Pose2D pose;
  pose.yaw = 0.0;                 // aligned with the path
  double exec_time = 0.0;
  const auto out = computeControl(traj, pose, exec_time, 0.1, defaultParams(), false);

  EXPECT_EQ(out.mode, ControlMode::Track);
  EXPECT_FALSE(out.frozen);
  EXPECT_GT(out.cmd.vx, 0.0);
  EXPECT_LE(out.cmd.vx, defaultParams().max_vx + 1e-9);
  EXPECT_NEAR(out.cmd.wz, 0.0, 1e-6);
  EXPECT_GT(exec_time, 0.0);      // advanced
}

TEST(Control, ReportsTheActualLookaheadOnTheActiveSegment)
{
  auto traj = makeStraight(5.0, 0.5);
  auto params = defaultParams();
  params.time_forward = 0.8;
  double t = 0.0;
  const auto track = computeControl(traj, Pose2D{}, t, 0.1, params, false);
  ASSERT_TRUE(track.has_lookahead);
  EXPECT_NEAR(track.lookahead.x(), 0.45, 1e-9);
  t = 0.0;
  const auto rotate = computeControl(traj, {0, 0, M_PI / 2}, t, 0.1, params, false);
  ASSERT_TRUE(rotate.has_lookahead);
  EXPECT_NEAR(rotate.lookahead.x(), 0.4, 1e-9);
  EXPECT_DOUBLE_EQ(t, 0.0);
}

TEST(Control, DirectLineTracksForwardWithoutAlternatingSideSteps)
{
  Trajectory traj;
  traj.points = {{0, 0, 0, 0.0}, {4, 0, 0, 12.0}};
  Pose2D pose{0.0, 0.25, 0.0};
  ControlParams params = defaultParams();
  params.direct_line_tracking = true;
  TrackingState state;
  double progress = 0.0;
  const auto first = computeControl(traj, pose, progress, 0.05, params, false, &state);
  EXPECT_LT(first.cmd.wz, 0.0);
  EXPECT_DOUBLE_EQ(first.cmd.vy, 0.0);
  EXPECT_DOUBLE_EQ(progress, 0.0);
  EXPECT_NEAR(first.lookahead.x(), 0.55, 1e-9);

  bool finished = false;
  for (int i = 0; i < 450; ++i) {
    const auto out = computeControl(traj, pose, progress, 0.05, params, false, &state);
    EXPECT_DOUBLE_EQ(out.cmd.vy, 0.0);
    if (out.mode == ControlMode::Finished) { finished = true; break; }
    pose.x += 0.05 * out.cmd.vx * std::cos(pose.yaw);
    pose.y += 0.05 * out.cmd.vx * std::sin(pose.yaw);
    pose.yaw += 0.05 * out.cmd.wz;
  }
  EXPECT_TRUE(finished);
  EXPECT_LT(std::abs(pose.y), 0.05);
}

TEST(Control, DirectPolylineDoesNotSkipARequiredTurn)
{
  Trajectory traj;
  traj.points = {{0, 0, 0, 0.0}, {2, 0, 0, 6.0}, {2, 3, 0, 15.0}};
  ControlParams params = defaultParams();
  params.direct_line_tracking = true;
  TrackingState state;
  double progress = 0.0;
  auto out = computeControl(traj, {1.8, 0, 0}, progress, 0.05, params, false, &state);
  ASSERT_TRUE(out.has_lookahead);
  EXPECT_DOUBLE_EQ(out.lookahead.x(), 2.0);
  EXPECT_DOUBLE_EQ(out.lookahead.y(), 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.vy, 0.0);
  EXPECT_EQ(state.segment, 0u);
  out = computeControl(traj, {2.0, 0.05, 0}, progress, 0.05, params, false, &state);
  EXPECT_EQ(state.segment, 1u);
  EXPECT_EQ(out.mode, ControlMode::Rotate);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_GT(out.lookahead.y(), 0.55);
}

TEST(Control, DirectTerminalYawDoesNotFightPositionAfterASmallDrift)
{
  Trajectory traj;
  traj.points = {{0, 0, 0, 0.0}, {4, 0, 0, 12.0}};
  traj.goal_yaw = -1.0;
  ControlParams params = defaultParams();
  params.direct_line_tracking = true;
  TrackingState state;
  double progress = 0.0;
  auto out = computeControl(traj, {3.89, 0, 0}, progress, 0.05, params, false, &state);
  EXPECT_EQ(out.mode, ControlMode::Rotate);
  EXPECT_TRUE(state.aligning_goal);
  out = computeControl(traj, {3.83, 0, 0}, progress, 0.05, params, false, &state);
  EXPECT_EQ(out.mode, ControlMode::Rotate);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_LT(out.cmd.wz, 0.0);
  out = computeControl(traj, {3.70, 0, 0}, progress, 0.05, params, false, &state);
  EXPECT_FALSE(state.aligning_goal);
  EXPECT_EQ(out.mode, ControlMode::Track);
}

TEST(Control, DirectLineStopsWhenOutsideTheTrackingCorridor)
{
  Trajectory traj;
  traj.points = {{0, 0, 0, 0.0}, {4, 0, 0, 12.0}};
  ControlParams params = defaultParams();
  params.direct_line_tracking = true;
  double progress = 0.0;
  const auto out = computeControl(traj, {0, 0.5, 0}, progress, 0.05, params, false);
  EXPECT_EQ(out.mode, ControlMode::OffPath);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 0.0);
}

TEST(Control, LateralErrorProducesCorrection)
{
  auto traj = makeStraight(10.0, 0.5);
  Pose2D pose;
  pose.x = 0.0;
  pose.y = 0.5;                   // 0.5 m to the left of the path
  pose.yaw = 0.0;
  double exec_time = 0.0;
  const auto out = computeControl(traj, pose, exec_time, 0.1, defaultParams(), false);

  EXPECT_EQ(out.mode, ControlMode::Track);
  // Path is at y=0, robot at y=+0.5, so it must move towards -y in body frame.
  EXPECT_LT(out.cmd.vy, 0.0);
  EXPECT_LE(std::abs(out.cmd.vy), defaultParams().max_vy + 1e-9);
}

TEST(Control, StopsAtEndOfTrajectory)
{
  auto traj = makeStraight(1.0, 0.5);   // 2 s long
  Pose2D pose;
  pose.x = 1.0;                          // already at the end
  pose.yaw = 0.0;
  double exec_time = traj.duration();
  const auto out = computeControl(traj, pose, exec_time, 0.1, defaultParams(), false);

  EXPECT_EQ(out.mode, ControlMode::Finished);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.vy, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 0.0);
}

TEST(Control, PlannerGoalFlagStopsEvenMidTrajectory)
{
  auto traj = makeStraight(10.0, 0.5);
  Pose2D pose;
  pose.yaw = 0.0;
  double exec_time = 2.0;
  const auto out = computeControl(traj, pose, exec_time, 0.1, defaultParams(), true);
  EXPECT_EQ(out.mode, ControlMode::Finished);
}

TEST(Control, IdleWithoutValidTrajectory)
{
  Trajectory empty;
  Pose2D pose;
  double exec_time = 0.0;
  const auto out = computeControl(empty, pose, exec_time, 0.1, defaultParams(), false);
  EXPECT_EQ(out.mode, ControlMode::Idle);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
}

TEST(Control, GoalYawAlignmentRotatesAtEnd)
{
  auto traj = makeStraight(1.0, 0.5);
  traj.goal_yaw = M_PI / 2;         // require facing +y at the goal
  Pose2D pose;
  pose.x = 1.0;
  pose.yaw = 0.0;
  double exec_time = traj.duration();
  const auto out = computeControl(traj, pose, exec_time, 0.1, defaultParams(), false);
  EXPECT_EQ(out.mode, ControlMode::Rotate);
  EXPECT_GT(out.cmd.wz, 0.0);
}

TEST(Control, ScanSteersTowardTheLookaheadWithoutSideSteps)
{
  auto traj = makeStraight(5.0, 0.5);
  auto params = defaultParams();
  params.scan_forward_tracking = true;
  double t = 0.0;
  const Pose2D stalled{0.0, 0.2, 0.0};
  auto out = computeControl(traj, stalled, t, 0.05, params, false);
  EXPECT_EQ(out.mode, ControlMode::Track);
  EXPECT_DOUBLE_EQ(out.cmd.vy, 0.0);
  EXPECT_LT(out.cmd.wz, 0.0);
  for (int i = 0; i < 30; ++i) {
    out = computeControl(traj, stalled, t, 0.05, params, false);
  }
  EXPECT_LE(t, 0.4);
  EXPECT_TRUE(out.frozen);
}

TEST(Control, ScanStopsWhenOutsideItsLocalCorridor)
{
  auto traj = makeStraight(5.0, 0.5);
  auto params = defaultParams();
  params.scan_forward_tracking = true;
  double t = 0.0;
  const auto out = computeControl(traj, {0.0, 0.5, 0.0}, t, 0.05, params, false);
  EXPECT_EQ(out.mode, ControlMode::OffPath);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 0.0);
}

TEST(Control, RollingSegmentEndsWithoutReportingArrival)
{
  auto traj = makeStraight(1.0, 0.5);
  traj.final_segment = false;
  double t = traj.duration();
  const auto out = computeControl(traj, {1.0, 0.0, 0.0}, t, 0.05, defaultParams(), false);
  EXPECT_EQ(out.mode, ControlMode::WaitingForSegment);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 0.0);
  EXPECT_FALSE(out.frozen);
}

TEST(Control, HonorsFinalYawEvenWhenOppositeToApproach)
{
  auto traj = makeStraight(1.0, 0.5);
  traj.goal_yaw = M_PI;
  double t = traj.duration();
  const auto out = computeControl(traj, {1.0, 0.0, M_PI}, t, 0.05, defaultParams(), false);
  EXPECT_EQ(out.mode, ControlMode::Finished);
}

TEST(Control, TerminalApproachDoesNotKeepFeedingForwardLastSegmentVelocity)
{
  auto traj = makeStraight(1.0, 0.5);
  double t = traj.duration();
  const auto params = defaultParams();
  const auto out = computeControl(traj, {0.8, 0.0, 0.0}, t, 0.05, params, false);
  EXPECT_EQ(out.mode, ControlMode::Track);
  EXPECT_NEAR(out.cmd.vx, 0.2 * params.kp_pos, 1e-9);
}

// ----------------------------------------------------------------- smoothing
TEST(Smoothing, ZeroCommandBypassesSmoothing)
{
  Twist target{}, prev{0.3, 0.1, 0.5};
  const auto out = smoothCommand(target, prev, 0.05, 0.6, 1.5, 0.35);
  EXPECT_DOUBLE_EQ(out.vx, 0.0);   // immediate stop
  EXPECT_DOUBLE_EQ(out.wz, 0.0);
}

TEST(Smoothing, StepIsRateLimited)
{
  Twist target{0.35, 0.0, 0.0}, prev{0.0, 0.0, 0.0};
  const auto first = smoothCommand(target, prev, 0.05, 0.6, 1.5, 0.35);
  EXPECT_GT(first.vx, 0.0);
  EXPECT_LT(first.vx, 0.10);       // far below the target in one 50 ms tick

  Twist cur = first;
  for (int i = 0; i < 200; ++i) {
    cur = smoothCommand(target, cur, 0.05, 0.6, 1.5, 0.35);
  }
  EXPECT_NEAR(cur.vx, 0.35, 1e-3);
}

TEST(Smoothing, NoOvershoot)
{
  Twist target{0.2, 0.0, 0.0}, cur{0.0, 0.0, 0.0};
  for (int i = 0; i < 300; ++i) {
    cur = smoothCommand(target, cur, 0.05, 0.6, 1.5, 0.35);
    EXPECT_LE(cur.vx, 0.2 + 1e-6);
  }
}

// -------------------------------------------------------- full drive-around
TEST(Integration, SimulatedRobotFollowsStraightLine)
{
  auto traj = makeStraight(6.0, 0.5);
  const auto params = defaultParams();

  Pose2D pose;
  pose.x = 0.0;
  pose.y = 0.05;          // small lateral offset
  pose.yaw = 0.0;
  double exec_time = 0.0;

  const double dt = 0.05;
  double max_lateral = 0.0;
  int steps = 0;

  for (; steps < 4000; ++steps) {
    const auto out = computeControl(traj, pose, exec_time, dt, params, false);
    if (out.mode == ControlMode::Finished) {
      break;
    }
    // Integrate the (unsmoothed) command; good enough for a convergence check.
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    pose.x += (c * out.cmd.vx - s * out.cmd.vy) * dt;
    pose.y += (s * out.cmd.vx + c * out.cmd.vy) * dt;
    pose.yaw = normalizeAngle(pose.yaw + out.cmd.wz * dt);
    max_lateral = std::max(max_lateral, std::abs(pose.y));
  }

  EXPECT_LT(steps, 4000) << 'robot never reached the goal';
  EXPECT_NEAR(pose.x, 6.0, 0.35) << 'did not reach the end';
  EXPECT_LT(max_lateral, 0.5) << 'drifted too far from the path';
}
