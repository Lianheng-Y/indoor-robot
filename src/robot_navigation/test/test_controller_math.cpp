#include <gtest/gtest.h>
#include <cmath>
#include "robot_navigation/controller_math.hpp"

using robot_navigation::normalize_angle;
using robot_navigation::limit_rate;
using robot_navigation::within_goal;
using robot_navigation::yaw_from_quaternion;
using robot_navigation::compute_point_command;
using robot_navigation::OdometryFilter;

namespace {
geometry_msgs::msg::Quaternion quat_yaw(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}
}

TEST(ControllerMath, NormalizesAngles) {
  const double positive = normalize_angle(3.0 * M_PI);
  const double negative = normalize_angle(-3.0 * M_PI);
  EXPECT_NEAR(std::abs(positive), M_PI, 1e-9);
  EXPECT_NEAR(std::abs(negative), M_PI, 1e-9);
  EXPECT_LE(positive, M_PI);
  EXPECT_GE(positive, -M_PI);
  EXPECT_LE(negative, M_PI);
  EXPECT_GE(negative, -M_PI);
  EXPECT_NEAR(normalize_angle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(normalize_angle(2.0 * M_PI), 0.0, 1e-12);
}

TEST(ControllerMath, AppliesAccelerationAndDecelerationLimits) {
  EXPECT_DOUBLE_EQ(limit_rate(1.0, 0.0, 2.0, 3.0, 0.25), 0.5);
  EXPECT_DOUBLE_EQ(limit_rate(0.0, 1.0, 2.0, 3.0, 0.25), 0.25);
  EXPECT_DOUBLE_EQ(limit_rate(0.5, 0.4, 2.0, 3.0, 0.1), 0.5);
  EXPECT_DOUBLE_EQ(limit_rate(-1.0, 0.0, 2.0, 3.0, 0.25), -0.5);
}

TEST(ControllerMath, RequiresPositionAndHeadingForArrival) {
  EXPECT_FALSE(within_goal(0.05, 0.2, 0.08, 0.05));
  EXPECT_TRUE(within_goal(0.05, 2.0 * M_PI + 0.02, 0.08, 0.05));
  EXPECT_FALSE(within_goal(0.1, 0.0, 0.08, 0.05));
  EXPECT_TRUE(within_goal(0.08, 0.05, 0.08, 0.05));
}

TEST(ControllerMath, YawFromQuaternion) {
  EXPECT_NEAR(yaw_from_quaternion(quat_yaw(0.0)), 0.0, 1e-9);
  EXPECT_NEAR(yaw_from_quaternion(quat_yaw(M_PI / 2)), M_PI / 2, 1e-9);
  EXPECT_NEAR(yaw_from_quaternion(quat_yaw(M_PI)), M_PI, 1e-9);
  EXPECT_NEAR(yaw_from_quaternion(quat_yaw(-M_PI / 2)), -M_PI / 2, 1e-9);

  geometry_msgs::msg::Quaternion scaled = quat_yaw(M_PI / 2);
  scaled.w *= 2.0;
  scaled.z *= 2.0;
  EXPECT_NEAR(yaw_from_quaternion(scaled), M_PI / 2, 1e-9);

  geometry_msgs::msg::Quaternion zero;
  EXPECT_DOUBLE_EQ(yaw_from_quaternion(zero), 0.0);
}

TEST(ControllerMath, DrivesTowardGoalAhead) {
  const auto cmd = compute_point_command(
    1.0, 1.0, 0.0, 0.0, 0.0, 0.08, 0.05, 0.8, 2.0, 0.45, 1.2, false);
  EXPECT_NEAR(cmd.linear_x, 0.45, 1e-9);
  EXPECT_NEAR(cmd.angular_z, 0.0, 1e-9);
  EXPECT_FALSE(cmd.reached);
}

TEST(ControllerMath, LimitsLinearSpeedByGainAndDistance) {
  const auto cmd = compute_point_command(
    0.2, 0.2, 0.0, 0.0, 0.0, 0.08, 0.05, 0.8, 2.0, 0.45, 1.2, false);
  EXPECT_NEAR(cmd.linear_x, 0.8 * 0.2, 1e-9);
  EXPECT_NEAR(cmd.angular_z, 0.0, 1e-9);
}

TEST(ControllerMath, ReversesWhenGoalBehindAndAllowed) {
  const auto cmd = compute_point_command(
    1.0, -1.0, 0.0, 0.0, 0.0, 0.08, 0.05, 0.8, 2.0, 0.45, 1.2, true);
  EXPECT_NEAR(cmd.linear_x, -0.45, 1e-9);
  EXPECT_NEAR(cmd.angular_z, 0.0, 1e-9);
  EXPECT_FALSE(cmd.reached);
}

TEST(ControllerMath, TurnsInPlaceWhenReverseDisabled) {
  const auto cmd = compute_point_command(
    1.0, -1.0, 0.0, 0.0, 0.0, 0.08, 0.05, 0.8, 2.0, 0.45, 1.2, false);
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_NEAR(cmd.angular_z, 1.2, 1e-9);
}

TEST(ControllerMath, ZeroesLinearWhenPerpendicular) {
  const auto cmd = compute_point_command(
    1.0, 0.0, 1.0, 0.0, 0.0, 0.08, 0.05, 0.8, 2.0, 0.45, 1.2, false);
  EXPECT_NEAR(cmd.linear_x, 0.0, 1e-12);
  EXPECT_NEAR(cmd.angular_z, 1.2, 1e-9);
}

TEST(ControllerMath, AlignsInPlaceInsidePositionTolerance) {
  const auto cmd = compute_point_command(
    0.01, 0.01, 0.0, 0.0, 0.2, 0.08, 0.05, 0.8, 2.0, 0.45, 1.2, false);
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_NEAR(cmd.angular_z, 0.4, 1e-9);
  EXPECT_FALSE(cmd.reached);
}

TEST(ControllerMath, ReportsReachedWhenPositionAndYawOk) {
  const auto cmd = compute_point_command(
    0.01, 0.01, 0.0, 0.0, 0.02, 0.08, 0.05, 0.8, 2.0, 0.45, 1.2, false);
  EXPECT_TRUE(cmd.reached);
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
}

TEST(OdometryFilter, AcceptsFirstSampleAsIs) {
  OdometryFilter f;
  f.update(1.0, 2.0, 0.5, 0.35, 1.0);
  EXPECT_TRUE(f.received());
  EXPECT_TRUE(f.accepted());
  EXPECT_DOUBLE_EQ(f.x(), 1.0);
  EXPECT_DOUBLE_EQ(f.y(), 2.0);
  EXPECT_DOUBLE_EQ(f.yaw(), 0.5);
}

TEST(OdometryFilter, RejectsPositionJumpAndKeepsLastEstimate) {
  OdometryFilter f;
  f.update(0.0, 0.0, 0.0, 0.35, 1.0);
  f.update(5.0, 0.0, 1.0, 0.35, 1.0);
  EXPECT_FALSE(f.accepted());
  EXPECT_DOUBLE_EQ(f.x(), 0.0);
  EXPECT_DOUBLE_EQ(f.y(), 0.0);
  EXPECT_DOUBLE_EQ(f.yaw(), 0.0);
}

TEST(OdometryFilter, AcceptsAgainAfterRejectedJump) {
  OdometryFilter f;
  f.update(0.0, 0.0, 0.0, 0.35, 1.0);
  f.update(5.0, 0.0, 1.0, 0.35, 1.0);
  f.update(0.5, 0.0, 0.1, 0.35, 1.0);
  EXPECT_TRUE(f.accepted());
  EXPECT_NEAR(f.x(), 0.35 * 0.5, 1e-12);
}

TEST(OdometryFilter, SmoothsPositionWithAlpha) {
  OdometryFilter f;
  f.update(0.0, 0.0, 0.0, 0.5, 10.0);
  f.update(2.0, 4.0, 0.0, 0.5, 10.0);
  EXPECT_DOUBLE_EQ(f.x(), 1.0);
  EXPECT_DOUBLE_EQ(f.y(), 2.0);
}

TEST(OdometryFilter, FiltersYawAcrossWrapAround) {
  OdometryFilter f;
  f.update(0.0, 0.0, 3.0, 0.5, 10.0);
  f.update(0.0, 0.0, -3.0, 0.5, 10.0);
  EXPECT_NEAR(f.yaw(), 3.0 + 0.5 * std::remainder(-6.0, 2.0 * M_PI), 1e-9);
}
