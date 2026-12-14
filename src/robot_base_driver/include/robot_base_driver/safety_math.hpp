#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <chrono>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace robot_base_driver {
inline bool finite_twist(const geometry_msgs::msg::Twist & t) {
  return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.linear.z) &&
         std::isfinite(t.angular.x) && std::isfinite(t.angular.y) && std::isfinite(t.angular.z);
}
inline geometry_msgs::msg::Twist limit_twist(const geometry_msgs::msg::Twist & t, double max_linear, double max_angular) {
  geometry_msgs::msg::Twist out;
  if (!finite_twist(t)) return out;
  out.linear.x = std::clamp(t.linear.x, -max_linear, max_linear);
  out.angular.z = std::clamp(t.angular.z, -max_angular, max_angular);
  return out;
}
inline bool command_fresh(const std::chrono::steady_clock::time_point & now,
  const std::chrono::steady_clock::time_point & last, double timeout) {
  return std::chrono::duration<double>(now - last).count() <= timeout;
}

inline bool ScanHasObstacleInSector(
  const sensor_msgs::msg::LaserScan & scan, double direction, double half_angle,
  double stop_distance)
{
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max ||
      range > stop_distance)
    {
      continue;
    }
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double angle_difference = std::remainder(angle - direction, 2.0 * M_PI);
    if (std::abs(angle_difference) <= half_angle) {
      return true;
    }
  }
  return false;
}

inline bool CommandBlockedByObstacle(
  const sensor_msgs::msg::LaserScan & scan, const geometry_msgs::msg::Twist & command,
  double stop_distance)
{
  constexpr double kMovingThreshold = 1e-3;
  constexpr double kTravelHalfAngle = 0.65;
  if (command.linear.x > kMovingThreshold) {
    return ScanHasObstacleInSector(scan, 0.0, kTravelHalfAngle, stop_distance);
  }
  if (command.linear.x < -kMovingThreshold) {
    return ScanHasObstacleInSector(scan, M_PI, kTravelHalfAngle, stop_distance);
  }
  if (std::abs(command.angular.z) > kMovingThreshold) {
    return ScanHasObstacleInSector(scan, 0.0, M_PI, stop_distance);
  }
  return false;
}

inline bool CostmapBlocksCommand(
  const nav_msgs::msg::OccupancyGrid & costmap,
  const nav_msgs::msg::Odometry & odometry,
  const geometry_msgs::msg::Twist & command,
  double stop_distance)
{
  constexpr double kOccupancyThreshold = 100.0;
  constexpr double kRobotHalfLength = 0.30;
  constexpr double kCorridorHalfWidth = 0.22;
  constexpr double kMovingThreshold = 1e-3;

  if (costmap.header.frame_id != odometry.header.frame_id) {
    return false;
  }
  const bool moving_forward = command.linear.x > kMovingThreshold;
  const bool moving_backward = command.linear.x < -kMovingThreshold;
  const bool rotating = !moving_forward && !moving_backward &&
    std::abs(command.angular.z) > kMovingThreshold;
  if ((!moving_forward && !moving_backward && !rotating) || costmap.info.resolution <= 0.0) {
    return false;
  }

  const auto & robot_pose = odometry.pose.pose;
  const double robot_yaw = std::atan2(
    2.0 * (robot_pose.orientation.w * robot_pose.orientation.z +
    robot_pose.orientation.x * robot_pose.orientation.y),
    1.0 - 2.0 * (robot_pose.orientation.y * robot_pose.orientation.y +
    robot_pose.orientation.z * robot_pose.orientation.z));
  const auto & map_origin = costmap.info.origin;
  const double map_yaw = std::atan2(
    2.0 * (map_origin.orientation.w * map_origin.orientation.z +
    map_origin.orientation.x * map_origin.orientation.y),
    1.0 - 2.0 * (map_origin.orientation.y * map_origin.orientation.y +
    map_origin.orientation.z * map_origin.orientation.z));
  const double robot_cosine = std::cos(robot_yaw);
  const double robot_sine = std::sin(robot_yaw);
  const double map_cosine = std::cos(map_yaw);
  const double map_sine = std::sin(map_yaw);
  const double max_distance = kRobotHalfLength + stop_distance;

  for (unsigned int row = 0; row < costmap.info.height; ++row) {
    for (unsigned int column = 0; column < costmap.info.width; ++column) {
      const auto index = static_cast<std::size_t>(row) * costmap.info.width + column;
      if (index >= costmap.data.size() || costmap.data[index] < kOccupancyThreshold) {
        continue;
      }
      const double local_x = (static_cast<double>(column) + 0.5) * costmap.info.resolution;
      const double local_y = (static_cast<double>(row) + 0.5) * costmap.info.resolution;
      const double world_x = map_origin.position.x + map_cosine * local_x - map_sine * local_y;
      const double world_y = map_origin.position.y + map_sine * local_x + map_cosine * local_y;
      const double offset_x = world_x - robot_pose.position.x;
      const double offset_y = world_y - robot_pose.position.y;
      const double robot_x = robot_cosine * offset_x + robot_sine * offset_y;
      const double robot_y = -robot_sine * offset_x + robot_cosine * offset_y;

      if (rotating && std::abs(robot_x) <= max_distance &&
        std::abs(robot_y) <= max_distance)
      {
        return true;
      }
      if (moving_forward && robot_x >= kRobotHalfLength && robot_x <= max_distance &&
        std::abs(robot_y) <= kCorridorHalfWidth)
      {
        return true;
      }
      if (moving_backward && robot_x <= -kRobotHalfLength && robot_x >= -max_distance &&
        std::abs(robot_y) <= kCorridorHalfWidth)
      {
        return true;
      }
    }
  }
  return false;
}

inline void integrate_unicycle(double & x, double & y, double & yaw, double linear, double angular, double dt) {
  const double midpoint = yaw + angular * dt * 0.5;
  x += linear * std::cos(midpoint) * dt;
  y += linear * std::sin(midpoint) * dt;
  yaw = std::remainder(yaw + angular * dt, 2.0 * M_PI);
}
}
