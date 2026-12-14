#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <limits>
#include "robot_base_driver/safety_math.hpp"
using namespace std::chrono_literals;

TEST(Safety, LimitsLinearAndAngularSpeed) {
  geometry_msgs::msg::Twist input; input.linear.x = 2.0; input.angular.z = -4.0;
  const auto output = robot_base_driver::limit_twist(input, 0.6, 1.5);
  EXPECT_DOUBLE_EQ(output.linear.x, 0.6); EXPECT_DOUBLE_EQ(output.angular.z, -1.5);
}

TEST(Safety, RejectsNonFiniteVelocity) {
  geometry_msgs::msg::Twist input; input.linear.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(robot_base_driver::finite_twist(input));
  EXPECT_DOUBLE_EQ(robot_base_driver::limit_twist(input, 0.6, 1.5).linear.x, 0.0);
}

TEST(Safety, KeepsFiniteComponentsWhenOneIsNonFinite) {
  geometry_msgs::msg::Twist input; input.linear.x = 0.3; input.angular.z = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(robot_base_driver::finite_twist(input));
  EXPECT_DOUBLE_EQ(robot_base_driver::limit_twist(input, 0.6, 1.5).linear.x, 0.0);
}

TEST(Safety, StopsAfterHalfSecondTimeout) {
  const auto last = std::chrono::steady_clock::now();
  EXPECT_TRUE(robot_base_driver::command_fresh(last + 499ms, last, 0.5));
  EXPECT_FALSE(robot_base_driver::command_fresh(last + 501ms, last, 0.5));
  EXPECT_TRUE(robot_base_driver::command_fresh(last + 500ms, last, 0.5));
}

TEST(Safety, IntegratesStraightAndRotationMotion) {
  double x = 0.0, y = 0.0, yaw = 0.0;
  robot_base_driver::integrate_unicycle(x, y, yaw, 1.0, 0.0, 1.0);
  EXPECT_NEAR(x, 1.0, 1e-9); EXPECT_NEAR(y, 0.0, 1e-9);
  robot_base_driver::integrate_unicycle(x, y, yaw, 0.0, 1.0, 1.0);
  EXPECT_NEAR(yaw, 1.0, 1e-9);
}

TEST(Safety, IntegratesMidpointArc) {
  double x = 0.0, y = 0.0, yaw = 0.0;
  robot_base_driver::integrate_unicycle(x, y, yaw, 1.0, M_PI / 2, 1.0);
  EXPECT_NEAR(x, std::cos(M_PI / 4), 1e-9);
  EXPECT_NEAR(y, std::sin(M_PI / 4), 1e-9);
  EXPECT_NEAR(yaw, M_PI / 2, 1e-9);
}

TEST(Safety, WrapsYawIntoFullTurns) {
  double x = 0.0, y = 0.0, yaw = 0.0;
  robot_base_driver::integrate_unicycle(x, y, yaw, 0.0, 2.0 * M_PI, 1.0);
  EXPECT_NEAR(yaw, 0.0, 1e-9);
}

TEST(Safety, BlocksForwardObstacleAndAllowsReverse) {
  sensor_msgs::msg::LaserScan scan;
  scan.range_min = 0.12F;
  scan.range_max = 12.0F;
  scan.angle_min = 0.0F;
  scan.ranges = {0.25F};
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.4;
  EXPECT_TRUE(robot_base_driver::CommandBlockedByObstacle(scan, command, 0.32));
  command.linear.x = -0.4;
  EXPECT_FALSE(robot_base_driver::CommandBlockedByObstacle(scan, command, 0.32));
}

TEST(Safety, BlocksRearObstacleAndNearbyRotation) {
  sensor_msgs::msg::LaserScan scan;
  scan.range_min = 0.12F;
  scan.range_max = 12.0F;
  scan.angle_min = static_cast<float>(M_PI);
  scan.ranges = {0.25F};
  geometry_msgs::msg::Twist command;
  command.linear.x = -0.4;
  EXPECT_TRUE(robot_base_driver::CommandBlockedByObstacle(scan, command, 0.32));
  command.linear.x = 0.0;
  command.angular.z = 0.5;
  EXPECT_TRUE(robot_base_driver::CommandBlockedByObstacle(scan, command, 0.32));
}

TEST(Safety, IgnoresInvalidAndDistantScanReturns) {
  sensor_msgs::msg::LaserScan scan;
  scan.range_min = 0.12F;
  scan.range_max = 12.0F;
  scan.angle_min = -0.1F;
  scan.angle_increment = 0.05F;
  scan.ranges = {std::numeric_limits<float>::infinity(),
    std::numeric_limits<float>::quiet_NaN(), 0.05F, 13.0F, 1.0F};
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.4;
  EXPECT_FALSE(robot_base_driver::CommandBlockedByObstacle(scan, command, 0.32));
}

TEST(Safety, BlocksKnownCostmapObstacleAheadAndBehind) {
  nav_msgs::msg::OccupancyGrid costmap;
  costmap.info.resolution = 0.05F;
  costmap.info.width = 40;
  costmap.info.height = 40;
  costmap.info.origin.position.x = -1.0;
  costmap.info.origin.position.y = -1.0;
  costmap.info.origin.orientation.w = 1.0;
  costmap.info.map_load_time.sec = 0;
  costmap.data.assign(costmap.info.width * costmap.info.height, 0);
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist command;

  costmap.data[19 * costmap.info.width + 30] = 99;
  command.linear.x = 0.4;
  EXPECT_FALSE(robot_base_driver::CostmapBlocksCommand(costmap, odometry, command, 0.32));

  costmap.data[19 * costmap.info.width + 30] = 100;
  command.linear.x = 0.4;
  EXPECT_TRUE(robot_base_driver::CostmapBlocksCommand(costmap, odometry, command, 0.32));

  costmap.data[19 * costmap.info.width + 30] = 0;
  costmap.data[19 * costmap.info.width + 9] = 100;
  command.linear.x = -0.4;
  EXPECT_TRUE(robot_base_driver::CostmapBlocksCommand(costmap, odometry, command, 0.32));
}

TEST(Safety, IgnoresCostmapObstaclesOutsideTravelCorridor) {
  nav_msgs::msg::OccupancyGrid costmap;
  costmap.info.resolution = 0.05F;
  costmap.info.width = 40;
  costmap.info.height = 40;
  costmap.info.origin.position.x = -1.0;
  costmap.info.origin.position.y = -1.0;
  costmap.info.origin.orientation.w = 1.0;
  costmap.data.assign(costmap.info.width * costmap.info.height, 0);
  costmap.data[30 * costmap.info.width + 30] = 100;
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.4;
  EXPECT_FALSE(robot_base_driver::CostmapBlocksCommand(costmap, odometry, command, 0.32));
}

TEST(Safety, IgnoresCostmapObstacleOutsideRobotWidth) {
  nav_msgs::msg::OccupancyGrid costmap;
  costmap.info.resolution = 0.05F;
  costmap.info.width = 40;
  costmap.info.height = 40;
  costmap.info.origin.position.x = -1.0;
  costmap.info.origin.position.y = -1.0;
  costmap.info.origin.orientation.w = 1.0;
  costmap.data.assign(costmap.info.width * costmap.info.height, 0);
  costmap.data[25 * costmap.info.width + 30] = 100;
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.4;

  EXPECT_FALSE(robot_base_driver::CostmapBlocksCommand(costmap, odometry, command, 0.32));
}
