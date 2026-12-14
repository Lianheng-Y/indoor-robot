#include "robot_base_driver/safety_math.hpp"

#include <chrono>
#include <memory>
#include <stdexcept>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class VelocitySafety final : public rclcpp::Node
{
public:
  VelocitySafety() : Node("velocity_safety")
  {
    max_linear_speed_ = declare_parameter("max_linear_speed", 0.6);
    max_angular_speed_ = declare_parameter("max_angular_speed", 1.5);
    command_timeout_ = declare_parameter("command_timeout", 0.5);
    publish_rate_ = declare_parameter("publish_rate", 50.0);
    scan_timeout_ = declare_parameter("scan_timeout", 0.5);
    stop_distance_ = declare_parameter("stop_distance", 0.32);
    if (max_linear_speed_ <= 0.0 || max_angular_speed_ <= 0.0 ||
      command_timeout_ <= 0.0 || publish_rate_ <= 0.0 || scan_timeout_ <= 0.0 ||
      stop_distance_ <= 0.0)
    {
      throw std::invalid_argument("velocity safety parameters must be positive");
    }
    command_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(10), [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        last_command_ = std::chrono::steady_clock::now();
        command_received_ = true;
        if (!robot_base_driver::finite_twist(*message)) {
          command_ = geometry_msgs::msg::Twist();
          RCLCPP_ERROR(get_logger(), "Rejected non-finite velocity command; stopping");
          return;
        }
        command_ = *message;
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
        scan_ = *message;
        last_scan_ = std::chrono::steady_clock::now();
        scan_received_ = true;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::QoS(10), [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        odometry_ = *message;
        last_odometry_ = std::chrono::steady_clock::now();
        odometry_received_ = true;
      });
    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "local_costmap/costmap", rclcpp::QoS(1),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
        costmap_ = *message;
        last_costmap_ = std::chrono::steady_clock::now();
        costmap_received_ = true;
      });
    safe_command_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_safe", 10);
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / publish_rate_));
    timer_ = create_wall_timer(period, [this]() { publish_safe_command(); });
  }

private:
  void publish_safe_command()
  {
    geometry_msgs::msg::Twist safe;
    const auto now = std::chrono::steady_clock::now();
    const bool command_is_fresh = command_received_ &&
      robot_base_driver::command_fresh(now, last_command_, command_timeout_);
    const bool scan_is_fresh = scan_received_ &&
      robot_base_driver::command_fresh(now, last_scan_, scan_timeout_);
    const bool costmap_is_fresh = costmap_received_ && odometry_received_ &&
      robot_base_driver::command_fresh(now, last_costmap_, 2.0 * scan_timeout_) &&
      robot_base_driver::command_fresh(now, last_odometry_, scan_timeout_);
    if (command_is_fresh && scan_is_fresh) {
      safe = robot_base_driver::limit_twist(command_, max_linear_speed_, max_angular_speed_);
      if (robot_base_driver::CommandBlockedByObstacle(scan_, safe, stop_distance_) ||
        (costmap_is_fresh && robot_base_driver::CostmapBlocksCommand(
        costmap_, odometry_, safe, stop_distance_)))
      {
        safe = geometry_msgs::msg::Twist();
        if (!obstacle_blocked_) {
          RCLCPP_WARN(get_logger(), "Obstacle inside stop distance; blocking base motion");
        }
        obstacle_blocked_ = true;
      } else {
        obstacle_blocked_ = false;
      }
    }
    if (command_is_fresh && !scan_is_fresh && !scan_stale_reported_) {
      RCLCPP_WARN(get_logger(), "Laser scan is stale; blocking base motion");
    }
    scan_stale_reported_ = command_is_fresh && !scan_is_fresh;
    safe_command_pub_->publish(safe);
  }

  double max_linear_speed_;
  double max_angular_speed_;
  double command_timeout_;
  double publish_rate_;
  double scan_timeout_;
  double stop_distance_;
  bool command_received_{false};
  bool scan_received_{false};
  bool odometry_received_{false};
  bool costmap_received_{false};
  bool obstacle_blocked_{false};
  bool scan_stale_reported_{false};
  std::chrono::steady_clock::time_point last_command_;
  std::chrono::steady_clock::time_point last_scan_;
  std::chrono::steady_clock::time_point last_odometry_;
  std::chrono::steady_clock::time_point last_costmap_;
  geometry_msgs::msg::Twist command_;
  sensor_msgs::msg::LaserScan scan_;
  nav_msgs::msg::Odometry odometry_;
  nav_msgs::msg::OccupancyGrid costmap_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr safe_command_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VelocitySafety>());
  rclcpp::shutdown();
  return 0;
}
