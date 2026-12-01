#pragma once
#include <algorithm>
#include <cmath>
#include <geometry_msgs/msg/quaternion.hpp>

namespace robot_navigation {
inline double normalize_angle(double angle) { return std::remainder(angle, 2.0 * M_PI); }

inline double limit_rate(double target, double current, double accel, double decel, double dt) {
  const double limit = (std::abs(target) > std::abs(current) ? accel : decel) * dt;
  return current + std::clamp(target - current, -limit, limit);
}

inline bool within_goal(double distance, double yaw_error, double position_tolerance, double yaw_tolerance) {
  return distance <= position_tolerance && std::abs(normalize_angle(yaw_error)) <= yaw_tolerance;
}

inline double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q) {
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || norm <= 1e-12) {
    return 0.0;
  }
  const double x = q.x / norm;
  const double y = q.y / norm;
  const double z = q.z / norm;
  const double w = q.w / norm;
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

struct DriveCommand {
  double linear_x{0.0};
  double angular_z{0.0};
  bool reached{false};
};

inline DriveCommand compute_point_command(
  double distance, double dx, double dy, double yaw, double target_yaw,
  double position_tolerance, double yaw_tolerance,
  double linear_gain, double angular_gain,
  double max_linear_speed, double max_angular_speed,
  bool allow_reverse)
{
  DriveCommand command;
  if (distance <= position_tolerance) {
    const double yaw_error = normalize_angle(target_yaw - yaw);
    command.reached = within_goal(distance, yaw_error, position_tolerance, yaw_tolerance);
    command.angular_z = std::clamp(angular_gain * yaw_error, -max_angular_speed, max_angular_speed);
    return command;
  }
  double heading_error = normalize_angle(std::atan2(dy, dx) - yaw);
  double direction = 1.0;
  if (allow_reverse && std::abs(heading_error) > M_PI_2) {
    heading_error = normalize_angle(heading_error + M_PI);
    direction = -1.0;
  }
  command.angular_z = std::clamp(angular_gain * heading_error, -max_angular_speed, max_angular_speed);
  const double alignment = std::max(0.0, std::cos(heading_error));
  command.linear_x = direction * std::min(linear_gain * distance, max_linear_speed) * alignment;
  return command;
}

class OdometryFilter {
public:
  void update(double x, double y, double yaw, double alpha, double max_jump) {
    if (!received_) {
      x_ = x;
      y_ = y;
      yaw_ = yaw;
      received_ = true;
      accepted_ = true;
      return;
    }
    if (std::hypot(x - x_, y - y_) > max_jump) {
      accepted_ = false;
      return;
    }
    x_ = alpha * x + (1.0 - alpha) * x_;
    y_ = alpha * y + (1.0 - alpha) * y_;
    yaw_ = normalize_angle(yaw_ + alpha * normalize_angle(yaw - yaw_));
    accepted_ = true;
  }

  bool received() const { return received_; }
  bool accepted() const { return accepted_; }
  double x() const { return x_; }
  double y() const { return y_; }
  double yaw() const { return yaw_; }

private:
  bool received_{false};
  bool accepted_{false};
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
};
}
