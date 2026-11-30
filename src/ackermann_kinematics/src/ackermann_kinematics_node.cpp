// Converts /cmd_vel (speed in m/s, turn rate in rad/s) into:
//   /steering_controller/commands       [left, right] front wheel angles, rad
//   /wheel_velocity_controller/commands [left, right] rear wheel speeds, rad/s
//
// For every command:
//   1. Turn the requested speed and turn rate into one steering angle at the
//      middle of the front axle (bicycle model).
//   2. Move the current steering angle toward it, no faster than
//      max_steering_rate.
//   3. Compute both front wheel angles and both rear wheel speeds from the
//      current steering angle.
// When the car starts moving or changes direction, the rear wheels stay at
// zero until the steering has turned to the requested angle.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace
{
constexpr double kStoppedSpeed = 1e-3;  // m/s; slower commands mean "stop".

// Parameter checks. Each error message names the parameter that is wrong.
void require(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::invalid_argument(message);
  }
}

void require_positive(const std::string & name, double value)
{
  require(std::isfinite(value) && value > 0.0, name + " must be a positive number");
}

class AckermannKinematicsNode : public rclcpp::Node
{
public:
  AckermannKinematicsNode()
  : Node("ackermann_kinematics")
  {
    wheelbase_ = declare_parameter<double>("wheelbase", 0.3187);
    const double track_width = declare_parameter<double>("track_width", 0.3118);
    const double front_track = declare_parameter<double>("front_track", track_width);
    rear_track_ = declare_parameter<double>("rear_track", track_width);
    // The steering pivots sit this far inside the front wheel centers (as in the URDF).
    const double steering_axis_offset = declare_parameter<double>("steering_axis_offset", 0.0369);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.063);
    max_steering_angle_ = declare_parameter<double>("max_steering_angle", 0.261799);
    max_wheel_velocity_ = declare_parameter<double>("max_wheel_velocity", 20.0);
    max_steering_rate_ = declare_parameter<double>("max_steering_rate", 1.0);
    steering_alignment_tolerance_ =
      declare_parameter<double>("steering_alignment_tolerance", 0.035);
    command_timeout_ = declare_parameter<double>("command_timeout", 0.5);
    pivot_track_ = front_track - 2.0 * steering_axis_offset;

    require_positive("wheelbase", wheelbase_);
    require_positive("front_track", front_track);
    require_positive("rear_track", rear_track_);
    require_positive("wheel_radius", wheel_radius_);
    require(
      std::isfinite(steering_axis_offset) && steering_axis_offset >= 0.0,
      "steering_axis_offset must be zero or positive");
    require_positive("front_track - 2 * steering_axis_offset", pivot_track_);
    require_positive("max_steering_angle", max_steering_angle_);
    require(
      max_steering_angle_ < std::acos(-1.0) / 2.0,
      "max_steering_angle must be below 90 degrees (pi/2 rad)");
    require_positive("max_wheel_velocity", max_wheel_velocity_);
    require_positive("max_steering_rate", max_steering_rate_);
    require_positive("command_timeout", command_timeout_);
    require(
      std::isfinite(steering_alignment_tolerance_) && steering_alignment_tolerance_ >= 0.0,
      "steering_alignment_tolerance must be zero or positive");

    // The inside front wheel turns more than the middle angle. Limit the middle
    // angle so the inside wheel never goes past max_steering_angle.
    const double tan_max = std::tan(max_steering_angle_);
    max_center_steering_ =
      std::atan(wheelbase_ * tan_max / (wheelbase_ + pivot_track_ / 2.0 * tan_max));

    steering_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/steering_controller/commands", 10);
    wheel_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/wheel_velocity_controller/commands", 10);
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&AckermannKinematicsNode::cmd_vel_callback, this, std::placeholders::_1));
    watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&AckermannKinematicsNode::check_timeout, this));

    RCLCPP_INFO(
      get_logger(),
      "Ackermann kinematics: wheelbase=%.4f m, steering pivots=%.4f m, rear track=%.4f m, "
      "wheel radius=%.4f m, max steering=%.4f rad (middle %.4f rad)",
      wheelbase_, pivot_track_, rear_track_, wheel_radius_, max_steering_angle_,
      max_center_steering_);
  }

private:
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
      RCLCPP_WARN(get_logger(), "Rejected cmd_vel with NaN or infinity");
      stop();
      return;
    }

    // Time since the previous command, used by the steering rate limit.
    const auto now = std::chrono::steady_clock::now();
    double dt = 0.0;
    if (has_last_time_) {
      dt = std::min(command_timeout_, std::chrono::duration<double>(now - last_time_).count());
    }
    last_time_ = now;
    has_last_time_ = true;

    double speed = msg->linear.x;
    int direction = 0;            // +1 forward, -1 backward, 0 stopped
    double target = steering_;    // When stopped, keep the steering where it is.
    if (std::abs(speed) < kStoppedSpeed) {
      speed = 0.0;
    } else {
      direction = speed > 0.0 ? 1 : -1;
      // Bicycle model: turn_rate = speed * tan(steering) / wheelbase.
      target = std::atan(wheelbase_ * msg->angular.z / speed);
      target = std::clamp(target, -max_center_steering_, max_center_steering_);
    }

    // Starting or reversing while the steering is still far from the target:
    // hold the rear wheels until the steering gets there.
    if (direction != 0 && direction != last_direction_ &&
      std::abs(target - steering_) > steering_alignment_tolerance_)
    {
      waiting_for_steering_ = true;
    }

    const double max_step = max_steering_rate_ * dt;
    steering_ += std::clamp(target - steering_, -max_step, max_step);

    if (waiting_for_steering_ &&
      std::abs(target - steering_) <= steering_alignment_tolerance_)
    {
      waiting_for_steering_ = false;
    }
    if (direction != 0 && !waiting_for_steering_) {
      last_direction_ = direction;
    }

    publish(steering_, waiting_for_steering_ ? 0.0 : speed);
  }

  // Publish wheel commands for a middle steering angle (rad) and a car speed (m/s).
  void publish(double steering, double speed)
  {
    const double tan_steering = std::tan(steering);

    // Front wheels: on a left turn the left (inside) wheel turns more.
    const double half_pivots = pivot_track_ / 2.0;
    std_msgs::msg::Float64MultiArray steering_msg;
    steering_msg.data = {
      std::atan2(wheelbase_ * tan_steering, wheelbase_ - half_pivots * tan_steering),
      std::atan2(wheelbase_ * tan_steering, wheelbase_ + half_pivots * tan_steering)};
    steering_pub_->publish(steering_msg);

    // Rear wheels: on a left turn the right (outside) wheel spins faster.
    const double turn_factor = rear_track_ / (2.0 * wheelbase_) * tan_steering;
    double left = speed / wheel_radius_ * (1.0 - turn_factor);
    double right = speed / wheel_radius_ * (1.0 + turn_factor);
    // Above the speed limit, slow both wheels by the same factor so the car
    // still follows the same curve.
    const double fastest = std::max(std::abs(left), std::abs(right));
    if (fastest > max_wheel_velocity_) {
      left *= max_wheel_velocity_ / fastest;
      right *= max_wheel_velocity_ / fastest;
    }
    std_msgs::msg::Float64MultiArray wheel_msg;
    wheel_msg.data = {left, right};
    wheel_pub_->publish(wheel_msg);
  }

  // Stop the rear wheels and keep the steering where it is.
  void stop()
  {
    publish(steering_, 0.0);
    last_direction_ = 0;
    waiting_for_steering_ = false;
    has_last_time_ = false;
  }

  void check_timeout()
  {
    if (has_last_time_ && std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_time_).count() > command_timeout_)
    {
      RCLCPP_WARN(get_logger(), "cmd_vel timed out; stopping rear wheels");
      stop();
    }
  }

  // Parameters
  double wheelbase_{0.0};
  double pivot_track_{0.0};
  double rear_track_{0.0};
  double wheel_radius_{0.0};
  double max_steering_angle_{0.0};
  double max_center_steering_{0.0};
  double max_wheel_velocity_{0.0};
  double max_steering_rate_{0.0};
  double steering_alignment_tolerance_{0.0};
  double command_timeout_{0.5};

  // State
  double steering_{0.0};  // Current middle steering angle, rad.
  int last_direction_{0};
  bool waiting_for_steering_{false};
  bool has_last_time_{false};
  std::chrono::steady_clock::time_point last_time_{};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steering_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_pub_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // No stop message is sent here: after Ctrl+C ROS is already shut down, so
  // publishing would do nothing. The MCU bridge sends zero wheel speed by
  // itself when commands stop arriving (its command_timeout parameter).
  rclcpp::spin(std::make_shared<AckermannKinematicsNode>());
  rclcpp::shutdown();
  return 0;
}
