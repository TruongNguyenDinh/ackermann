// Converts /cmd_vel (speed in m/s, turn rate in rad/s) into:
//   /steering_controller/commands       [left, right] front wheel angles, rad
//   /wheel_velocity_controller/commands [left, right] rear wheel speeds, rad/s
//
// /cmd_vel only sets a target speed and a target steering angle (bicycle
// model: one angle at the middle of the front axle). Every 20 ms the node:
//   1. Moves the current speed toward the target, no faster than
//      max_acceleration when speeding up or max_deceleration when slowing
//      down (0 means no limit), like pressing and releasing a gas pedal.
//   2. Moves the current steering angle toward the target, no faster than
//      max_steering_rate.
//   3. Computes both front wheel angles and both rear wheel speeds.
// The car does not start moving (or reverse) until the steering is close to
// the target. If /cmd_vel stops for command_timeout, the car slows to a stop.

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

// Move value toward goal, changing it by at most rate * dt. A rate of 0 means no limit.
double step_toward(double value, double goal, double rate, double dt)
{
  if (rate <= 0.0) {
    return goal;
  }
  return value + std::clamp(goal - value, -rate * dt, rate * dt);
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
    max_steering_angle_ = declare_parameter<double>("max_steering_angle", 0.436332);
    max_wheel_velocity_ = declare_parameter<double>("max_wheel_velocity", 20.0);
    max_steering_rate_ = declare_parameter<double>("max_steering_rate", 1.0);
    max_acceleration_ = declare_parameter<double>("max_acceleration", 0.0);
    max_deceleration_ = declare_parameter<double>("max_deceleration", 0.0);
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
    require(
      std::isfinite(max_acceleration_) && max_acceleration_ >= 0.0,
      "max_acceleration must be zero (no limit) or positive");
    require(
      std::isfinite(max_deceleration_) && max_deceleration_ >= 0.0,
      "max_deceleration must be zero (no limit) or positive");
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
    last_update_time_ = std::chrono::steady_clock::now();
    update_timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&AckermannKinematicsNode::update, this));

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
      stop_now();
      return;
    }

    if (std::abs(msg->linear.x) < kStoppedSpeed) {
      target_speed_ = 0.0;
      target_steering_ = steering_;  // When stopped, keep the steering where it is.
    } else {
      target_speed_ = msg->linear.x;
      // Bicycle model: turn_rate = speed * tan(steering) / wheelbase.
      target_steering_ = std::clamp(
        std::atan(wheelbase_ * msg->angular.z / msg->linear.x),
        -max_center_steering_, max_center_steering_);
    }
    last_command_time_ = std::chrono::steady_clock::now();
    active_ = true;
    timed_out_ = false;
  }

  // Runs every 20 ms: move speed and steering toward the targets and publish.
  void update()
  {
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_update_time_).count();
    last_update_time_ = now;
    if (!active_) {
      return;
    }

    if (!timed_out_ &&
      std::chrono::duration<double>(now - last_command_time_).count() > command_timeout_)
    {
      RCLCPP_WARN(get_logger(), "cmd_vel timed out; slowing down to a stop");
      timed_out_ = true;
      target_speed_ = 0.0;
      target_steering_ = steering_;
    }

    double goal_speed = target_speed_;
    // Standing still: wait until the steering is close to the target.
    if (speed_ == 0.0 &&
      std::abs(target_steering_ - steering_) > steering_alignment_tolerance_)
    {
      goal_speed = 0.0;
    }
    // Reversing: slow down to zero first.
    if (goal_speed * speed_ < 0.0) {
      goal_speed = 0.0;
    }
    const bool speeding_up = std::abs(goal_speed) > std::abs(speed_);
    speed_ = step_toward(
      speed_, goal_speed, speeding_up ? max_acceleration_ : max_deceleration_, dt);
    steering_ = step_toward(steering_, target_steering_, max_steering_rate_, dt);

    publish(steering_, speed_);
    if (timed_out_ && speed_ == 0.0) {
      active_ = false;  // Stopped: stay quiet until the next command.
    }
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

  // Stop the rear wheels at once and keep the steering where it is.
  void stop_now()
  {
    speed_ = 0.0;
    target_speed_ = 0.0;
    target_steering_ = steering_;
    active_ = false;
    publish(steering_, 0.0);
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
  double max_acceleration_{0.0};
  double max_deceleration_{0.0};
  double steering_alignment_tolerance_{0.0};
  double command_timeout_{0.5};

  // State
  double speed_{0.0};            // Current car speed, m/s.
  double steering_{0.0};         // Current middle steering angle, rad.
  double target_speed_{0.0};
  double target_steering_{0.0};
  bool active_{false};           // A command arrived and the car has not stopped yet.
  bool timed_out_{false};
  std::chrono::steady_clock::time_point last_command_time_{};
  std::chrono::steady_clock::time_point last_update_time_{};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr update_timer_;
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
