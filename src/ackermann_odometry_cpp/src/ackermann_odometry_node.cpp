#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace
{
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

void require_zero_or_positive(const std::string & name, double value)
{
  require(std::isfinite(value) && value >= 0.0, name + " must be zero or positive");
}
}  // namespace

class AckermannOdometry : public rclcpp::Node
{
public:
  AckermannOdometry()
  : Node("ackermann_odometry")
  {
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.063);
    rear_track_ = declare_parameter<double>("rear_track", 0.3118);
    max_dt_ = declare_parameter<double>("max_dt", 0.5);
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    use_imu_ = declare_parameter<bool>("use_imu", true);
    gyro_weight_ = declare_parameter<double>("gyro_weight", 0.8);
    gyro_z_bias_ = declare_parameter<double>("gyro_z_bias", 0.0);
    max_gyro_disagreement_ = declare_parameter<double>("max_gyro_disagreement", 0.5);
    imu_sync_tolerance_ = declare_parameter<double>("imu_sync_tolerance", 0.005);
    imu_wait_timeout_ = declare_parameter<double>("imu_wait_timeout", 0.03);
    stationary_speed_threshold_ = declare_parameter<double>(
      "stationary_speed_threshold", 0.005);
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    require_positive("wheel_radius", wheel_radius_);
    require_positive("rear_track", rear_track_);
    require_positive("max_dt", max_dt_);
    require(
      std::isfinite(gyro_weight_) && gyro_weight_ >= 0.0 && gyro_weight_ <= 1.0,
      "gyro_weight must be between 0.0 and 1.0");
    require(std::isfinite(gyro_z_bias_), "gyro_z_bias must be a number");
    require_positive("max_gyro_disagreement", max_gyro_disagreement_);
    require_zero_or_positive("imu_sync_tolerance", imu_sync_tolerance_);
    require_positive("imu_wait_timeout", imu_wait_timeout_);
    require_zero_or_positive("stationary_speed_threshold", stationary_speed_threshold_);
    require(!imu_frame_.empty(), "imu_frame must not be empty");

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      std::bind(&AckermannOdometry::joint_state_callback, this, std::placeholders::_1));
    if (use_imu_) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", rclcpp::SensorDataQoS(),
        std::bind(&AckermannOdometry::imu_callback, this, std::placeholders::_1));
      sync_timer_ = create_wall_timer(
        std::chrono::milliseconds(5), std::bind(&AckermannOdometry::drain_wheels, this));
    }
    RCLCPP_INFO(
      get_logger(),
      "Rear axle odometry: radius=%.4f m, track=%.4f m; IMU fusion: %s (weight %.2f); TF: %s",
      wheel_radius_, rear_track_, use_imu_ ? "enabled" : "disabled", gyro_weight_,
      publish_tf_ ? "enabled" : "disabled");
  }

private:
  struct PendingWheel
  {
    sensor_msgs::msg::JointState::SharedPtr msg;
    std::chrono::steady_clock::time_point arrival;
  };

  struct GyroSample
  {
    rclcpp::Time stamp;
    double rate;
  };

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (msg->header.frame_id != imu_frame_ ||
      !std::isfinite(msg->angular_velocity.z))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring IMU with wrong frame or non-finite gyro_z");
      return;
    }
    imu_seen_ = true;
    last_imu_arrival_ = std::chrono::steady_clock::now();
    gyro_samples_.push_back({rclcpp::Time(msg->header.stamp, RCL_ROS_TIME),
      msg->angular_velocity.z});
    while (gyro_samples_.size() > 32) {
      gyro_samples_.pop_front();
    }
    drain_wheels();
  }

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    double left = 0.0;
    double right = 0.0;
    bool has_left = false;
    bool has_right = false;
    for (size_t i = 0; i < msg->name.size() && i < msg->velocity.size(); ++i) {
      if (msg->name[i] == "rear_left_wheel_joint") {
        left = msg->velocity[i];
        has_left = true;
      } else if (msg->name[i] == "rear_right_wheel_joint") {
        right = msg->velocity[i];
        has_right = true;
      }
    }
    // Both measured wheel velocities (rad/s) must belong to this sample.
    // Do not treat a missing encoder as a stopped wheel or integrate across bad data.
    if (!has_left || !has_right || !std::isfinite(left) || !std::isfinite(right)) {
      has_stamp_ = false;
      pending_wheels_.clear();
      gyro_samples_.clear();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Skipping JointState: both finite rear wheel velocities are required");
      return;
    }

    pending_wheels_.push_back({msg, std::chrono::steady_clock::now()});
    if (pending_wheels_.size() > 32) {
      integrate_wheels(pending_wheels_.front().msg, false, 0.0);
      pending_wheels_.pop_front();
    }
    drain_wheels();
  }

  void drain_wheels()
  {
    while (!pending_wheels_.empty()) {
      const auto & pending = pending_wheels_.front();
      const rclcpp::Time wheel_stamp(pending.msg->header.stamp, RCL_ROS_TIME);
      auto match = std::find_if(
        gyro_samples_.begin(), gyro_samples_.end(),
        [this, &wheel_stamp](const GyroSample & sample) {
          return std::abs((sample.stamp - wheel_stamp).seconds()) <= imu_sync_tolerance_;
        });
      if (match != gyro_samples_.end()) {
        const double gyro_rate = match->rate;
        gyro_samples_.erase(match);
        integrate_wheels(pending.msg, true, gyro_rate);
        pending_wheels_.pop_front();
      } else {
        const auto now = std::chrono::steady_clock::now();
        const bool imu_available = use_imu_ && imu_seen_ &&
          now - last_imu_arrival_ < std::chrono::seconds(1);
        const bool timed_out =
          std::chrono::duration<double>(now - pending.arrival).count() >= imu_wait_timeout_;
        if (imu_available && !timed_out) {
          break;
        }
        integrate_wheels(pending.msg, false, 0.0);
        pending_wheels_.pop_front();
      }
      while (!gyro_samples_.empty() &&
        (gyro_samples_.front().stamp - wheel_stamp).seconds() < -imu_sync_tolerance_)
      {
        gyro_samples_.pop_front();
      }
    }
  }

  void integrate_wheels(
    const sensor_msgs::msg::JointState::SharedPtr & msg,
    bool has_gyro, double gyro_rate)
  {
    double left = 0.0;
    double right = 0.0;
    for (size_t i = 0; i < msg->name.size() && i < msg->velocity.size(); ++i) {
      if (msg->name[i] == "rear_left_wheel_joint") {
        left = msg->velocity[i];
      } else if (msg->name[i] == "rear_right_wheel_joint") {
        right = msg->velocity[i];
      }
    }

    const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
    if (!has_stamp_) {
      last_stamp_ = stamp;
      has_stamp_ = true;
      return;
    }
    const double dt = (stamp - last_stamp_).seconds();
    if (dt == 0.0) {
      return;
    }
    last_stamp_ = stamp;
    if (dt < 0.0 || dt > max_dt_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(), 2000,
        "Skipping odometry interval %.3f s: clock moved backwards or encoder gap exceeded max_dt",
        dt);
      return;
    }

    const double v_left = left * wheel_radius_;
    const double v_right = right * wheel_radius_;
    const double velocity = (v_left + v_right) / 2.0;
    const double wheel_yaw_rate = (v_right - v_left) / rear_track_;
    double yaw_rate = wheel_yaw_rate;
    if (has_gyro && use_imu_) {
      if (std::abs(v_left) < stationary_speed_threshold_ &&
        std::abs(v_right) < stationary_speed_threshold_)
      {
        yaw_rate = 0.0;
      } else {
        const double difference = std::clamp(
          gyro_rate - gyro_z_bias_ - wheel_yaw_rate,
          -max_gyro_disagreement_, max_gyro_disagreement_);
        yaw_rate += gyro_weight_ * difference;
      }
    }
    const double turn = yaw_rate * dt;
    const double half_turn = turn / 2.0;
    // Exact constant-twist arc integration, continuous through straight motion.
    const double sinc = std::abs(half_turn) < 1e-6 ?
      1.0 - half_turn * half_turn / 6.0 : std::sin(half_turn) / half_turn;
    const double distance = velocity * dt * sinc;
    x_ += distance * std::cos(yaw_ + half_turn);
    y_ += distance * std::sin(yaw_ + half_turn);
    yaw_ = std::remainder(yaw_ + turn, 2.0 * std::acos(-1.0));

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg->header.stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
    odom.twist.twist.linear.x = velocity;
    odom.twist.twist.angular.z = yaw_rate;
    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = odom.child_frame_id;
      transform.transform.translation.x = x_;
      transform.transform.translation.y = y_;
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
  }

  double wheel_radius_{0.063};
  double rear_track_{0.3118};
  double max_dt_{0.5};
  double gyro_weight_{0.8};
  double gyro_z_bias_{0.0};
  double max_gyro_disagreement_{0.5};
  double imu_sync_tolerance_{0.005};
  double imu_wait_timeout_{0.03};
  double stationary_speed_threshold_{0.005};
  std::string imu_frame_{"imu_link"};
  bool publish_tf_{true};
  bool use_imu_{true};
  bool imu_seen_{false};
  bool has_stamp_{false};
  std::chrono::steady_clock::time_point last_imu_arrival_{};
  std::deque<PendingWheel> pending_wheels_;
  std::deque<GyroSample> gyro_samples_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr sync_timer_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AckermannOdometry>());
  rclcpp::shutdown();
  return 0;
}
