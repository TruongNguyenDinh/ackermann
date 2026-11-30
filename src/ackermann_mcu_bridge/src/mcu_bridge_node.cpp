#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <type_traits>
#include <unistd.h>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "sensor_msgs/msg/temperature.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace
{
constexpr size_t kPacketSize = 72;
constexpr size_t kCommandSize = 22;
constexpr size_t kMaxEncodedSize = 128;
constexpr uint8_t kProtocolVersion = 1;
constexpr uint8_t kImuValid = 0x01;
constexpr uint8_t kMagValid = 0x02;
constexpr double kTwoPi = 2.0 * 3.14159265358979323846;

template<typename T>
T read_le(const uint8_t * data)
{
  static_assert(std::is_integral<T>::value, "Integral type required");
  using Unsigned = typename std::make_unsigned<T>::type;
  Unsigned value = 0;
  for (size_t i = 0; i < sizeof(T); ++i) {
    value |= static_cast<Unsigned>(data[i]) << (i * 8);
  }
  T result;
  std::memcpy(&result, &value, sizeof(result));
  return result;
}

float read_float_le(const uint8_t * data)
{
  const uint32_t bits = read_le<uint32_t>(data);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

uint16_t crc16_ccitt(const uint8_t * data, size_t size)
{
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
  }
  return crc;
}

void write_u16_le(uint8_t * data, uint16_t value)
{
  data[0] = static_cast<uint8_t>(value);
  data[1] = static_cast<uint8_t>(value >> 8);
}

void write_u32_le(uint8_t * data, uint32_t value)
{
  for (size_t i = 0; i < 4; ++i) {
    data[i] = static_cast<uint8_t>(value >> (8 * i));
  }
}

void write_float_le(uint8_t * data, float value)
{
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  write_u32_le(data, bits);
}

std::vector<uint8_t> cobs_encode(const uint8_t * raw, size_t size)
{
  std::vector<uint8_t> encoded(1, 0);
  size_t code_index = 0;
  uint8_t code = 1;
  for (size_t i = 0; i < size; ++i) {
    if (raw[i] == 0) {
      encoded[code_index] = code;
      code_index = encoded.size();
      encoded.push_back(0);
      code = 1;
    } else {
      encoded.push_back(raw[i]);
      ++code;
      if (code == 0xff) {
        encoded[code_index] = code;
        code_index = encoded.size();
        encoded.push_back(0);
        code = 1;
      }
    }
  }
  encoded[code_index] = code;
  encoded.push_back(0);
  return encoded;
}

bool cobs_decode(const std::vector<uint8_t> & encoded, std::vector<uint8_t> & decoded)
{
  decoded.clear();
  size_t index = 0;
  while (index < encoded.size()) {
    const uint8_t code = encoded[index++];
    if (code == 0 || index + static_cast<size_t>(code) - 1 > encoded.size()) {
      return false;
    }
    for (uint8_t i = 1; i < code; ++i) {
      decoded.push_back(encoded[index++]);
    }
    if (code != 0xff && index < encoded.size()) {
      decoded.push_back(0);
    }
    if (decoded.size() > kPacketSize) {
      return false;
    }
  }
  return decoded.size() == kPacketSize;
}

struct Sample
{
  uint8_t flags;
  uint32_t sequence;
  uint64_t time_us;
  int64_t left_count;
  int64_t right_count;
  float accel[3];
  float gyro[3];
  float mag[3];
  float temperature;
};

bool parse_sample(const std::vector<uint8_t> & bytes, Sample & sample)
{
  if (bytes.size() != kPacketSize || bytes[0] != kProtocolVersion ||
    read_le<uint16_t>(&bytes[70]) != crc16_ccitt(bytes.data(), 70))
  {
    return false;
  }
  sample.flags = bytes[1];
  sample.sequence = read_le<uint32_t>(&bytes[2]);
  sample.time_us = read_le<uint64_t>(&bytes[6]);
  sample.left_count = read_le<int64_t>(&bytes[14]);
  sample.right_count = read_le<int64_t>(&bytes[22]);
  for (int i = 0; i < 3; ++i) {
    sample.accel[i] = read_float_le(&bytes[30 + 4 * i]);
    sample.gyro[i] = read_float_le(&bytes[42 + 4 * i]);
    sample.mag[i] = read_float_le(&bytes[54 + 4 * i]);
  }
  sample.temperature = read_float_le(&bytes[66]);
  return true;
}

bool finite3(const float values[3])
{
  return std::isfinite(values[0]) && std::isfinite(values[1]) &&
         std::isfinite(values[2]);
}
}  // namespace

class McuBridge : public rclcpp::Node
{
public:
  McuBridge()
  : Node("mcu_bridge")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyS0");
    baud_rate_ = declare_parameter<int>("baud_rate", 460800);
    counts_per_revolution_ = declare_parameter<double>("counts_per_revolution", 27000.0);
    left_encoder_sign_ = declare_parameter<int>("left_encoder_sign", 1);
    right_encoder_sign_ = declare_parameter<int>("right_encoder_sign", -1);
    max_sample_gap_ = declare_parameter<double>("max_sample_gap", 0.5);
    wheelbase_ = declare_parameter<double>("wheelbase", 0.3187);
    front_track_ = declare_parameter<double>("front_track", 0.3118);
    steering_axis_offset_ = declare_parameter<double>("steering_axis_offset", 0.0369);
    max_steering_angle_ = declare_parameter<double>("max_steering_angle", 0.261799);
    max_wheel_velocity_ = declare_parameter<double>("max_wheel_velocity", 20.0);
    command_timeout_ = declare_parameter<double>("command_timeout", 0.3);
    mcu_watchdog_ms_ = declare_parameter<int>("mcu_watchdog_ms", 200);
    if (port_.empty() || (left_encoder_sign_ != 1 && left_encoder_sign_ != -1) ||
      (right_encoder_sign_ != 1 && right_encoder_sign_ != -1) ||
      counts_per_revolution_ <= 0.0 ||
      !std::isfinite(counts_per_revolution_) || max_sample_gap_ <= 0.0 ||
      !std::isfinite(max_sample_gap_) || !std::isfinite(wheelbase_) ||
      wheelbase_ <= 0.0 || !std::isfinite(front_track_) || front_track_ <= 0.0 ||
      !std::isfinite(steering_axis_offset_) || steering_axis_offset_ < 0.0 ||
      front_track_ <= 2.0 * steering_axis_offset_ ||
      !std::isfinite(max_steering_angle_) || max_steering_angle_ <= 0.0 ||
      max_steering_angle_ >= 1.0 || !std::isfinite(max_wheel_velocity_) ||
      max_wheel_velocity_ <= 0.0 || !std::isfinite(command_timeout_) ||
      command_timeout_ <= 0.0 || mcu_watchdog_ms_ < 50 || mcu_watchdog_ms_ > 1000)
    {
      throw std::invalid_argument("Invalid port or encoder parameters");
    }
    if (baud_rate_ != 115200 && baud_rate_ != 230400 &&
      baud_rate_ != 460800 && baud_rate_ != 921600)
    {
      throw std::invalid_argument("baud_rate must be 115200, 230400, 460800 or 921600");
    }

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS());
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::SensorDataQoS());
    mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>(
      "/imu/mag", rclcpp::SensorDataQoS());
    temperature_pub_ = create_publisher<sensor_msgs::msg::Temperature>(
      "/imu/temperature", rclcpp::SensorDataQoS());
    steering_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/steering_controller/commands", 10,
      std::bind(&McuBridge::steering_callback, this, std::placeholders::_1));
    wheel_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/wheel_velocity_controller/commands", 10,
      std::bind(&McuBridge::wheel_callback, this, std::placeholders::_1));
    timer_ = create_wall_timer(
      std::chrono::milliseconds(5), std::bind(&McuBridge::poll_serial, this));
    command_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&McuBridge::send_command, this));
    RCLCPP_INFO(
      get_logger(),
      "MCU bridge: %s at %d baud, %.0f counts/revolution; encoder signs L=%+d R=%+d",
      port_.c_str(), baud_rate_, counts_per_revolution_,
      left_encoder_sign_, right_encoder_sign_);
  }

  ~McuBridge() override
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

private:
  speed_t baud_constant() const
  {
    switch (baud_rate_) {
      case 115200: return B115200;
      case 230400: return B230400;
      case 460800: return B460800;
      default: return B921600;
    }
  }

  bool open_serial()
  {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Cannot open %s: %s",
        port_.c_str(), std::strerror(errno));
      return false;
    }
    termios settings{};
    if (tcgetattr(fd_, &settings) != 0) {
      disconnect("tcgetattr failed");
      return false;
    }
    cfmakeraw(&settings);
    cfsetispeed(&settings, baud_constant());
    cfsetospeed(&settings, baud_constant());
    settings.c_cflag |= CLOCAL | CREAD;
    settings.c_cflag &= ~CRTSCTS;
    if (tcsetattr(fd_, TCSANOW, &settings) != 0) {
      disconnect("tcsetattr failed");
      return false;
    }
    tcflush(fd_, TCIFLUSH);
    frame_.clear();
    discard_frame_ = false;
    have_previous_ = false;
    have_time_anchor_ = false;
    have_steering_command_ = false;
    have_wheel_command_ = false;
    tx_frame_.clear();
    tx_offset_ = 0;
    RCLCPP_INFO(get_logger(), "Connected to %s", port_.c_str());
    return true;
  }

  void disconnect(const char * reason)
  {
    RCLCPP_WARN(get_logger(), "MCU serial disconnected: %s", reason);
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    frame_.clear();
    discard_frame_ = false;
    have_previous_ = false;
    have_time_anchor_ = false;
    have_steering_command_ = false;
    have_wheel_command_ = false;
    tx_frame_.clear();
    tx_offset_ = 0;
  }

  void poll_serial()
  {
    if (fd_ < 0) {
      const auto now = std::chrono::steady_clock::now();
      if (now - last_open_attempt_ < std::chrono::seconds(1)) {
        return;
      }
      last_open_attempt_ = now;
      if (!open_serial()) {
        return;
      }
    }

    uint8_t buffer[256];
    while (true) {
      const ssize_t count = ::read(fd_, buffer, sizeof(buffer));
      if (count > 0) {
        for (ssize_t i = 0; i < count; ++i) {
          accept_byte(buffer[i]);
        }
      } else if (count == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
        return;
      } else if (errno == EINTR) {
        continue;
      } else {
        disconnect(std::strerror(errno));
        return;
      }
    }
  }

  void accept_byte(uint8_t byte)
  {
    if (byte == 0) {
      if (!discard_frame_ && !frame_.empty()) {
        std::vector<uint8_t> decoded;
        Sample sample{};
        if (cobs_decode(frame_, decoded) && parse_sample(decoded, sample)) {
          publish_sample(sample);
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Dropped invalid MCU frame");
        }
      }
      frame_.clear();
      discard_frame_ = false;
    } else if (!discard_frame_) {
      if (frame_.size() < kMaxEncodedSize) {
        frame_.push_back(byte);
      } else {
        frame_.clear();
        discard_frame_ = true;
      }
    }
  }

  void steering_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() != 2 || !std::isfinite(msg->data[0]) ||
      !std::isfinite(msg->data[1]))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Rejected invalid steering command");
      have_steering_command_ = false;
      return;
    }
    const double steering_left =
      std::clamp(msg->data[0], -max_steering_angle_, max_steering_angle_);
    const double steering_right =
      std::clamp(msg->data[1], -max_steering_angle_, max_steering_angle_);
    const double half_track = (front_track_ - 2.0 * steering_axis_offset_) / 2.0;
    const double left_tangent = std::tan(steering_left);
    const double right_tangent = std::tan(steering_right);
    const double from_left =
      wheelbase_ * left_tangent / (wheelbase_ + half_track * left_tangent);
    const double from_right =
      wheelbase_ * right_tangent / (wheelbase_ - half_track * right_tangent);
    if (!std::isfinite(from_left) || !std::isfinite(from_right) ||
      std::abs(std::atan(from_left) - std::atan(from_right)) > 0.05)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Steering commands disagree with Ackermann geometry");
      have_steering_command_ = false;
      return;
    }
    steering_center_ = std::clamp(
      std::atan(0.5 * (from_left + from_right)),
      -max_steering_angle_, max_steering_angle_);
    steering_left_ = steering_left;
    steering_right_ = steering_right;
    last_steering_command_ = std::chrono::steady_clock::now();
    have_steering_command_ = true;
  }

  void wheel_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() != 2 || !std::isfinite(msg->data[0]) ||
      !std::isfinite(msg->data[1]))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Rejected invalid wheel command");
      have_wheel_command_ = false;
      return;
    }
    wheel_left_ = std::clamp(msg->data[0], -max_wheel_velocity_, max_wheel_velocity_);
    wheel_right_ = std::clamp(msg->data[1], -max_wheel_velocity_, max_wheel_velocity_);
    last_wheel_command_ = std::chrono::steady_clock::now();
    have_wheel_command_ = true;
  }

  void flush_command()
  {
    while (fd_ >= 0 && tx_offset_ < tx_frame_.size()) {
      const ssize_t written = ::write(
        fd_, tx_frame_.data() + tx_offset_, tx_frame_.size() - tx_offset_);
      if (written > 0) {
        tx_offset_ += static_cast<size_t>(written);
      } else if (written < 0 && errno == EINTR) {
        continue;
      } else if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return;
      } else {
        disconnect("serial command write failed");
        return;
      }
    }
    if (tx_offset_ == tx_frame_.size()) {
      tx_frame_.clear();
      tx_offset_ = 0;
    }
  }

  void send_command()
  {
    if (fd_ < 0) {
      return;
    }
    if (!tx_frame_.empty()) {
      flush_command();
      if (!tx_frame_.empty() || fd_ < 0) {
        return;
      }
    }
    const auto now = std::chrono::steady_clock::now();
    const bool fresh_steering = have_steering_command_ &&
      std::chrono::duration<double>(now - last_steering_command_).count() < command_timeout_;
    const bool fresh_wheels = have_wheel_command_ &&
      std::chrono::duration<double>(now - last_wheel_command_).count() < command_timeout_;
    const bool paired = have_steering_command_ && have_wheel_command_ &&
      std::abs(std::chrono::duration<double>(
        last_steering_command_ - last_wheel_command_).count()) < 0.1;
    const bool move = fresh_steering && fresh_wheels && paired;

    uint8_t raw[kCommandSize]{};
    raw[0] = kProtocolVersion;
    raw[1] = 0x10;  // Pi-to-MCU drive command.
    write_u32_le(&raw[2], command_sequence_++);
    write_float_le(&raw[6], static_cast<float>(move ? wheel_left_ : 0.0));
    write_float_le(&raw[10], static_cast<float>(move ? wheel_right_ : 0.0));
    write_float_le(&raw[14], static_cast<float>(steering_center_));
    write_u16_le(&raw[18], static_cast<uint16_t>(mcu_watchdog_ms_));
    write_u16_le(&raw[20], crc16_ccitt(raw, 20));
    tx_frame_ = cobs_encode(raw, sizeof(raw));
    tx_offset_ = 0;
    flush_command();
  }

  void publish_sample(const Sample & sample)
  {
    if (have_origin_ && sample.time_us <= last_time_us_) {
      // A decreasing MCU uptime indicates a reboot; a duplicate is discarded.
      if (sample.time_us == last_time_us_) {
        return;
      }
      have_previous_ = false;
      have_time_anchor_ = false;
      have_origin_ = false;
      RCLCPP_WARN(get_logger(), "MCU timestamp reset; rebasing encoder counts");
    }
    if (have_previous_ &&
      static_cast<uint32_t>(sample.sequence - last_sequence_) > 0x80000000u)
    {
      return;
    }

    const rclcpp::Time now = get_clock()->now();
    if (!have_time_anchor_) {
      anchor_ros_ = now;
      anchor_mcu_us_ = sample.time_us;
      have_time_anchor_ = true;
    }
    const uint64_t elapsed_us = sample.time_us - anchor_mcu_us_;
    if (elapsed_us > static_cast<uint64_t>(std::numeric_limits<int64_t>::max() / 1000)) {
      return;
    }
    const rclcpp::Time stamp(
      anchor_ros_.nanoseconds() + static_cast<int64_t>(elapsed_us) * 1000,
      now.get_clock_type());
    if (std::abs((now - stamp).seconds()) > 1.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "MCU clock and ROS clock differ by more than 1 s; waiting for resync");
      have_previous_ = false;
      have_time_anchor_ = false;
      return;
    }

    double left_velocity = 0.0;
    double right_velocity = 0.0;
    const double normalized_left_count =
      static_cast<double>(sample.left_count) * left_encoder_sign_;
    const double normalized_right_count =
      static_cast<double>(sample.right_count) * right_encoder_sign_;
    if (!have_origin_) {
      left_origin_ = normalized_left_count;
      right_origin_ = normalized_right_count;
      have_origin_ = true;
    }
    if (have_previous_) {
      const double dt = static_cast<double>(sample.time_us - last_time_us_) * 1e-6;
      if (dt <= max_sample_gap_) {
        const double factor = kTwoPi / counts_per_revolution_;
        const double left_delta =
          (normalized_left_count - last_left_count_) * factor;
        const double right_delta =
          (normalized_right_count - last_right_count_) * factor;
        left_velocity = left_delta / dt;
        right_velocity = right_delta / dt;
        front_wheel_position_ += 0.5 * (left_delta + right_delta);
      } else {
        // Do not turn a long serial pause into one large motion estimate.
        RCLCPP_WARN(get_logger(), "MCU sample gap %.3f s; skipping wheel velocity", dt);
      }
    }
    last_time_us_ = sample.time_us;
    last_sequence_ = sample.sequence;
    last_left_count_ = normalized_left_count;
    last_right_count_ = normalized_right_count;
    have_previous_ = true;

    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    joints.name = {
      "rear_left_wheel_joint", "rear_right_wheel_joint",
      "front_left_steer_joint", "front_right_steer_joint",
      "front_left_wheel_joint", "front_right_wheel_joint"};
    const double factor = kTwoPi / counts_per_revolution_;
    joints.position = {
      (normalized_left_count - left_origin_) * factor,
      (normalized_right_count - right_origin_) * factor,
      steering_left_, steering_right_, front_wheel_position_, front_wheel_position_};
    joints.velocity = {left_velocity, right_velocity, 0.0, 0.0,
      0.5 * (left_velocity + right_velocity), 0.5 * (left_velocity + right_velocity)};
    joint_pub_->publish(joints);

    if ((sample.flags & kImuValid) != 0 &&
      finite3(sample.accel) && finite3(sample.gyro))
    {
      sensor_msgs::msg::Imu imu;
      imu.header.stamp = stamp;
      imu.header.frame_id = "imu_link";
      imu.orientation_covariance[0] = -1.0;  // No measured orientation in protocol v1.
      imu.linear_acceleration.x = sample.accel[0];
      imu.linear_acceleration.y = sample.accel[1];
      imu.linear_acceleration.z = sample.accel[2];
      imu.angular_velocity.x = sample.gyro[0];
      imu.angular_velocity.y = sample.gyro[1];
      imu.angular_velocity.z = sample.gyro[2];
      imu_pub_->publish(imu);

      if (std::isfinite(sample.temperature)) {
        sensor_msgs::msg::Temperature temperature;
        temperature.header = imu.header;
        temperature.temperature = sample.temperature;
        temperature_pub_->publish(temperature);
      }
    }
    if ((sample.flags & kMagValid) != 0 && finite3(sample.mag)) {
      sensor_msgs::msg::MagneticField mag;
      mag.header.stamp = stamp;
      mag.header.frame_id = "imu_link";
      mag.magnetic_field.x = static_cast<double>(sample.mag[0]) * 1e-6;
      mag.magnetic_field.y = static_cast<double>(sample.mag[1]) * 1e-6;
      mag.magnetic_field.z = static_cast<double>(sample.mag[2]) * 1e-6;
      mag_pub_->publish(mag);
    }
  }

  std::string port_;
  int baud_rate_{460800};
  double counts_per_revolution_{27000.0};
  int left_encoder_sign_{1};
  int right_encoder_sign_{-1};
  double max_sample_gap_{0.5};
  double wheelbase_{0.3187};
  double front_track_{0.3118};
  double steering_axis_offset_{0.0369};
  double max_steering_angle_{0.261799};
  double max_wheel_velocity_{20.0};
  double command_timeout_{0.3};
  int mcu_watchdog_ms_{200};
  double steering_left_{0.0};
  double steering_right_{0.0};
  double steering_center_{0.0};
  double wheel_left_{0.0};
  double wheel_right_{0.0};
  double front_wheel_position_{0.0};
  bool have_steering_command_{false};
  bool have_wheel_command_{false};
  std::chrono::steady_clock::time_point last_steering_command_{};
  std::chrono::steady_clock::time_point last_wheel_command_{};
  uint32_t command_sequence_{0};
  std::vector<uint8_t> tx_frame_;
  size_t tx_offset_{0};
  int fd_{-1};
  std::chrono::steady_clock::time_point last_open_attempt_{};
  std::vector<uint8_t> frame_;
  bool discard_frame_{false};
  bool have_previous_{false};
  bool have_origin_{false};
  bool have_time_anchor_{false};
  uint32_t last_sequence_{0};
  uint64_t last_time_us_{0};
  uint64_t anchor_mcu_us_{0};
  double last_left_count_{0.0};
  double last_right_count_{0.0};
  double left_origin_{0.0};
  double right_origin_{0.0};
  rclcpp::Time anchor_ros_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr command_timer_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temperature_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr steering_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<McuBridge>());
  rclcpp::shutdown();
  return 0;
}
