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

namespace
{
constexpr size_t kPacketSize = 72;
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
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    baud_rate_ = declare_parameter<int>("baud_rate", 460800);
    counts_per_revolution_ = declare_parameter<double>("counts_per_revolution", 27000.0);
    max_sample_gap_ = declare_parameter<double>("max_sample_gap", 0.5);
    if (port_.empty() || counts_per_revolution_ <= 0.0 ||
      !std::isfinite(counts_per_revolution_) || max_sample_gap_ <= 0.0 ||
      !std::isfinite(max_sample_gap_))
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
    timer_ = create_wall_timer(
      std::chrono::milliseconds(5), std::bind(&McuBridge::poll_serial, this));
    RCLCPP_INFO(
      get_logger(), "USB MCU bridge: %s at %d baud, %.0f counts/revolution",
      port_.c_str(), baud_rate_, counts_per_revolution_);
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
    if (!have_origin_) {
      left_origin_ = sample.left_count;
      right_origin_ = sample.right_count;
      have_origin_ = true;
    }
    if (have_previous_) {
      const double dt = static_cast<double>(sample.time_us - last_time_us_) * 1e-6;
      if (dt <= max_sample_gap_) {
        const double factor = kTwoPi / counts_per_revolution_;
        left_velocity =
          (static_cast<double>(sample.left_count) - static_cast<double>(last_left_count_)) *
          factor / dt;
        right_velocity =
          (static_cast<double>(sample.right_count) - static_cast<double>(last_right_count_)) *
          factor / dt;
      } else {
        // Do not turn a long serial pause into one large motion estimate.
        RCLCPP_WARN(get_logger(), "MCU sample gap %.3f s; skipping wheel velocity", dt);
      }
    }
    last_time_us_ = sample.time_us;
    last_sequence_ = sample.sequence;
    last_left_count_ = sample.left_count;
    last_right_count_ = sample.right_count;
    have_previous_ = true;

    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    joints.name = {"rear_left_wheel_joint", "rear_right_wheel_joint"};
    const double factor = kTwoPi / counts_per_revolution_;
    joints.position = {
      (static_cast<double>(sample.left_count) - static_cast<double>(left_origin_)) * factor,
      (static_cast<double>(sample.right_count) - static_cast<double>(right_origin_)) * factor};
    joints.velocity = {left_velocity, right_velocity};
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
  double max_sample_gap_{0.5};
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
  int64_t last_left_count_{0};
  int64_t last_right_count_{0};
  int64_t left_origin_{0};
  int64_t right_origin_{0};
  rclcpp::Time anchor_ros_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temperature_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<McuBridge>());
  rclcpp::shutdown();
  return 0;
}
