#pragma once

#include <stddef.h>
#include <stdint.h>

namespace protocol_v1
{
constexpr uint8_t kVersion = 1;
constexpr uint8_t kDriveCommandType = 0x10;
constexpr size_t kSampleRawSize = 72;
constexpr size_t kCommandRawSize = 22;
constexpr size_t kMaxEncodedSize = 128;

struct DriveCommand
{
  uint32_t sequence;
  float left_wheel_rad_s;
  float right_wheel_rad_s;
  float center_steering_rad;
  uint16_t watchdog_ms;
};

uint16_t crc16_ccitt_false(const uint8_t * data, size_t size);
size_t cobs_encode(const uint8_t * input, size_t input_size, uint8_t * output,
                   size_t output_capacity);
bool cobs_decode(const uint8_t * input, size_t input_size, uint8_t * output,
                 size_t output_capacity, size_t &output_size);
bool parse_drive_command(const uint8_t * raw, size_t size, DriveCommand &command);
void pack_sample(uint8_t * raw, uint32_t sequence, uint64_t sample_time_us,
                 int64_t left_count, int64_t right_count, const float accel[3],
                 const float gyro[3], const float mag[3], float temperature,
                 uint8_t flags);
}  // namespace protocol_v1
