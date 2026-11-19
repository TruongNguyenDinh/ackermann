#include "protocol_v1.h"

#include <math.h>
#include <string.h>

namespace protocol_v1
{
namespace
{
uint16_t read_u16_le(const uint8_t * data)
{
  return static_cast<uint16_t>(data[0]) |
         (static_cast<uint16_t>(data[1]) << 8);
}

uint32_t read_u32_le(const uint8_t * data)
{
  uint32_t value = 0;
  for (size_t i = 0; i < 4; ++i) {
    value |= static_cast<uint32_t>(data[i]) << (8U * i);
  }
  return value;
}

float read_f32_le(const uint8_t * data)
{
  const uint32_t bits = read_u32_le(data);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

void put_u16_le(uint8_t * data, uint16_t value)
{
  data[0] = static_cast<uint8_t>(value);
  data[1] = static_cast<uint8_t>(value >> 8U);
}

void put_u32_le(uint8_t * data, uint32_t value)
{
  for (size_t i = 0; i < 4; ++i) {
    data[i] = static_cast<uint8_t>(value >> (8U * i));
  }
}

void put_u64_le(uint8_t * data, uint64_t value)
{
  for (size_t i = 0; i < 8; ++i) {
    data[i] = static_cast<uint8_t>(value >> (8U * i));
  }
}

void put_f32_le(uint8_t * data, float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  put_u32_le(data, bits);
}
}  // namespace

uint16_t crc16_ccitt_false(const uint8_t * data, size_t size)
{
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8U;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint16_t>(
        (crc << 1U) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
  }
  return crc;
}

size_t cobs_encode(const uint8_t * input, size_t input_size, uint8_t * output,
                   size_t output_capacity)
{
  if (output_capacity == 0) {
    return 0;
  }
  size_t code_index = 0;
  size_t written = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < input_size; ++i) {
    if (input[i] == 0) {
      if (code_index >= output_capacity || written >= output_capacity) {
        return 0;
      }
      output[code_index] = code;
      code_index = written++;
      code = 1;
    } else {
      if (written >= output_capacity) {
        return 0;
      }
      output[written++] = input[i];
      ++code;
      if (code == 0xff) {
        output[code_index] = code;
        code_index = written++;
        code = 1;
      }
    }
  }
  if (code_index >= output_capacity) {
    return 0;
  }
  output[code_index] = code;
  return written;
}

bool cobs_decode(const uint8_t * input, size_t input_size, uint8_t * output,
                 size_t output_capacity, size_t &output_size)
{
  output_size = 0;
  size_t index = 0;
  while (index < input_size) {
    const uint8_t code = input[index++];
    if (code == 0) {
      return false;
    }
    const size_t copy_count = static_cast<size_t>(code) - 1U;
    if (index + copy_count > input_size || output_size + copy_count > output_capacity) {
      return false;
    }
    for (size_t i = 0; i < copy_count; ++i) {
      output[output_size++] = input[index++];
    }
    if (code != 0xff && index < input_size) {
      if (output_size >= output_capacity) {
        return false;
      }
      output[output_size++] = 0;
    }
  }
  return true;
}

bool parse_drive_command(const uint8_t * raw, size_t size, DriveCommand &command)
{
  if (size != kCommandRawSize || raw[0] != kVersion ||
      raw[1] != kDriveCommandType ||
      read_u16_le(raw + 20) != crc16_ccitt_false(raw, 20)) {
    return false;
  }

  DriveCommand parsed{};
  parsed.sequence = read_u32_le(raw + 2);
  parsed.left_wheel_rad_s = read_f32_le(raw + 6);
  parsed.right_wheel_rad_s = read_f32_le(raw + 10);
  parsed.center_steering_rad = read_f32_le(raw + 14);
  parsed.watchdog_ms = read_u16_le(raw + 18);
  if (!isfinite(parsed.left_wheel_rad_s) || !isfinite(parsed.right_wheel_rad_s) ||
      !isfinite(parsed.center_steering_rad) || parsed.watchdog_ms < 50 ||
      parsed.watchdog_ms > 1000) {
    return false;
  }
  command = parsed;
  return true;
}

void pack_sample(uint8_t * raw, uint32_t sequence, uint64_t sample_time_us,
                 int64_t left_count, int64_t right_count, const float accel[3],
                 const float gyro[3], const float mag[3], float temperature,
                 uint8_t flags)
{
  memset(raw, 0, kSampleRawSize);
  raw[0] = kVersion;
  raw[1] = static_cast<uint8_t>(flags & 0x03U);
  put_u32_le(raw + 2, sequence);
  put_u64_le(raw + 6, sample_time_us);
  put_u64_le(raw + 14, static_cast<uint64_t>(left_count));
  put_u64_le(raw + 22, static_cast<uint64_t>(right_count));
  for (size_t i = 0; i < 3; ++i) {
    put_f32_le(raw + 30 + 4 * i, accel[i]);
    put_f32_le(raw + 42 + 4 * i, gyro[i]);
    put_f32_le(raw + 54 + 4 * i, mag[i]);
  }
  put_f32_le(raw + 66, temperature);
  put_u16_le(raw + 70, crc16_ccitt_false(raw, 70));
}
}  // namespace protocol_v1
