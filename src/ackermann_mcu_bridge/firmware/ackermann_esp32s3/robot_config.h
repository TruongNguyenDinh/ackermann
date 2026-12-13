#pragma once

#include <Arduino.h>

// ESP32-S3-N16R8 GPIO wiring supplied for this robot.
namespace robot_config
{
constexpr int kServoPin = 41;
constexpr int kMotor2DirPin = 7;
constexpr int kMotor2PwmPin = 6;
constexpr int kMotor1DirPin = 5;
constexpr int kMotor1PwmPin = 4;

constexpr int kLeftEncoderA = 18;
constexpr int kLeftEncoderB = 17;
constexpr int kRightEncoderA = 16;
constexpr int kRightEncoderB = 15;

constexpr int kImuSclPin = 9;
constexpr int kImuSdaPin = 8;
constexpr int kImuNcsPin = 1;
// AD0 pin level: 0=GND -> I2C address 0x68; 1=HIGH -> 0x69.
constexpr uint8_t kImuAd0 = 0;

constexpr int kPiUartRxPin = 10;  // ESP32 RX <- Pi GPIO14 / TXD.
constexpr int kPiUartTxPin = 11;  // ESP32 TX -> Pi GPIO15 / RXD.

constexpr uint32_t kUartBaud = 460800;
constexpr uint32_t kImuI2cHz = 400000;
constexpr float kImuAccelFilterAlpha = 0.20F;  // EMA at 100 Hz; lower is smoother.
constexpr uint32_t kSamplePeriodUs = 10000;  // 100 Hz telemetry.
constexpr uint32_t kControlPeriodUs = 10000;  // Motor command update at 100 Hz.

constexpr uint32_t kMotorPwmHz = 20000;
constexpr uint8_t kMotorPwmResolutionBits = 10;
constexpr uint16_t kMotorPwmMax = (1U << kMotorPwmResolutionBits) - 1U;
constexpr uint16_t kMotorPwmLimit = 800;  // Conservative initial output limit.
// Lowest duty sent for a moving command (|target| above the deadband). Default 0
// keeps the original linear mapping. Measure on blocks: raise USB test speed
// until the wheels just turn, then set this slightly below that duty.
constexpr uint16_t kMotorPwmMin = 0;
static_assert(kMotorPwmMin < kMotorPwmLimit, "kMotorPwmMin must be below kMotorPwmLimit");
constexpr float kMaxWheelSpeedRadS = 20.0F;  // Matches the Pi bridge clamp.
constexpr float kWheelDeadbandRadS = 0.05F;

// USB bench-test inputs are normalized; geometry matches the ROS kinematics.
constexpr float kUsbMaxBodySpeedMs = 1.5F;
constexpr float kUsbWheelbaseM = 0.3187F;
constexpr float kUsbRearTrackM = 0.3118F;
constexpr float kUsbWheelRadiusM = 0.063F;
constexpr uint16_t kUsbTestTimeoutMs = 1000;

// Set these to -1 if a motor or encoder direction is reversed on the real car.
constexpr int kMotor1DirectionSign = 1;
constexpr int kMotor2DirectionSign = 1;
constexpr int kLeftEncoderSign = 1;
constexpr int kRightEncoderSign = 1;

// Steering calibration supplied by the user. ROS delta > 0 means turn left.
constexpr float kMaxSteeringRad = 0.436332F;  // 25 degrees, measured on the car.
constexpr int kServoPulseLeftUs = 1950;
constexpr int kServoPulseCenterUs = 1575;
constexpr int kServoPulseRightUs = 1200;

constexpr float kCountsPerWheelRevolution = 27000.0F;
constexpr float kGyroCalibrationStationaryDps = 5.0F;
constexpr uint16_t kGyroCalibrationSamples = 200;
constexpr uint16_t kCommandWatchdogDefaultMs = 200;
constexpr uint16_t kCommandWatchdogMinMs = 50;
constexpr uint16_t kCommandWatchdogMaxMs = 1000;

// Change these signs after confirming the installed IMU orientation against imu_link.
constexpr float kImuAccelSignX = 1.0F;
constexpr float kImuAccelSignY = 1.0F;
constexpr float kImuAccelSignZ = 1.0F;
constexpr float kImuGyroSignX = 1.0F;
constexpr float kImuGyroSignY = 1.0F;
constexpr float kImuGyroSignZ = 1.0F;

// Magnetometer values remain invalid until hard/soft-iron calibration is performed.
constexpr bool kPublishMagnetometer = false;
}  // namespace robot_config
