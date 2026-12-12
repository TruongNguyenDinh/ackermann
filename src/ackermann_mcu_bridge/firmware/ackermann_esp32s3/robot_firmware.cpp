#include <Arduino.h>
#include <esp_arduino_version.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#include "protocol_v1.h"
#include "robot_config.h"

using namespace robot_config;

namespace
{
using namespace protocol_v1;

HardwareSerial PiSerial(1);

// Servo PWM channel for esp32 core 2.x (core 3.x picks a channel itself).
// On core 2.x analogWrite() takes channels from 7 downward for the motors
// (motor 1 = 7, motor 2 = 6, both on LEDC timer 3). Channel 0 uses timer 0,
// so the servo never shares a channel or a timer with a motor.
constexpr uint8_t kServoLedcChannel = 0;
bool servoPwmReady = false;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile int64_t leftEncoderCount = 0;
volatile int64_t rightEncoderCount = 0;

struct EncoderIsrArgs
{
  int pin_a;
  int pin_b;
  int sign;
  volatile int64_t * count;
};

EncoderIsrArgs leftEncoderArgs{
  kLeftEncoderA, kLeftEncoderB, kLeftEncoderSign, &leftEncoderCount};
EncoderIsrArgs rightEncoderArgs{
  kRightEncoderA, kRightEncoderB, kRightEncoderSign, &rightEncoderCount};

uint8_t rxFrame[kMaxEncodedSize];
size_t rxFrameSize = 0;
bool discardRxFrame = false;
uint32_t telemetrySequence = 0;
uint32_t lastCommandSequence = 0;
bool haveCommandSequence = false;
DriveCommand currentCommand{};
uint32_t lastCommandAtMs = 0;
bool haveCommand = false;
bool usbTestMode = false;
uint32_t lastSampleAtUs = 0;
uint32_t lastControlAtUs = 0;
uint32_t lastUsbStatusAtMs = 0;
uint32_t lastImuRetryAtMs = 0;
static_assert(kImuAd0 == 0 || kImuAd0 == 1,
              "kImuAd0 is the AD0 pin level (0 or 1), not address 0x68/0x69");
bool imuReady = false;
const char * imuStage = "not_initialized";
uint32_t imuReadCount = 0;
uint32_t imuReadErrorCount = 0;
uint32_t imuConsecutiveErrors = 0;
constexpr uint32_t kImuMaxConsecutiveErrors = 10;  // 10 samples = 0.1 s at 100 Hz.
uint32_t gyroCalibrationRejectCount = 0;
float lastRawGyroDps[3] = {};
float filteredAccel[3] = {};
bool accelFilterInitialized = false;
bool gyroBiasReady = false;
uint16_t gyroBiasCount = 0;
float gyroBiasDps[3] = {0.0F, 0.0F, 0.0F};

void IRAM_ATTR encoderAChanged(void * argument)
{
  auto * args = static_cast<EncoderIsrArgs *>(argument);
  const int a = gpio_get_level(static_cast<gpio_num_t>(args->pin_a));
  const int b = gpio_get_level(static_cast<gpio_num_t>(args->pin_b));
  const int delta = ((a != b) ? 1 : -1) * args->sign;
  portENTER_CRITICAL_ISR(&encoderMux);
  *args->count += delta;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void logUsb(const char * message)
{
  Serial.println(message);
}

void writeSteeringPulse(int pulseUs)
{
  if (!servoPwmReady) {
    return;
  }
  const int limitedPulse = constrain(pulseUs, kServoPulseRightUs, kServoPulseLeftUs);
  const uint32_t duty = static_cast<uint32_t>(limitedPulse) * 16383U / 20000U;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(kServoPin, duty);
#else
  ledcWrite(kServoLedcChannel, duty);
#endif
}

void stopMotors()
{
  analogWrite(kMotor1PwmPin, 0);
  analogWrite(kMotor2PwmPin, 0);
}

constexpr uint8_t kImuRegisterBankSelect = 0x7F;
constexpr uint8_t kImuWhoAmIRegister = 0x00;
constexpr uint8_t kImuPowerManagement1Register = 0x06;
constexpr uint8_t kImuPowerManagement2Register = 0x07;
constexpr uint8_t kImuAccelOutputRegister = 0x2D;
constexpr uint8_t kImuWhoAmIValue = 0xEA;
constexpr size_t kImuSampleBytes = 14;  // accel XYZ, gyro XYZ, temperature.
constexpr uint8_t kImuAddress = kImuAd0 ? 0x69 : 0x68;

bool writeImuRegister(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readImuRegisters(uint8_t firstRegister, uint8_t * output, size_t length)
{
  Wire.beginTransmission(kImuAddress);
  Wire.write(firstRegister);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const size_t received = Wire.requestFrom(kImuAddress, static_cast<uint8_t>(length));
  if (received != length) {
    while (Wire.available() > 0) { Wire.read(); }
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    if (Wire.available() <= 0) {
      return false;
    }
    output[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

int16_t readSignedBigEndian(const uint8_t * bytes)
{
  const uint16_t value = (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
  return static_cast<int16_t>(value);
}

bool initImu()
{
  pinMode(kImuNcsPin, INPUT_PULLUP);
  pinMode(kImuSdaPin, INPUT_PULLUP);
  pinMode(kImuSclPin, INPUT_PULLUP);
  Wire.begin(kImuSdaPin, kImuSclPin, kImuI2cHz);
  Wire.setClock(kImuI2cHz);

  uint8_t whoAmI = 0xFF;
  if (!writeImuRegister(kImuRegisterBankSelect, 0x00) ||
      !readImuRegisters(kImuWhoAmIRegister, &whoAmI, 1) ||
      whoAmI != kImuWhoAmIValue) {
    imuReady = false;
    imuStage = "init_failed";
    Serial.printf("IMU init failed: address=0x%02X; WHO_AM_I=0x%02X\n",
      kImuAddress, whoAmI);
    return false;
  }

  // Match the known-working direct-register test. The reset range is +/-2 g
  // and +/-250 dps: 16384 LSB/g and 131 LSB/(degree/s).
  if (!writeImuRegister(kImuPowerManagement1Register, 0x01)) {
    imuReady = false;
    imuStage = "init_failed";
    Serial.println("IMU init failed: could not wake sensor");
    return false;
  }
  delay(20);
  if (!writeImuRegister(kImuPowerManagement2Register, 0x00)) {
    imuReady = false;
    imuStage = "init_failed";
    Serial.println("IMU init failed: could not enable accel/gyro axes");
    return false;
  }

  logUsb("ICM-20948 online; direct register sampling; accel EMA enabled");
  imuReady = true;
  imuConsecutiveErrors = 0;
  accelFilterInitialized = false;
  if (gyroBiasReady) {
    // Reconnected after read errors: the old gyro bias is still valid, so do
    // not stop the car to calibrate again.
    imuStage = "reconnected";
    logUsb("ICM-20948 reconnected; keeping previous gyro calibration");
    return true;
  }
  imuStage = "calibrating";
  gyroBiasCount = 0;
  gyroBiasDps[0] = gyroBiasDps[1] = gyroBiasDps[2] = 0.0F;
  logUsb("ICM-20948 online; calibrating gyro while stationary");
  return true;
}

void beginGyroCalibration()
{
  const float sample[3] = {
    lastRawGyroDps[0], lastRawGyroDps[1], lastRawGyroDps[2]};
  if (!isfinite(sample[0]) || !isfinite(sample[1]) || !isfinite(sample[2]) ||
      fabsf(sample[0]) > kGyroCalibrationStationaryDps ||
      fabsf(sample[1]) > kGyroCalibrationStationaryDps ||
      fabsf(sample[2]) > kGyroCalibrationStationaryDps) {
    ++gyroCalibrationRejectCount;
    imuStage = "calibration_rejected";
    gyroBiasCount = 0;
    gyroBiasDps[0] = gyroBiasDps[1] = gyroBiasDps[2] = 0.0F;
    return;
  }
  for (size_t i = 0; i < 3; ++i) {
    gyroBiasDps[i] += sample[i];
  }
  ++gyroBiasCount;
  if (gyroBiasCount >= kGyroCalibrationSamples) {
    for (float & bias : gyroBiasDps) {
      bias /= static_cast<float>(gyroBiasCount);
    }
    gyroBiasReady = true;
    logUsb("Gyro bias calibration complete");
  }
}

void setMotor(int dirPin, int pwmPin, float targetRadS, int polarity)
{
  if (!haveCommand || (!gyroBiasReady && !usbTestMode) ||
      static_cast<uint32_t>(millis() - lastCommandAtMs) >= currentCommand.watchdog_ms ||
      !isfinite(targetRadS) || fabsf(targetRadS) < kWheelDeadbandRadS) {
    analogWrite(pwmPin, 0);
    return;
  }
  const float limited = constrain(targetRadS, -kMaxWheelSpeedRadS, kMaxWheelSpeedRadS);
  const bool forward = (limited * static_cast<float>(polarity)) >= 0.0F;
  digitalWrite(dirPin, forward ? HIGH : LOW);
  const float fraction = fabsf(limited) / kMaxWheelSpeedRadS;
  // Map any command above the deadband onto [kMotorPwmMin, kMotorPwmLimit] so
  // low Nav2 speeds still overcome motor/gear friction.
  const uint32_t duty = kMotorPwmMin + static_cast<uint32_t>(
    fraction * static_cast<float>(kMotorPwmLimit - kMotorPwmMin));
  analogWrite(pwmPin, static_cast<uint16_t>(
    duty > kMotorPwmLimit ? kMotorPwmLimit : duty));
}

void updateActuators()
{
  const bool fresh = haveCommand &&
    static_cast<uint32_t>(millis() - lastCommandAtMs) < currentCommand.watchdog_ms;
  if (!fresh || (!gyroBiasReady && !usbTestMode)) {
    stopMotors();
    writeSteeringPulse(kServoPulseCenterUs);
    return;
  }

  setMotor(kMotor1DirPin, kMotor1PwmPin, currentCommand.left_wheel_rad_s,
           kMotor1DirectionSign);
  setMotor(kMotor2DirPin, kMotor2PwmPin, currentCommand.right_wheel_rad_s,
           kMotor2DirectionSign);

  const float delta = constrain(
    currentCommand.center_steering_rad, -kMaxSteeringRad, kMaxSteeringRad);
  // ROS delta is positive-left. The user's servo equation uses u positive-right:
  // pulse = 1575 - 375*u, where u = -delta / max_delta.
  const float normalizedRight = -delta / kMaxSteeringRad;
  const int pulse = static_cast<int>(lroundf(
    kServoPulseCenterUs - 375.0F * normalizedRight));
  writeSteeringPulse(pulse);
}

void acceptCommandFrame()
{
  if (usbTestMode) {
    return;  // USB test owns actuators until the user sends pi.
  }
  uint8_t raw[kCommandRawSize + 1];
  size_t rawSize = 0;
  DriveCommand command{};
  if (!cobs_decode(rxFrame, rxFrameSize, raw, sizeof(raw), rawSize) ||
      !parse_drive_command(raw, rawSize, command)) {
    return;
  }
  const bool previousCommandFresh = haveCommand &&
    static_cast<uint32_t>(millis() - lastCommandAtMs) < currentCommand.watchdog_ms;
  if (haveCommandSequence && previousCommandFresh &&
      static_cast<uint32_t>(command.sequence - lastCommandSequence) > 0x80000000U) {
    return;
  }
  lastCommandSequence = command.sequence;
  haveCommandSequence = true;
  currentCommand = command;
  lastCommandAtMs = millis();
  haveCommand = true;
}

void pollPiUart()
{
  while (PiSerial.available() > 0) {
    const int input = PiSerial.read();
    if (input < 0) {
      break;
    }
    const uint8_t byte = static_cast<uint8_t>(input);
    if (byte == 0) {
      if (!discardRxFrame && rxFrameSize > 0) {
        acceptCommandFrame();
      }
      rxFrameSize = 0;
      discardRxFrame = false;
    } else if (!discardRxFrame) {
      if (rxFrameSize < sizeof(rxFrame)) {
        rxFrame[rxFrameSize++] = byte;
      } else {
        rxFrameSize = 0;
        discardRxFrame = true;
      }
    }
  }
}

void snapshotEncoders(int64_t & left, int64_t & right)
{
  portENTER_CRITICAL(&encoderMux);
  left = leftEncoderCount;
  right = rightEncoderCount;
  portEXIT_CRITICAL(&encoderMux);
}

void readImu(float accel[3], float gyro[3], float mag[3], float & temperature,
             bool & valid, bool & magValid)
{
  accel[0] = accel[1] = accel[2] = 0.0F;
  gyro[0] = gyro[1] = gyro[2] = 0.0F;
  mag[0] = mag[1] = mag[2] = 0.0F;
  temperature = 0.0F;
  valid = false;
  magValid = false;
  if (!imuReady) {
    return;  // Keep the failing initialization step in imuStage.
  }
  uint8_t bytes[kImuSampleBytes] = {};
  if (!readImuRegisters(kImuAccelOutputRegister, bytes, sizeof(bytes))) {
    ++imuReadErrorCount;
    imuStage = "i2c_read_failed";
    // Many failures in a row (e.g. a loose cable): mark the IMU as lost so
    // loop() runs initImu() again once per second.
    if (++imuConsecutiveErrors >= kImuMaxConsecutiveErrors) {
      imuReady = false;
      imuStage = "lost_reconnecting";
    }
    return;
  }
  imuConsecutiveErrors = 0;
  ++imuReadCount;
  const int16_t rawAccel[3] = {
    readSignedBigEndian(&bytes[0]), readSignedBigEndian(&bytes[2]),
    readSignedBigEndian(&bytes[4])};
  const int16_t rawGyro[3] = {
    readSignedBigEndian(&bytes[6]), readSignedBigEndian(&bytes[8]),
    readSignedBigEndian(&bytes[10])};
  for (size_t i = 0; i < 3; ++i) {
    lastRawGyroDps[i] = static_cast<float>(rawGyro[i]) / 131.0F;
  }

  constexpr float kAccelRawToMetersPerSecondSquared = 9.80665F / 16384.0F;
  constexpr float kDegreesToRadians = 0.017453292519943295F;
  const float accelSample[3] = {
    static_cast<float>(rawAccel[0]) * kAccelRawToMetersPerSecondSquared * kImuAccelSignX,
    static_cast<float>(rawAccel[1]) * kAccelRawToMetersPerSecondSquared * kImuAccelSignY,
    static_cast<float>(rawAccel[2]) * kAccelRawToMetersPerSecondSquared * kImuAccelSignZ};
  if (!accelFilterInitialized) {
    memcpy(filteredAccel, accelSample, sizeof(filteredAccel));
    accelFilterInitialized = true;
  } else {
    for (size_t i = 0; i < 3; ++i) {
      filteredAccel[i] += kImuAccelFilterAlpha * (accelSample[i] - filteredAccel[i]);
    }
  }

  if (!gyroBiasReady) {
    imuStage = "calibrating";
    beginGyroCalibration();
    return;
  }

  memcpy(accel, filteredAccel, sizeof(filteredAccel));
  gyro[0] = (lastRawGyroDps[0] - gyroBiasDps[0]) * kDegreesToRadians * kImuGyroSignX;
  gyro[1] = (lastRawGyroDps[1] - gyroBiasDps[1]) * kDegreesToRadians * kImuGyroSignY;
  gyro[2] = (lastRawGyroDps[2] - gyroBiasDps[2]) * kDegreesToRadians * kImuGyroSignZ;
  const int16_t rawTemperature = readSignedBigEndian(&bytes[12]);
  temperature = static_cast<float>(rawTemperature) / 333.87F + 21.0F;
  valid = isfinite(accel[0]) && isfinite(accel[1]) && isfinite(accel[2]) &&
          isfinite(gyro[0]) && isfinite(gyro[1]) && isfinite(gyro[2]) &&
          isfinite(temperature);
  imuStage = valid ? "valid" : "nonfinite_sample";
  // The tested I2C block covers accel, gyro and temperature only. Keep the
  // magnetometer invalid until its separate auxiliary-I2C path is implemented.
}

// USB diagnostics use cached samples; reading USB does not consume IMU samples.
bool usbImuSampleValid = false;
float usbAccel[3] = {};
float usbGyro[3] = {};
float usbTemperature = 0.0F;
uint32_t usbImuSampleAtMs = 0;
char usbCommand[32] = {};
size_t usbCommandSize = 0;
bool usbDiscardCommand = false;

void sendTelemetry()
{
  int64_t leftCount = 0;
  int64_t rightCount = 0;
  snapshotEncoders(leftCount, rightCount);

  float accel[3], gyro[3], mag[3], temperature;
  bool imuValid, magValid;
  readImu(accel, gyro, mag, temperature, imuValid, magValid);
  if (imuValid) {
    memcpy(usbAccel, accel, sizeof(usbAccel));
    memcpy(usbGyro, gyro, sizeof(usbGyro));
    usbTemperature = temperature;
    usbImuSampleAtMs = millis();
    usbImuSampleValid = true;
  }
  const uint8_t flags = static_cast<uint8_t>((imuValid ? 0x01 : 0x00) |
                                             (magValid ? 0x02 : 0x00));
  uint8_t raw[kSampleRawSize];
  pack_sample(raw, telemetrySequence++, static_cast<uint64_t>(esp_timer_get_time()),
              leftCount, rightCount, accel, gyro, mag, temperature, flags);
  uint8_t encoded[kSampleRawSize + 2];
  const size_t encodedSize = cobs_encode(raw, sizeof(raw), encoded, sizeof(encoded));
  if (encodedSize == 0) {
    return;
  }
  PiSerial.write(encoded, encodedSize);
  PiSerial.write(static_cast<uint8_t>(0));
}

void reportUsbStatus()
{
  Serial.print("MCU alive; IMU=");
  Serial.print(imuReady ? "ready" : "not detected");
  Serial.print("; gyro=");
  Serial.print(gyroBiasReady ? "calibrated" : "calibrating");
  Serial.print("; command=");
  Serial.println(haveCommand ? "received" : "waiting");
  Serial.printf("IMU diag: stage=%s; reads=%lu; read_errors=%lu; "
    "calibration=%u/%u; rejected=%lu; raw_gyro_dps=%.3f,%.3f,%.3f\n",
    imuStage, static_cast<unsigned long>(imuReadCount),
    static_cast<unsigned long>(imuReadErrorCount), static_cast<unsigned>(gyroBiasCount),
    static_cast<unsigned>(kGyroCalibrationSamples),
    static_cast<unsigned long>(gyroCalibrationRejectCount),
    lastRawGyroDps[0], lastRawGyroDps[1], lastRawGyroDps[2]);
}
void stopUsbTest()
{
  haveCommand = false;
  stopMotors();
  writeSteeringPulse(kServoPulseCenterUs);
}

bool parseUsbDrive(const char * text, float & speed, float & steering)
{
  char * end;
  speed = strtof(text, &end);
  if (end == text || !isfinite(speed)) { return false; }
  while (isspace(static_cast<unsigned char>(*end))) { ++end; }
  if (*end != ',') { return false; }
  const char * second = end + 1;
  steering = strtof(second, &end);
  if (end == second || !isfinite(steering)) { return false; }
  while (isspace(static_cast<unsigned char>(*end))) { ++end; }
  return *end == '\0' && fabsf(speed) <= 1.0F && fabsf(steering) <= 1.0F;
}

void acceptUsbDrive(float speed, float steering)
{
  usbTestMode = true;
  const float velocity = speed * kUsbMaxBodySpeedMs;
  const float delta = -steering * kMaxSteeringRad;  // USB positive-right.
  const float factor = kUsbRearTrackM / (2.0F * kUsbWheelbaseM) * tanf(delta);
  float left = velocity / kUsbWheelRadiusM * (1.0F - factor);
  float right = velocity / kUsbWheelRadiusM * (1.0F + factor);
  // Scale both together to preserve the requested curvature at the output limit.
  const float peak = fmaxf(fabsf(left), fabsf(right));
  const float scale = peak > kMaxWheelSpeedRadS ? kMaxWheelSpeedRadS / peak : 1.0F;
  left *= scale;
  right *= scale;
  currentCommand = {};
  currentCommand.left_wheel_rad_s = left;
  currentCommand.right_wheel_rad_s = right;
  currentCommand.center_steering_rad = delta;
  currentCommand.watchdog_ms = kUsbTestTimeoutMs;
  lastCommandAtMs = millis();
  haveCommand = true;
  updateActuators();
  Serial.printf("USB TEST: requested v=%.3f m/s; servo=%d us; "
    "wheel targets=%.3f,%.3f rad/s; scale=%.3f; stop after %u ms\n",
    velocity, static_cast<int>(lroundf(kServoPulseCenterUs - 375.0F * steering)),
    left, right, scale, static_cast<unsigned>(kUsbTestTimeoutMs));
}

void handleUsbCommand()
{
  float speed, steering;
  if (parseUsbDrive(usbCommand, speed, steering)) {
    acceptUsbDrive(speed, steering);
    return;
  }
  if (strcmp(usbCommand, "stop") == 0) {
    usbTestMode = true;
    stopUsbTest();
    Serial.println("Stopped; USB test mode. Send pi to restore Pi control.");
    return;
  }
  if (strcmp(usbCommand, "pi") == 0) {
    stopUsbTest();
    haveCommandSequence = false;
    usbTestMode = false;
    Serial.println("Pi control enabled; waiting for a new UART command.");
    return;
  }

  if (strcmp(usbCommand, "status") == 0) {
    reportUsbStatus();
    const bool fresh = haveCommand &&
      static_cast<uint32_t>(millis() - lastCommandAtMs) < currentCommand.watchdog_ms;
    Serial.println(usbTestMode ? "Control=USB TEST (IMU interlock bypassed)" : "Control=Pi");
    Serial.printf("Active command fresh=%s; telemetry sequence=%lu; gyro samples=%u\n",
      fresh ? "yes" : "no", static_cast<unsigned long>(telemetrySequence),
      static_cast<unsigned>(gyroBiasCount));
  } else if (strcmp(usbCommand, "encoders") == 0) {
    int64_t left, right;
    snapshotEncoders(left, right);
    Serial.printf("Encoder counts: left=%lld right=%lld\n",
      static_cast<long long>(left), static_cast<long long>(right));
  } else if (strcmp(usbCommand, "imu") == 0) {
    if (!usbImuSampleValid) {
      Serial.println("No valid IMU sample yet. Check wiring and gyro calibration.");
    } else {
      Serial.printf("IMU last valid sample age=%lu ms; accel[m/s2]=%.4f,%.4f,%.4f; "
        "gyro[rad/s]=%.5f,%.5f,%.5f; temperature[C]=%.2f\n",
        static_cast<unsigned long>(millis() - usbImuSampleAtMs),
        usbAccel[0], usbAccel[1], usbAccel[2],
        usbGyro[0], usbGyro[1], usbGyro[2], usbTemperature);
    }
  } else {
    if (usbTestMode && strcmp(usbCommand, "help") != 0) { stopUsbTest(); }
    Serial.println("USB commands: v,u in [-1,1] | stop | pi | status | imu | encoders | help");
  }
}

void pollUsbSerial()
{
  // Bound work per loop so incoming USB text cannot monopolize control updates.
  for (size_t i = 0; i < 64 && Serial.available() > 0; ++i) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (!usbDiscardCommand && usbCommandSize > 0) {
        usbCommand[usbCommandSize] = '\0';
        handleUsbCommand();
      }
      usbCommandSize = 0;
      usbDiscardCommand = false;
    } else if (!usbDiscardCommand) {
      if (usbCommandSize < sizeof(usbCommand) - 1) {
        usbCommand[usbCommandSize++] = c;
      } else {
        if (usbTestMode) { stopUsbTest(); }
        usbDiscardCommand = true;
      }
    }
  }
}
}  // namespace

void setup()
{
  Serial.begin(115200);  // USB test/diagnostics; never share text on Pi UART.

  pinMode(kMotor1DirPin, OUTPUT);
  pinMode(kMotor2DirPin, OUTPUT);
  pinMode(kMotor1PwmPin, OUTPUT);
  pinMode(kMotor2PwmPin, OUTPUT);
  digitalWrite(kMotor1DirPin, LOW);
  digitalWrite(kMotor2DirPin, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  analogWriteFrequency(kMotor1PwmPin, kMotorPwmHz);
  analogWriteFrequency(kMotor2PwmPin, kMotorPwmHz);
  analogWriteResolution(kMotor1PwmPin, kMotorPwmResolutionBits);
  analogWriteResolution(kMotor2PwmPin, kMotorPwmResolutionBits);
#else
  analogWriteFrequency(kMotorPwmHz);
  analogWriteResolution(kMotorPwmResolutionBits);
#endif
  analogWrite(kMotor1PwmPin, 0);
  analogWrite(kMotor2PwmPin, 0);

  // Motors are already stopped. Allow the USB monitor to reconnect after reset.
  const uint32_t usbWaitStarted = millis();
  while (!Serial && static_cast<uint32_t>(millis() - usbWaitStarted) < 2000U) {
    delay(10);
  }
  Serial.println("BOOT 1: motor PWM initialized; outputs stopped");
  Serial.printf("Arduino core %d.%d.%d; USB mode=%d CDC=%d\n",
    ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH,
    ARDUINO_USB_MODE, ARDUINO_USB_CDC_ON_BOOT);
  Serial.println("BOOT 2: configuring servo PWM GPIO41 at 50Hz");
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  // ESP32-S3 PWM is at most 14 bits; asking for 16 makes the attach fail.
  servoPwmReady = ledcAttach(kServoPin, 50, 14);
#else
  servoPwmReady = ledcSetup(kServoLedcChannel, 50, 14) > 0.0;
  if (servoPwmReady) { ledcAttachPin(kServoPin, kServoLedcChannel); }
#endif
  Serial.printf("BOOT 2 result: servo PWM %s\n", servoPwmReady ? "ready" : "FAILED");
  if (!servoPwmReady) {
    Serial.println("WARNING: steering output unavailable; continuing UART and sensor startup");
  }
  writeSteeringPulse(kServoPulseCenterUs);

  Serial.println("BOOT 3: initializing encoder GPIOs");
  pinMode(kImuNcsPin, INPUT_PULLUP);
  pinMode(kLeftEncoderA, INPUT_PULLUP);
  pinMode(kLeftEncoderB, INPUT_PULLUP);
  pinMode(kRightEncoderA, INPUT_PULLUP);
  pinMode(kRightEncoderB, INPUT_PULLUP);
  attachInterruptArg(kLeftEncoderA, encoderAChanged, &leftEncoderArgs, CHANGE);
  attachInterruptArg(kRightEncoderA, encoderAChanged, &rightEncoderArgs, CHANGE);

  Serial.println("BOOT 4: initializing Pi UART");
  PiSerial.begin(kUartBaud, SERIAL_8N1, kPiUartRxPin, kPiUartTxPin);
  Serial.println("BOOT 5: initializing IMU");
  initImu();
  Serial.println("BOOT 6: setup complete; send help + newline");
  const uint32_t now = micros();
  lastSampleAtUs = now;
  lastControlAtUs = now;
  logUsb("MCU bridge firmware started; motor outputs held at zero until gyro calibration and fresh command");
}

void loop()
{
  pollPiUart();
  pollUsbSerial();

  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - lastUsbStatusAtMs) >= 1000U) {
    lastUsbStatusAtMs = nowMs;
    reportUsbStatus();
  }
  if (!imuReady && static_cast<uint32_t>(nowMs - lastImuRetryAtMs) >= 1000U) {
    lastImuRetryAtMs = nowMs;
    initImu();
  }

  const uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastControlAtUs) >= kControlPeriodUs) {
    lastControlAtUs += kControlPeriodUs;
    updateActuators();
  }
  if (static_cast<uint32_t>(nowUs - lastSampleAtUs) >= kSamplePeriodUs) {
    lastSampleAtUs += kSamplePeriodUs;
    sendTelemetry();
  }
  if (!haveCommand ||
      static_cast<uint32_t>(nowMs - lastCommandAtMs) >= currentCommand.watchdog_ms) {
    stopMotors();
  }
  delay(1);
}
