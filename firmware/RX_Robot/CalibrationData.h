#pragma once
#include "Config.h"
#include <math.h>
#include <stddef.h>
#include "ImuModel.h"

constexpr uint32_t CAL_ENCODERS = 1, CAL_GYRO = 2;
// Preserve the 32-byte NVS format. Formerly-unused flag bits bind gyro bias to
// its device family; profiles without a tag came from the MPU6050-only driver.
constexpr uint32_t CAL_IMU_ID_MASK = 0x00FF0000;
struct CalibrationData {
  uint32_t magic = 0x43414C31, version = 1;
  uint32_t hardware = (static_cast<uint32_t>(PIN_MOTOR_LEFT_PWM) << 24) |
      (static_cast<uint32_t>(PIN_MOTOR_RIGHT_PWM) << 16) |
      (static_cast<uint32_t>(LEFT_ENCODER_MUX_CHANNEL) << 8) | RIGHT_ENCODER_MUX_CHANNEL;
  int8_t sign[2] = {1, 1};
  uint8_t encoderForMotor[2] = {0, 1};
  uint32_t flags = 0;
  float gyroBiasDps = 0, gyroTemperatureC = 25;
  uint32_t checksum = 0;
};
static_assert(sizeof(CalibrationData) == 32, "Calibration format changed");
inline uint32_t calibrationChecksum(const CalibrationData& data) {
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&data);
  uint32_t hash = 2166136261U;
  for (size_t i = 0; i < offsetof(CalibrationData, checksum); ++i) hash = (hash ^ bytes[i]) * 16777619U;
  return hash;
}
inline bool calibrationValid(const CalibrationData& d) {
  const CalibrationData expected;
  return d.magic == expected.magic && d.version == expected.version && d.hardware == expected.hardware &&
      (d.flags & ~(CAL_ENCODERS | CAL_GYRO | CAL_IMU_ID_MASK)) == 0 &&
      (((d.flags & CAL_IMU_ID_MASK) == 0) || ImuModel::supported(static_cast<uint8_t>(d.flags >> 16))) &&
      (d.sign[0] == 1 || d.sign[0] == -1) && (d.sign[1] == 1 || d.sign[1] == -1) &&
      d.encoderForMotor[0] < 2 && d.encoderForMotor[1] < 2 && d.encoderForMotor[0] != d.encoderForMotor[1] &&
      isfinite(d.gyroBiasDps) && fabsf(d.gyroBiasDps) <= 25 &&
      isfinite(d.gyroTemperatureC) && d.gyroTemperatureC >= -20 && d.gyroTemperatureC <= 85 &&
      d.checksum == calibrationChecksum(d);
}
inline bool calibrationGyroMatches(const CalibrationData& data, uint8_t identity) {
  uint8_t savedId = static_cast<uint8_t>((data.flags & CAL_IMU_ID_MASK) >> 16);
  if (savedId == 0) savedId = ImuModel::mpu6050;
  return (data.flags & CAL_GYRO) && savedId == identity;
}
