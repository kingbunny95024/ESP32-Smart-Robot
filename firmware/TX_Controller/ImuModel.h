#pragma once
#include <stdint.h>

namespace ImuModel {
constexpr uint8_t mpu6050 = 0x68, mpu6500 = 0x70, mpu9250 = 0x71;
inline bool hasAccelConfig2(uint8_t identity) { return identity == mpu6500 || identity == mpu9250; }
inline bool supported(uint8_t identity) { return identity == mpu6050 || hasAccelConfig2(identity); }
inline const char* name(uint8_t identity) {
  if (identity == mpu6050) return "MPU6050";
  if (identity == mpu6500) return "MPU6500";
  if (identity == mpu9250) return "MPU9250";
  if (identity == 0x73) return "MPU9255 ID";
  return identity ? "UNKNOWN ID" : "NO IMU ID";
}
inline float temperature(uint8_t identity, int16_t raw) {
  return hasAccelConfig2(identity) ? raw / 333.87f + 21.0f : raw / 340.0f + 36.53f;
}
}
