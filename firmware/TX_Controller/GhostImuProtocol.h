#pragma once
#include <stdint.h>
constexpr uint8_t GHOST_IMU_PAGE = 0x80;
enum GhostImuStatus : uint8_t { GIMU_ENCODERS, GIMU_CALIBRATE, GIMU_WAIT, GIMU_TILT, GIMU_TEMPERATURE, GIMU_COMPARING, GIMU_ALIGNING, GIMU_DISAGREE };
constexpr uint8_t GHOST_IMU_ASSIST = 0x40;
inline const char* ghostImuStatusName(uint8_t status) {
  static const char* const labels[] = {"ENCODER CAL REQUIRED", "GYRO CAL REQUIRED", "IMU DATA WAIT",
    "TILT / MOTION", "TEMPERATURE SHIFT", "YAW ALIGNED", "YAW ALIGN: TURN ON FLOOR", "YAW DISAGREEMENT"};
  return status <= GIMU_DISAGREE ? labels[status] : "WAITING";
}
