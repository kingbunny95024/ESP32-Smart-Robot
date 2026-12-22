#pragma once
#include "Sensors.h"
#include "CalibrationData.h"
#include "GhostImuProtocol.h"
#include "PlanarYaw.h"

// Diagnostic sidecar only: no output from this class is used to drive motors.
class GhostImuTest {
 public:
  void reset();
  void update(const SensorSnapshot& sensors, const CalibrationData& data, uint32_t now);
  void fillTelemetry(RxPacket& telemetry) const;
 private:
  bool seeded_ = false;
  uint32_t sampleAt_ = 0;
  int32_t previous_[2]{};
  float encoder_ = 0, gyro_ = 0, fused_ = 0;
  PlanarYaw yaw_;
  uint8_t status_ = GIMU_ENCODERS;
};
