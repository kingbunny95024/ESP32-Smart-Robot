#pragma once

#include "Sensors.h"
#include "ObstacleAvoidProtocol.h"

class ObstacleAvoidController {
 public:
  void enter();
  void exit();
  void update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  void fillTelemetry(RxPacket& telemetry) const;
  int leftOutput() const { return left_; }
  int rightOutput() const { return right_; }
  bool manualDriveAllowed() const { return state_ == AVOID_MANUAL && manualArmed_; }
 private:
  AvoidState state_ = AVOID_MANUAL;
  uint8_t lastCommand_ = 0;
  bool armed_ = false, manualArmed_ = false;
  int left_ = 0, right_ = 0;
  int8_t side_ = -1;
  uint16_t turns_ = 0;
  uint32_t stateAt_ = 0, startedAt_ = 0;
  uint32_t updateAt_ = 0;
  float steer_ = 0;
  bool readRanges(const SensorSnapshot& sensors, uint32_t now, int (&mm)[5]);
  void cruise(const SensorSnapshot& sensors, int speed, int gap, uint32_t now, float dt);
  void stop(AvoidState state);
};
