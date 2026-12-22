#pragma once
#include "Sensors.h"
#include "SensorTestProtocol.h"

class SensorTestController {
 public:
  void enter() { valid_ = false; }
  void update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  void fillTelemetry(RxPacket& telemetry) const;
 private:
  SensorSnapshot sensors_{};
  uint32_t now_ = 0;
  uint8_t page_ = 0;
  bool valid_ = false;
  void fillImu(RxPacket& telemetry) const;
  void fillTof(RxPacket& telemetry) const;
  void fillWheels(RxPacket& telemetry) const;
};
