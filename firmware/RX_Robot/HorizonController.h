#pragma once
#include "Sensors.h"
#include "CalibrationData.h"
#include "HorizonProtocol.h"
#include "PlanarYaw.h"
#include "ImuSpeedTrial.h"
extern "C" {
#include "src/Fusion/FusionAhrs.h"
}

class HorizonController {
 public:
  void enter();
  void exit() { armed_ = false; }
  void update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  bool manualDriveAllowed() const { return armed_; }
  void fillTelemetry(RxPacket& telemetry) const;
 private:
  FusionAhrs filter_{};
  Attitude::Quat orientation_;
  PlanarYaw yaw_;
  ImuSpeedTrial trial_;
  bool trialArmed_=false;
  bool armed_ = false, seeded_ = false, wheelSeeded_ = false, biasReady_ = false;
  uint8_t page_ = 0, flags_ = 0;
  uint32_t imuAt_ = 0, wheelAt_ = 0, stillAt_ = 0;
  int32_t previous_[2]{};
  uint16_t phases_[2]{};
  uint16_t ranges_[5]{};
  uint8_t rangeMask_=0,noEchoMask_=0;
  float speeds_[2]{}, gyroRate_ = 0, wheelRate_ = 0, acceleration_ = 0;
  float bias_[3]{}, mean_[3]{}, variance_[3]{}, lastAccel_[3]{};
  uint16_t samples_ = 0;
  void updateWheels(const SensorSnapshot& sensors, const CalibrationData& data, uint32_t now);
  void updateAttitude(const SensorSnapshot& sensors, const CalibrationData& data, bool neutral, uint32_t now);
  void learnBias(const SensorSnapshot& sensors, bool still, uint32_t now);
};
