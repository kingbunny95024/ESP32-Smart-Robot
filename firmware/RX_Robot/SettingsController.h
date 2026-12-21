#pragma once
#include "GhostMotion.h"
#include "SettingsProtocol.h"

class SettingsController {
 public:
  void enter();
  void exit();
  void update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  int leftOutput() const { return motion_.output(0); }
  int rightOutput() const { return motion_.output(1); }
  void fillTelemetry(RxPacket& telemetry) const;
 private:
  GhostMotion motion_;
  SettingsState state_ = SETTINGS_IDLE;
  bool armed_ = false;
  uint8_t lastCommand_ = 0;
  uint32_t beganAt_ = 0, lastSample_ = 0;
  int32_t encoderStart_[2]{};
  uint16_t samples_ = 0;
  float mean_ = 0, varianceSum_ = 0, temperatureSum_ = 0;
  int16_t temperature_ = 0, rate_ = 0;
  uint16_t accelerationMilliG_ = 0;
  uint8_t imuIdentity_ = 0;
  uint8_t progress_ = 0;
  void stop(SettingsState state);
  bool clear(const SensorSnapshot& sensors, uint32_t now) const;
  void save(const CalibrationData& profile);
  void gyro(const SensorSnapshot& sensors, uint32_t now);
};
