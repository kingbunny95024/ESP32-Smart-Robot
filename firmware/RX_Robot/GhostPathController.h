#pragma once
#include "GhostMotion.h"
#include "GhostProtocol.h"
#include "GhostStorage.h"
#include "GhostImuTest.h"

class GhostPathController {
 public:
  void enter();
  void exit();
  void update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  bool manualDriveAllowed() const { return false; }
  int leftOutput() const { return motion_.output(0); }
  int rightOutput() const { return motion_.output(1); }
  void fillTelemetry(RxPacket& telemetry) const;
 private:
  GhostRoute route_;
  GhostMotion motion_;
  GhostImuTest imuTest_;
  bool imuPage_ = false;
  GhostState state_ = GHOST_IDLE;
  bool armed_ = false, manualArmed_ = false, atEnd_ = false, saved_ = false;
  bool storagePending_ = false, autoLoad_ = true, returning_ = false;
  uint8_t lastCommand_ = 0, turnPhase_ = 0;
  uint16_t step_ = 0;
  float recorded_[2]{};
  float recordDrive_[2]{};
  int8_t recordDirection_[2]{};
  uint32_t tofWaitAt_ = 0, driveAt_ = 0;
  uint32_t updateAt_ = 0, runAt_ = 0, coastAt_ = 0, elapsed_ = 0;
  void stop(GhostState state);
  void command(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  bool safe(const SensorSnapshot& sensors, uint32_t now);
  bool capture(bool force);
  void recordDrive(const TxPacket& command, uint32_t now);
  void storage();
  void beginRun(bool home, const SensorSnapshot& sensors, uint32_t now);
  void advance();
};
