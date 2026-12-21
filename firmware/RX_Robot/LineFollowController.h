#pragma once

#include <Arduino.h>

#include "Packet.h"
#include "Sensors.h"

class LineFollowController {
 public:
  void begin();
  void enter();
  void exit();
  void update(const TxPacket& command, const SensorSnapshot& sensors,
              uint32_t nowMs);

  bool isAutonomous() const;
  bool manualDriveAllowed() const;
  int leftOutput() const;
  int rightOutput() const;
  void fillTelemetry(RxPacket& telemetry) const;

 private:
  LineRunState state_ = LINE_STATE_MANUAL;
  LineLapState lapState_ = LINE_LAP_IDLE;
  uint8_t lastCommand_ = LINE_CMD_NONE;
  uint8_t tuneP_ = 60;
  uint8_t tuneI_ = 0;
  uint8_t tuneD_ = 80;
  uint8_t speed_ = 50;

  int leftOutput_ = 0;
  int rightOutput_ = 0;
  float lastLineError_ = 0.0f;
  float lastNonZeroLineError_ = 0.0f;
  float integral_ = 0.0f;
  bool lineSeen_ = false;
  bool manualDriveArmed_ = true;
  uint32_t lastControlAt_ = 0;
  uint32_t lineMissingSince_ = 0;

  uint32_t lapStartAt_ = 0;
  uint32_t lapElapsedMs_ = 0;
  uint32_t mapStartAt_ = 0;
  uint32_t markerBlackSince_ = 0;
  uint32_t markerClearSince_ = 0;
  bool finishMarkerArmed_ = false;

  bool odometrySeeded_ = false;
  int32_t previousLeftTicks_ = 0;
  int32_t previousRightTicks_ = 0;
  int8_t leftTravelDirection_ = 1;
  int8_t rightTravelDirection_ = 1;
  float mapStartYaw_ = 0.0f;
  float previousMapHeading_ = 0.0f;
  float mapX_ = 0.0f;
  float mapY_ = 0.0f;

  void handleCommand(LineCommand command, const SensorSnapshot& sensors,
                     uint32_t nowMs);
  void startFollowing(LineRunState nextState, uint32_t nowMs);
  void stopAutonomy(LineLapState stoppedLapState = LINE_LAP_IDLE);
  void resetPid(uint32_t nowMs);
  void resetMarkerDetector();
  bool updateFinishMarker(bool allBlack, uint32_t nowMs);
  void updateAutonomousDrive(uint8_t lineBits, uint32_t nowMs);
  void updateMapOdometry(const SensorSnapshot& sensors);
  void beginMapOdometry(const SensorSnapshot& sensors);
  float relativeMapHeading(float yawDegrees) const;
};
