#pragma once

#include "LineFollowController.h"
#include "LineObstacleProtocol.h"

class LineObstacleController {
 public:
  void enter();
  void exit();
  void update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  bool manualDriveAllowed() const;
  int leftOutput() const { return left_; }
  int rightOutput() const { return right_; }
  void fillTelemetry(RxPacket& packet) const;

 private:
  LineFollowController follower_;
  ObstacleState state_ = OBS_MANUAL;
  uint8_t lastCommand_ = OBS_CMD_NONE;
  bool commandsArmed_ = false;
  bool manualArmed_ = false;
  int left_ = 0;
  int right_ = 0;
  int8_t curveSide_ = 0;
  int8_t candidateSide_ = 0;
  int8_t bypassSide_ = 0;
  uint16_t targetMm_ = 140;
  uint16_t insetMm_ = 40;
  uint8_t liveTofMask_ = 0;
  uint8_t bypassPwm_ = 70;
  uint16_t completed_ = 0;
  uint32_t lastUpdate_ = 0;
  uint32_t stateSince_ = 0;
  uint32_t runSince_ = 0;
  uint32_t runElapsed_ = 0;
  uint32_t curveSince_ = 0;
  uint32_t bypassSince_ = 0;
  uint32_t wallSince_ = 0;
  uint32_t clearSince_ = 0;
  uint32_t lineSince_ = 0;
  uint32_t centerSince_ = 0;
  uint32_t missingSince_ = 0;
  bool lineDeparted_ = false;
  bool wallSeen_ = false;
  float turnBias_ = 0.0f;
  uint32_t curveUpdatedAt_ = 0;

  void transition(ObstacleState next, uint32_t now);
  void stop(uint32_t now);
  void fault(ObstacleState reason, uint32_t now);
  bool sensorsFresh(const SensorSnapshot& sensors, uint32_t now) const;
  int range(const SensorSnapshot& sensors, uint8_t ray, uint32_t now) const;
  int clearance(const SensorSnapshot& sensors, uint8_t ray, uint32_t now) const;
  bool obstacleAhead(const SensorSnapshot& sensors, uint32_t now) const;
  bool forwardClear(const SensorSnapshot& sensors, uint32_t now) const;
  bool sideBlocked(const SensorSnapshot& sensors, int8_t side, uint32_t now) const;
  void observeLineDeparture(uint8_t blackBits, uint32_t now);
  bool handleCommand(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  void startFollower(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  void follow(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now, bool rejoining);
  void rememberCurve(uint8_t blackBits, uint32_t now);
  void chooseBypass(const SensorSnapshot& sensors, uint32_t now);
  void turnOut(const SensorSnapshot& sensors, uint32_t now);
  void followWall(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  bool canRejoin(uint8_t blackBits, const SensorSnapshot& sensors, uint32_t now);
  void drive(int speed, int steering);
  void pivot(const SensorSnapshot& sensors, uint32_t now);
  int wallDistance(const SensorSnapshot& sensors, uint32_t now) const;
  uint8_t wallSensor() const { return bypassSide_ < 0 ? 4 : 0; }
  uint8_t wallDiagonal() const { return bypassSide_ < 0 ? 3 : 1; }
};
