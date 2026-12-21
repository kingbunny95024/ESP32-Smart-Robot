#pragma once

#include <Arduino.h>

#include "LineFollowController.h"
#include "LineObstacleController.h"
#include "ShapeDrawingController.h"
#include "ObstacleAvoidController.h"
#include "GhostPathController.h"
#include "SettingsController.h"
#include "SensorTestController.h"
#include "HorizonController.h"
#include "MotionControlController.h"
#include "Packet.h"
#include "Sensors.h"

enum class RobotState : uint8_t {
  SafeStop,
  RcDrive,
  LineFollow,
  LineObstacle,
  ShapeDrawing,
  ObstacleAvoid,
  GhostPath,
  Settings,
  SensorTest,
  Horizon,
  MotionControl,
  UnsupportedMode
};

class RobotController {
 public:
  bool begin();
  void update(const TxPacket& command, bool linkFresh,
              const SensorSnapshot& sensors);
  uint8_t activeMode() const;
  void fillTelemetry(RxPacket& telemetry) const;

 private:
  RobotState state_ = RobotState::SafeStop;
  uint8_t activeMode_ = 0;
  LineFollowController lineFollow_;
  LineObstacleController lineObstacle_;
  ShapeDrawingController shapeDrawing_;
  ObstacleAvoidController obstacleAvoid_;
  GhostPathController ghostPath_;
  SettingsController settings_;
  SensorTestController sensorTest_;
  HorizonController horizon_;
  MotionControlController motionControl_;

  void enterState(RobotState nextState);
  void runRcDrive(const TxPacket& command);
};
