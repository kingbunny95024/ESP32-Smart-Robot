#include "RobotController.h"

#include "Config.h"
#include "MotorDriver.h"
#include "CalibrationStore.h"

bool RobotController::begin() {
  activeMode_ = 0;
  state_ = RobotState::SafeStop;
  lineFollow_.begin();
  GhostStorage::begin();
  CalibrationStore::begin();
  return motorBegin();
}

void RobotController::update(const TxPacket& command, bool linkFresh,
                             const SensorSnapshot& sensors) {
  if (!linkFresh) {
    enterState(RobotState::SafeStop);
    activeMode_ = 0;
    return;
  }

  if (command.mode == MODE_RC_CONTROL) {
    enterState(RobotState::RcDrive);
    activeMode_ = MODE_RC_CONTROL;
    runRcDrive(command);
    return;
  }

  if (command.mode == MODE_LINE_FOLLOW) {
    enterState(RobotState::LineFollow);
    activeMode_ = MODE_LINE_FOLLOW;
    lineFollow_.update(command, sensors, millis());
    if (lineFollow_.isAutonomous()) {
      motorWrite(lineFollow_.leftOutput(), lineFollow_.rightOutput());
    } else if (lineFollow_.manualDriveAllowed()) {
      runRcDrive(command);
    } else {
      motorStop();
    }
    return;
  }

  if (command.mode == MODE_LINE_OBSTACLE) {
    enterState(RobotState::LineObstacle);
    activeMode_ = MODE_LINE_OBSTACLE;
    lineObstacle_.update(command, sensors, millis());
    if (lineObstacle_.manualDriveAllowed()) {
      runRcDrive(command);
    } else {
      motorWrite(lineObstacle_.leftOutput(), lineObstacle_.rightOutput());
    }
    return;
  }

  if (command.mode == MODE_SHAPE_DRAWING) {
    enterState(RobotState::ShapeDrawing);
    activeMode_ = MODE_SHAPE_DRAWING;
    shapeDrawing_.update(command, sensors, millis());
    if (shapeDrawing_.manualDriveAllowed()) runRcDrive(command);
    else motorWrite(shapeDrawing_.leftOutput(), shapeDrawing_.rightOutput());
    return;
  }

  if (command.mode == MODE_OBSTACLE_AVOID) {
    enterState(RobotState::ObstacleAvoid);
    activeMode_ = MODE_OBSTACLE_AVOID;
    obstacleAvoid_.update(command, sensors, millis());
    if (obstacleAvoid_.manualDriveAllowed()) runRcDrive(command);
    else motorWrite(obstacleAvoid_.leftOutput(), obstacleAvoid_.rightOutput());
    return;
  }

  if (command.mode == MODE_GHOST_PATH) {
    enterState(RobotState::GhostPath);
    activeMode_ = MODE_GHOST_PATH;
    ghostPath_.update(command, sensors, millis());
    motorWrite(ghostPath_.leftOutput(), ghostPath_.rightOutput());
    return;
  }

  if (command.mode == MODE_SETTINGS) {
    enterState(RobotState::Settings);
    activeMode_ = MODE_SETTINGS;
    settings_.update(command, sensors, millis());
    motorWrite(settings_.leftOutput(), settings_.rightOutput());
    return;
  }

  if (command.mode == MODE_SENSOR_TEST) {
    enterState(RobotState::SensorTest);
    activeMode_ = MODE_SENSOR_TEST;
    motorStop();
    sensorTest_.update(command, sensors, millis());
    return;
  }

  if (command.mode == MODE_HORIZON) {
    enterState(RobotState::Horizon);
    activeMode_ = MODE_HORIZON;
    horizon_.update(command, sensors, millis());
    if (horizon_.manualDriveAllowed()) runRcDrive(command);
    else motorStop();
    return;
  }

  if (command.mode == MODE_MOTION_CONTROL) {
    enterState(RobotState::MotionControl);
    activeMode_ = MODE_MOTION_CONTROL;
    motionControl_.update(command, millis());
    motorWrite(motionControl_.leftCommand(), motionControl_.rightCommand());
    return;
  }

  enterState(RobotState::UnsupportedMode);
  activeMode_ = 0;
}

uint8_t RobotController::activeMode() const {
  return activeMode_;
}

void RobotController::fillTelemetry(RxPacket& telemetry) const {
  if (activeMode_ == MODE_LINE_FOLLOW) {
    lineFollow_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_LINE_OBSTACLE) {
    lineObstacle_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_SHAPE_DRAWING) {
    shapeDrawing_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_OBSTACLE_AVOID) {
    obstacleAvoid_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_GHOST_PATH) {
    ghostPath_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_SETTINGS) {
    settings_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_SENSOR_TEST) {
    sensorTest_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_HORIZON) {
    horizon_.fillTelemetry(telemetry);
  } else if (activeMode_ == MODE_MOTION_CONTROL) {
    motionControl_.fillTelemetry(telemetry);
  }
}

void RobotController::enterState(RobotState nextState) {
  if (state_ == nextState) {
    if (nextState == RobotState::SafeStop ||
        nextState == RobotState::UnsupportedMode) {
      motorStop();
    }
    return;
  }

  if (state_ == RobotState::LineFollow) {
    lineFollow_.exit();
  } else if (state_ == RobotState::LineObstacle) {
    lineObstacle_.exit();
  } else if (state_ == RobotState::ShapeDrawing) {
    shapeDrawing_.exit();
  } else if (state_ == RobotState::ObstacleAvoid) {
    obstacleAvoid_.exit();
  } else if (state_ == RobotState::GhostPath) {
    ghostPath_.exit();
  } else if (state_ == RobotState::Settings) {
    settings_.exit();
  } else if (state_ == RobotState::Horizon) {
    horizon_.exit();
  } else if (state_ == RobotState::MotionControl) {
    motionControl_.exit();
  }

  state_ = nextState;
  if (state_ == RobotState::LineFollow) {
    lineFollow_.enter();
  } else if (state_ == RobotState::LineObstacle) {
    motorStop();
    lineObstacle_.enter();
  } else if (state_ == RobotState::ShapeDrawing) {
    motorStop();
    shapeDrawing_.enter();
  } else if (state_ == RobotState::ObstacleAvoid) {
    motorStop();
    obstacleAvoid_.enter();
  } else if (state_ == RobotState::GhostPath) {
    motorStop();
    ghostPath_.enter();
  } else if (state_ == RobotState::Settings) {
    motorStop();
    settings_.enter();
  } else if (state_ == RobotState::SensorTest) {
    motorStop();
    sensorTest_.enter();
  } else if (state_ == RobotState::Horizon) {
    motorStop();
    horizon_.enter();
  } else if (state_ == RobotState::MotionControl) {
    motorStop();
    motionControl_.enter();
  } else if (state_ != RobotState::RcDrive) {
    motorStop();
  }
}

void RobotController::runRcDrive(const TxPacket& command) {
  const int throttle = map(command.joyY, -100, 100, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  const int steering = RC_STEERING_DIRECTION *
      map(command.joyX, -100, 100, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  const int leftSpeed = constrain(throttle + steering, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  const int rightSpeed = constrain(throttle - steering, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  motorWrite(leftSpeed, rightSpeed);
}
