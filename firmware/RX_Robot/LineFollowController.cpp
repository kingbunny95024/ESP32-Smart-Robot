#include "LineFollowController.h"

#include <math.h>

#include "Config.h"

namespace {

constexpr uint8_t kLineSensorMask = 0x1F;
constexpr float kLinePositions[LINE_SENSOR_COUNT] = {
    -1.0f, -0.5f, 0.0f, 0.5f, 1.0f};

uint8_t activeBlackBits(uint8_t rawHighBits) {
  return static_cast<uint8_t>((~rawHighBits) & kLineSensorMask);
}

bool measureLineError(uint8_t lineBits, float& error) {
  float weightedPosition = 0.0f;
  uint8_t activeSensors = 0;
  for (uint8_t index = 0; index < LINE_SENSOR_COUNT; ++index) {
    if ((lineBits & (1U << index)) == 0) {
      continue;
    }
    weightedPosition += kLinePositions[index];
    ++activeSensors;
  }

  if (activeSensors == 0) {
    return false;
  }
  error = weightedPosition / activeSensors;
  return true;
}

bool isRunningState(LineRunState state) {
  return state == LINE_STATE_FOLLOWING || state == LINE_STATE_LAP_RUNNING ||
         state == LINE_STATE_MAP_RUNNING;
}

float wrapDegrees(float degrees) {
  while (degrees > 180.0f) {
    degrees -= 360.0f;
  }
  while (degrees < -180.0f) {
    degrees += 360.0f;
  }
  return degrees;
}

int8_t outputDirection(int output, int8_t previousDirection) {
  if (output > 5) {
    return 1;
  }
  if (output < -5) {
    return -1;
  }
  return previousDirection;
}

}  // namespace

void LineFollowController::begin() {
  state_ = LINE_STATE_MANUAL;
  lapState_ = LINE_LAP_IDLE;
  lapElapsedMs_ = 0;
  mapX_ = 0.0f;
  mapY_ = 0.0f;
  enter();
}

void LineFollowController::enter() {
  state_ = LINE_STATE_MANUAL;
  lastCommand_ = LINE_CMD_NONE;
  leftOutput_ = 0;
  rightOutput_ = 0;
  manualDriveArmed_ = true;
  odometrySeeded_ = false;
  resetPid(millis());
  resetMarkerDetector();
}

void LineFollowController::exit() {
  if (lapState_ == LINE_LAP_RUNNING) {
    lapState_ = LINE_LAP_STOPPED;
  }
  state_ = LINE_STATE_MANUAL;
  lastCommand_ = LINE_CMD_NONE;
  leftOutput_ = 0;
  rightOutput_ = 0;
  manualDriveArmed_ = false;
  odometrySeeded_ = false;
  resetPid(millis());
}

void LineFollowController::update(const TxPacket& command,
                                  const SensorSnapshot& sensors,
                                  uint32_t nowMs) {
  tuneP_ = command.tuneP_LF;
  tuneI_ = command.tuneI_LF;
  tuneD_ = command.tuneD_LF;
  speed_ = command.speed_LF > 225 ? 225 : command.speed_LF;

  const LineCommand incomingCommand = static_cast<LineCommand>(command.buttons);
  if (incomingCommand != static_cast<LineCommand>(lastCommand_)) {
    lastCommand_ = incomingCommand;
    if (incomingCommand != LINE_CMD_NONE) {
      handleCommand(incomingCommand, sensors, nowMs);
    }
  }

  if (!isAutonomous()) {
    if (!manualDriveArmed_ && abs(command.joyX) <= 5 && abs(command.joyY) <= 5) {
      manualDriveArmed_ = true;
    }
    leftOutput_ = 0;
    rightOutput_ = 0;
    return;
  }

  if (state_ == LINE_STATE_MAP_RUNNING) {
    if (!sensors.encodersReady || !sensors.imuReady) {
      state_ = LINE_STATE_ODOMETRY_WAIT;
      manualDriveArmed_ = false;
      leftOutput_ = 0;
      rightOutput_ = 0;
      return;
    }
    updateMapOdometry(sensors);
  }

  const uint8_t lineBits = activeBlackBits(sensors.lineBits);
  if (state_ == LINE_STATE_LAP_RUNNING || state_ == LINE_STATE_MAP_RUNNING) {
    const uint32_t runElapsedMs = state_ == LINE_STATE_LAP_RUNNING
                                      ? nowMs - lapStartAt_
                                      : nowMs - mapStartAt_;
    if (state_ == LINE_STATE_LAP_RUNNING) {
      lapElapsedMs_ = runElapsedMs;
    }
    const bool allBlack = lineBits == kLineSensorMask;
    if (updateFinishMarker(allBlack, nowMs) &&
        runElapsedMs >= LINE_MINIMUM_LAP_MS) {
      if (state_ == LINE_STATE_LAP_RUNNING) {
        lapElapsedMs_ = markerBlackSince_ - lapStartAt_;
        state_ = LINE_STATE_LAP_FINISHED;
        lapState_ = LINE_LAP_FINISHED;
      } else {
        state_ = LINE_STATE_MAP_SAVED;
      }
      leftOutput_ = 0;
      rightOutput_ = 0;
      manualDriveArmed_ = false;
      resetPid(nowMs);
      return;
    }
  }

  updateAutonomousDrive(lineBits, nowMs);
}

bool LineFollowController::isAutonomous() const {
  return isRunningState(state_);
}

bool LineFollowController::manualDriveAllowed() const {
  return !isAutonomous() && manualDriveArmed_;
}

int LineFollowController::leftOutput() const {
  return leftOutput_;
}

int LineFollowController::rightOutput() const {
  return rightOutput_;
}

void LineFollowController::fillTelemetry(RxPacket& telemetry) const {
  telemetry.ghostState = static_cast<uint8_t>(state_);
  telemetry.lapState = static_cast<uint8_t>(lapState_);
  telemetry.lapTimeMs = lapElapsedMs_;
  telemetry.ghostX = static_cast<int16_t>(
      constrain(static_cast<int32_t>(lroundf(mapX_)), -32767L, 32767L));
  telemetry.ghostY = static_cast<int16_t>(
      constrain(static_cast<int32_t>(lroundf(mapY_)), -32767L, 32767L));
  telemetry.headingDeg = static_cast<int16_t>(lroundf(previousMapHeading_));
}

void LineFollowController::handleCommand(LineCommand command,
                                         const SensorSnapshot& sensors,
                                         uint32_t nowMs) {
  switch (command) {
    case LINE_CMD_TOGGLE_FOLLOW:
      if (isAutonomous()) {
        const LineLapState nextLapState = state_ == LINE_STATE_LAP_RUNNING
                                               ? LINE_LAP_STOPPED
                                               : lapState_;
        stopAutonomy(nextLapState);
      } else {
        startFollowing(LINE_STATE_FOLLOWING, nowMs);
      }
      break;

    case LINE_CMD_TOGGLE_LAP:
      if (state_ == LINE_STATE_LAP_RUNNING) {
        stopAutonomy(LINE_LAP_STOPPED);
      } else {
        lapElapsedMs_ = 0;
        lapState_ = LINE_LAP_RUNNING;
        lapStartAt_ = nowMs;
        resetMarkerDetector();
        startFollowing(LINE_STATE_LAP_RUNNING, nowMs);
      }
      break;

    case LINE_CMD_RESET_LAP:
      stopAutonomy(LINE_LAP_IDLE);
      lapElapsedMs_ = 0;
      break;

    case LINE_CMD_TOGGLE_MAP:
      if (state_ == LINE_STATE_MAP_RUNNING) {
        state_ = LINE_STATE_MAP_SAVED;
        leftOutput_ = 0;
        rightOutput_ = 0;
        manualDriveArmed_ = false;
      } else if (!sensors.encodersReady || !sensors.imuReady) {
        const LineLapState nextLapState = lapState_ == LINE_LAP_RUNNING
                                               ? LINE_LAP_STOPPED
                                               : lapState_;
        stopAutonomy(nextLapState);
        state_ = LINE_STATE_ODOMETRY_WAIT;
      } else {
        if (lapState_ == LINE_LAP_RUNNING) {
          lapState_ = LINE_LAP_STOPPED;
        }
        mapX_ = 0.0f;
        mapY_ = 0.0f;
        mapStartAt_ = nowMs;
        resetMarkerDetector();
        beginMapOdometry(sensors);
        startFollowing(LINE_STATE_MAP_RUNNING, nowMs);
      }
      break;

    case LINE_CMD_RESET_MAP:
      stopAutonomy(lapState_ == LINE_LAP_RUNNING ? LINE_LAP_STOPPED
                                                 : lapState_);
      mapX_ = 0.0f;
      mapY_ = 0.0f;
      previousMapHeading_ = 0.0f;
      odometrySeeded_ = false;
      break;

    case LINE_CMD_NONE:
    default:
      break;
  }
}

void LineFollowController::startFollowing(LineRunState nextState,
                                          uint32_t nowMs) {
  state_ = nextState;
  leftOutput_ = 0;
  rightOutput_ = 0;
  manualDriveArmed_ = false;
  resetPid(nowMs);
}

void LineFollowController::stopAutonomy(LineLapState stoppedLapState) {
  state_ = LINE_STATE_MANUAL;
  lapState_ = stoppedLapState;
  leftOutput_ = 0;
  rightOutput_ = 0;
  manualDriveArmed_ = false;
  resetPid(millis());
}

void LineFollowController::resetPid(uint32_t nowMs) {
  lastLineError_ = 0.0f;
  lastNonZeroLineError_ = 0.0f;
  integral_ = 0.0f;
  lineSeen_ = false;
  lineMissingSince_ = 0;
  lastControlAt_ = nowMs;
}

void LineFollowController::resetMarkerDetector() {
  markerBlackSince_ = 0;
  markerClearSince_ = 0;
  finishMarkerArmed_ = false;
}

bool LineFollowController::updateFinishMarker(bool allBlack, uint32_t nowMs) {
  if (allBlack) {
    markerClearSince_ = 0;
    if (markerBlackSince_ == 0) {
      markerBlackSince_ = nowMs;
    }
    return finishMarkerArmed_ &&
           nowMs - markerBlackSince_ >= LINE_MARKER_DEBOUNCE_MS;
  }

  markerBlackSince_ = 0;
  if (markerClearSince_ == 0) {
    markerClearSince_ = nowMs;
  }
  if (nowMs - markerClearSince_ >= LINE_MARKER_CLEAR_MS) {
    finishMarkerArmed_ = true;
  }
  return false;
}

void LineFollowController::updateAutonomousDrive(uint8_t lineBits,
                                                 uint32_t nowMs) {
  const uint32_t elapsedMs = nowMs - lastControlAt_;
  if (elapsedMs < LINE_CONTROL_INTERVAL_MS) {
    return;
  }
  lastControlAt_ = nowMs;

  if (speed_ == 0) {
    leftOutput_ = 0;
    rightOutput_ = 0;
    integral_ = 0.0f;
    return;
  }

  float error = 0.0f;
  const bool lineDetected = measureLineError(lineBits, error);
  bool bridgingSensorGap = false;
  if (lineDetected) {
    lineSeen_ = true;
    lineMissingSince_ = 0;
    if (fabsf(error) > 0.01f) {
      lastNonZeroLineError_ = error;
    }
  } else {
    if (lineMissingSince_ == 0) {
      lineMissingSince_ = nowMs;
    }
    const uint32_t gapHoldMs = static_cast<uint32_t>(map(
        speed_, 1, 225, LINE_GAP_HOLD_MAX_MS, LINE_GAP_HOLD_MIN_MS));
    bridgingSensorGap = lineSeen_ && nowMs - lineMissingSince_ <= gapHoldMs;
    if (bridgingSensorGap) {
      error = lastLineError_;
    } else {
      const float directionSource = fabsf(lastNonZeroLineError_) > 0.01f
                                        ? lastNonZeroLineError_
                                        : lastLineError_;
      error = directionSource > 0.0f ? LINE_LOST_ERROR : -LINE_LOST_ERROR;
    }
  }

  // This is the same discrete PID sequence as the proven Bluetooth robot.
  integral_ = constrain(integral_ + error, -100.0f, 100.0f);
  const float derivative = error - lastLineError_;
  const float correction = tuneP_ * error +
                           tuneI_ * LINE_INTEGRAL_GAIN_SCALE * integral_ +
                           tuneD_ * derivative;
  lastLineError_ = error;

  const float cornerAmount = min(fabsf(error), 1.0f);
  const int baseSpeed = static_cast<int>(lroundf(
      speed_ * (1.0f - LINE_CORNER_SPEED_REDUCTION * cornerAmount)));
  // Keep both wheels forward. Strong corrections pivot around the inner wheel
  // instead of reversing it and spinning away from the track.
  const int maximumSteer = max(baseSpeed, 0);
  const int steer = constrain(
      static_cast<int>(lroundf(correction * LINE_STEERING_DIRECTION)),
      -maximumSteer, maximumSteer);
  leftOutput_ = constrain(baseSpeed + steer, 0, MOTOR_PWM_MAX);
  rightOutput_ = constrain(baseSpeed - steer, 0, MOTOR_PWM_MAX);
  leftTravelDirection_ = outputDirection(leftOutput_, leftTravelDirection_);
  rightTravelDirection_ = outputDirection(rightOutput_, rightTravelDirection_);
}

void LineFollowController::beginMapOdometry(const SensorSnapshot& sensors) {
  previousLeftTicks_ = sensors.leftEncoderTicks;
  previousRightTicks_ = sensors.rightEncoderTicks;
  mapStartYaw_ = sensors.yawDegrees;
  previousMapHeading_ = 0.0f;
  leftTravelDirection_ = 1;
  rightTravelDirection_ = 1;
  odometrySeeded_ = true;
}

void LineFollowController::updateMapOdometry(const SensorSnapshot& sensors) {
  if (!odometrySeeded_) {
    beginMapOdometry(sensors);
    return;
  }

  const int32_t leftDelta = sensors.leftEncoderTicks - previousLeftTicks_;
  const int32_t rightDelta = sensors.rightEncoderTicks - previousRightTicks_;
  previousLeftTicks_ = sensors.leftEncoderTicks;
  previousRightTicks_ = sensors.rightEncoderTicks;
  if (leftDelta == 0 && rightDelta == 0) {
    previousMapHeading_ = relativeMapHeading(sensors.yawDegrees);
    return;
  }

  const float leftTravel = abs(leftDelta) * leftTravelDirection_;
  const float rightTravel = abs(rightDelta) * rightTravelDirection_;
  const float centerTravel = (leftTravel + rightTravel) * 0.5f *
      MAP_UNITS_PER_WHEEL_REVOLUTION / AS5600_COUNTS_PER_REVOLUTION;
  const float currentHeading = relativeMapHeading(sensors.yawDegrees);
  const float headingMidpoint = previousMapHeading_ +
      wrapDegrees(currentHeading - previousMapHeading_) * 0.5f;
  const float headingRadians = headingMidpoint * DEG_TO_RAD;
  mapX_ += centerTravel * sinf(headingRadians);
  mapY_ += centerTravel * cosf(headingRadians);
  previousMapHeading_ = currentHeading;
}

float LineFollowController::relativeMapHeading(float yawDegrees) const {
  return MAP_YAW_DIRECTION * wrapDegrees(yawDegrees - mapStartYaw_);
}
