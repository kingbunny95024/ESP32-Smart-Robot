#include "LineObstacleController.h"

#include <math.h>
#include "LineObstacleConfig.h"
#include "MotionTof.h"

namespace {
namespace C = LineObstacleConfig;
uint8_t blackBits(const SensorSnapshot& sensors) { return (~sensors.lineBits) & 0x1F; }
bool narrowLine(uint8_t bits) {
  uint8_t count = 0;
  for (uint8_t i = 0; i < 5; ++i) count += (bits >> i) & 1U;
  return count > 0 && count <= 3;
}
}  // namespace

void LineObstacleController::enter() {
  follower_.enter();
  state_ = OBS_MANUAL;
  left_ = right_ = 0;
  lastCommand_ = OBS_CMD_NONE;
  commandsArmed_ = manualArmed_ = false;
  curveSide_ = candidateSide_ = bypassSide_ = 0;
  completed_ = 0;
  runElapsed_ = 0;
  lastUpdate_ = millis();
  turnBias_ = 0;
  curveUpdatedAt_ = lastUpdate_;
}

void LineObstacleController::exit() {
  stop(millis());
  commandsArmed_ = manualArmed_ = false;
}

bool LineObstacleController::manualDriveAllowed() const {
  return state_ == OBS_MANUAL && manualArmed_;
}

void LineObstacleController::transition(ObstacleState next, uint32_t now) {
  state_ = next;
  stateSince_ = now;
  left_ = right_ = 0;
  lineSince_ = centerSince_ = 0;
}

void LineObstacleController::stop(uint32_t now) {
  follower_.exit();
  transition(OBS_MANUAL, now);
  manualArmed_ = false;
}

void LineObstacleController::fault(ObstacleState reason, uint32_t now) {
  follower_.exit();
  transition(reason, now);
  manualArmed_ = false;
}

bool LineObstacleController::sensorsFresh(const SensorSnapshot& s, uint32_t now) const {
  if (!s.lineReady) return false;
  for (uint8_t ray = 1; ray <= 3; ++ray) {
    const auto reading = MotionTof::classify(s, ray, now);
    if (reading == MotionTof::Reading::Connection || reading == MotionTof::Reading::Optical)
      return false;
  }
  return true;
}

int LineObstacleController::range(const SensorSnapshot& s, uint8_t ray, uint32_t now) const {
  switch (MotionTof::classify(s, ray, now)) {
    case MotionTof::Reading::Range: return s.distanceMm[ray];
    case MotionTof::Reading::NoEcho: return 8191;
    case MotionTof::Reading::TooClose: return 0;
    default: return -1;
  }
}

int LineObstacleController::clearance(const SensorSnapshot& s, uint8_t ray, uint32_t now) const {
  const int mm = range(s, ray, now);
  if (mm < 0 || mm == 8191) return mm;
  return max(0, mm - (ray == 2 ? 0 : insetMm_));
}

bool LineObstacleController::obstacleAhead(const SensorSnapshot& s, uint32_t now) const {
  for (uint8_t ray = 1; ray <= 3; ++ray) {
    const int gap = range(s, ray, now);
    if (gap >= 0 && gap <= C::obstacleTriggerMm) return true;
  }
  return false;
}

bool LineObstacleController::forwardClear(const SensorSnapshot& s, uint32_t now) const {
  for (uint8_t ray = 1; ray <= 3; ++ray)
    if (range(s, ray, now) <= C::turnClearanceMm) return false;
  return true;
}

bool LineObstacleController::sideBlocked(const SensorSnapshot& s, int8_t side, uint32_t now) const {
  const int gap = clearance(s, side < 0 ? 0 : 4, now);
  return gap >= 0 && gap <= C::hardClearanceMm;
}

bool LineObstacleController::handleCommand(const TxPacket& command,
    const SensorSnapshot& sensors, uint32_t now) {
  if (command.buttons == OBS_CMD_NONE) commandsArmed_ = true;
  const bool changed = command.buttons != lastCommand_;
  lastCommand_ = command.buttons;
  if (command.buttons == OBS_CMD_STOP) {
    if (state_ != OBS_MANUAL) stop(now);
    return true;
  }
  if (!changed || command.buttons != OBS_CMD_START || !commandsArmed_ ||
      state_ != OBS_MANUAL) return false;
  commandsArmed_ = false;
  if (command.speed_LF == 0 || abs(command.joyX) > 5 || abs(command.joyY) > 5) return true;
  if (!sensorsFresh(sensors, now)) {
    fault(OBS_SENSOR_FAULT, now);
    return true;
  }
  runSince_ = now;
  runElapsed_ = 0;
  curveSide_ = candidateSide_ = bypassSide_ = 0;
  turnBias_ = 0;
  curveUpdatedAt_ = now;
  missingSince_ = 0;
  manualArmed_ = false;
  startFollower(command, sensors, now);
  transition(OBS_FOLLOW, now);
  return true;
}

void LineObstacleController::startFollower(const TxPacket& command,
    const SensorSnapshot& sensors, uint32_t now) {
  follower_.enter();
  TxPacket start = command;
  start.buttons = LINE_CMD_TOGGLE_FOLLOW;
  follower_.update(start, sensors, now);
}

void LineObstacleController::update(const TxPacket& command,
    const SensorSnapshot& sensors, uint32_t now) {
  liveTofMask_ = 0;
  for (uint8_t i = 0; i < 5; ++i) {
    if (MotionTof::classify(sensors, i, now) == MotionTof::Reading::Range)
      liveTofMask_ |= static_cast<uint8_t>(1U << i);
  }
  // An older mode-3 placeholder must not accidentally arm this controller.
  if (command.touchAmpx10 != LINE_OBSTACLE_SIGNATURE) {
    stop(now);
    commandsArmed_ = false;
    return;
  }
  insetMm_ = constrain(static_cast<int>(command.tuneI_GP), 0, 100);
  targetMm_ = constrain(static_cast<int>(command.tuneP_GP), 8, 30) * 10 + insetMm_;
  bypassPwm_ = constrain(static_cast<int>(command.speed_GP), 40,
                          static_cast<int>(C::maximumBypassPwm));
  handleCommand(command, sensors, now);
  if (state_ == OBS_MANUAL) {
    if (abs(command.joyX) <= 5 && abs(command.joyY) <= 5) manualArmed_ = true;
    return;
  }
  if (!obstacleRunning(state_)) return;
  runElapsed_ = now - runSince_;
  if (command.speed_LF == 0 || abs(command.joyX) > 15 || abs(command.joyY) > 15) {
    stop(now); return;
  }
  if (!sensorsFresh(sensors, now)) { fault(OBS_SENSOR_FAULT, now); return; }
  if (state_ >= OBS_BRAKE && now - bypassSince_ > C::bypassTimeoutMs) {
    fault(OBS_TIMEOUT, now);
    return;
  }
  if (now - lastUpdate_ < C::controlMs) return;
  lastUpdate_ = now;
  if (state_ >= OBS_BRAKE) observeLineDeparture(blackBits(sensors), now);
  switch (state_) {
    case OBS_FOLLOW: follow(command, sensors, now, false); break;
    case OBS_BRAKE:
      if (now - stateSince_ >= C::brakeMs) chooseBypass(sensors, now);
      break;
    case OBS_TURN_OUT: turnOut(sensors, now); break;
    case OBS_WALL_FOLLOW:
    case OBS_CORNER: followWall(command, sensors, now); break;
    case OBS_REJOIN: follow(command, sensors, now, true); break;
    default: break;
  }
}

void LineObstacleController::rememberCurve(uint8_t bits, uint32_t now) {
  const uint32_t elapsed = now - curveUpdatedAt_;
  const uint32_t dt = elapsed > 50 ? 50 : elapsed;
  curveUpdatedAt_ = now;
  // Use the proven follower's motor turn, not a second interpretation of IR polarity.
  const float requestedTurn = narrowLine(bits) ?
      static_cast<float>(left_ - right_) / max(left_ + right_, 1) : 0.0f;
  turnBias_ += dt / (C::curveFilterMs + dt) * (requestedTurn - turnBias_);
  if (!narrowLine(bits)) { candidateSide_ = 0; return; }
  const int8_t side = turnBias_ < -C::curveBiasThreshold ? -1 :
      turnBias_ > C::curveBiasThreshold ? 1 : 0;
  if (side == 0) { candidateSide_ = 0; return; }
  if (side != candidateSide_) { candidateSide_ = side; curveSince_ = now; }
  if (now - curveSince_ >= C::curveConfirmMs) curveSide_ = side;
}

void LineObstacleController::follow(const TxPacket& command,
    const SensorSnapshot& sensors, uint32_t now, bool rejoining) {
  if (obstacleAhead(sensors, now)) {
    if (rejoining) {
      // Still beside the object: continue this bypass instead of latching a fault.
      transition(OBS_CORNER, now);
      return;
    }
    bypassSince_ = now;
    lineDeparted_ = wallSeen_ = false;
    clearSince_ = 0;
    transition(OBS_BRAKE, now);
    return;
  }
  const uint8_t bits = blackBits(sensors);
  if (bits == 0) {
    if (missingSince_ == 0) missingSince_ = now;
    if (now - missingSince_ > C::lineLostTimeoutMs) { fault(OBS_TIMEOUT, now); return; }
  } else { missingSince_ = 0; }
  TxPacket driveCommand = command;
  driveCommand.buttons = LINE_CMD_NONE;
  driveCommand.speed_LF = min(static_cast<int>(command.speed_LF),
      rejoining ? static_cast<int>(bypassPwm_) : static_cast<int>(C::maximumFollowPwm));
  follower_.update(driveCommand, sensors, now);
  left_ = follower_.leftOutput();
  right_ = follower_.rightOutput();
  if (!rejoining) { rememberCurve(bits, now); return; }
  if (now - stateSince_ > C::rejoinTimeoutMs) { fault(OBS_TIMEOUT, now); return; }
  if (narrowLine(bits) && (bits & 0x04) != 0) {
    if (centerSince_ == 0) centerSince_ = now;
    if (now - centerSince_ >= C::centeredMs) {
      if (completed_ < UINT16_MAX) ++completed_;
      transition(OBS_FOLLOW, now);
      candidateSide_ = 0;
      turnBias_ = 0;
      curveUpdatedAt_ = now;
    }
  } else { centerSince_ = 0; }
}

void LineObstacleController::chooseBypass(const SensorSnapshot& s, uint32_t now) {
  bypassSide_ = curveSide_;
  if (bypassSide_ == 0) {
    const int leftSpace = clearance(s, 1, now);
    const int rightSpace = clearance(s, 3, now);
    bypassSide_ = leftSpace >= rightSpace ? -1 : 1;
  }
  if (sideBlocked(s, -1, now) || sideBlocked(s, 1, now)) {
    fault(OBS_BLOCKED, now); return;
  }
  transition(OBS_TURN_OUT, now);
}

void LineObstacleController::turnOut(const SensorSnapshot& s, uint32_t now) {
  const int wall = wallDistance(s, now);
  // Acquisition is based on the actual free forward sector and obstacle side,
  // not a drifting MPU yaw threshold. The overall bypass deadline bounds rotation.
  if (now - stateSince_ >= C::minimumTurnMs &&
      forwardClear(s, now) &&
      wall > 0 && wall < targetMm_ + 300) {
    wallSeen_ = true;
    wallSince_ = now;
    transition(OBS_WALL_FOLLOW, now);
    return;
  }
  pivot(s, now);
}

void LineObstacleController::observeLineDeparture(uint8_t bits, uint32_t now) {
  if (bits == 0) {
    if (clearSince_ == 0) clearSince_ = now;
    if (now - clearSince_ >= C::lineClearMs) lineDeparted_ = true;
  } else { clearSince_ = 0; }
}

bool LineObstacleController::canRejoin(uint8_t bits, const SensorSnapshot& s, uint32_t now) {
  const bool eligible = lineDeparted_ && wallSeen_ && narrowLine(bits) &&
      now - bypassSince_ >= C::minimumBypassMs && now - wallSince_ >= C::minimumWallMs &&
      forwardClear(s, now);
  if (!eligible) { lineSince_ = 0; return false; }
  if (lineSince_ == 0) lineSince_ = now;
  return now - lineSince_ >= C::lineConfirmMs;
}

void LineObstacleController::followWall(const TxPacket& command,
    const SensorSnapshot& s, uint32_t now) {
  if (sideBlocked(s, -1, now) || sideBlocked(s, 1, now)) {
    fault(OBS_BLOCKED, now); return;
  }
  if (canRejoin(blackBits(s), s, now)) {
    startFollower(command, s, now);
    missingSince_ = 0;
    transition(OBS_REJOIN, now);
    return;
  }
  if (obstacleAhead(s, now) || (state_ == OBS_CORNER && !forwardClear(s, now))) {
    if (state_ != OBS_CORNER) transition(OBS_CORNER, now);
    // A concave/protruding face is another turn-away, not a terminal blockage.
    // Only a continuous loss of the wall uses the shorter corner-search timer.
    stateSince_ = now;
    pivot(s, now);
    return;
  }
  const int sideMm = wallDistance(s, now);
  if (sideMm < 0 || sideMm > targetMm_ + 250) {
    if (state_ != OBS_CORNER) transition(OBS_CORNER, now);
    if (now - stateSince_ > C::cornerTimeoutMs) { fault(OBS_TIMEOUT, now); return; }
    // Turn toward the obstacle at a convex corner, with a bounded search.
    drive(bypassPwm_ * 3 / 5, -bypassSide_ * bypassPwm_ * 2 / 5);
    return;
  }
  if (state_ == OBS_CORNER) transition(OBS_WALL_FOLLOW, now);
  // Diagonal faces sit 17.6 mm inward from the side faces on the 60 mm arc.
  const float perpendicularAhead = MotionTof::classify(s, wallDiagonal(), now) == MotionTof::Reading::Range ?
      s.distanceMm[wallDiagonal()] * 0.70710678f -
      C::tofArcRadiusMm * (1.0f - 0.70710678f) : sideMm;
  const float angleError = constrain(perpendicularAhead - sideMm, -100.0f, 100.0f);
  const float correction = (sideMm - targetMm_) * C::wallGain + angleError * C::wallAngleGain;
  const int steer = static_cast<int>(lroundf(-bypassSide_ * correction));
  drive(bypassPwm_, constrain(steer, -bypassPwm_ * 4 / 5, bypassPwm_ * 4 / 5));
}

void LineObstacleController::drive(int speed, int steering) {
  left_ = constrain(speed + steering, 0, MOTOR_PWM_MAX);
  right_ = constrain(speed - steering, 0, MOTOR_PWM_MAX);
}

void LineObstacleController::pivot(const SensorSnapshot& s, uint32_t now) {
  if (sideBlocked(s, -1, now) || sideBlocked(s, 1, now)) {
    fault(OBS_BLOCKED, now); return;
  }
  const int turn = bypassSide_ * min(static_cast<int>(bypassPwm_),
                                    static_cast<int>(C::maximumPivotPwm));
  left_ = turn; right_ = -turn;
}

int LineObstacleController::wallDistance(const SensorSnapshot& s, uint32_t now) const {
  if (MotionTof::classify(s, wallSensor(), now) == MotionTof::Reading::Range)
    return s.distanceMm[wallSensor()];
  if (MotionTof::classify(s, wallDiagonal(), now) == MotionTof::Reading::Range)
    return static_cast<int>(lroundf(s.distanceMm[wallDiagonal()] * 0.70710678f -
        C::tofArcRadiusMm * (1.0f - 0.70710678f)));
  return -1;
}

void LineObstacleController::fillTelemetry(RxPacket& packet) const {
  for (uint8_t i = 0; i < 5; ++i) {
    if ((liveTofMask_ & (1U << i)) == 0) packet.distanceMm[i] = SCR_INVALID_DISTANCE_MM;
  }
  packet.ghostState = state_;
  packet.ghostX = bypassSide_;
  packet.ghostY = curveSide_;
  packet.ghostTimeTotal = targetMm_;
  packet.ghostTimeProgress = completed_;
  packet.lapTimeMs = runElapsed_;
}
