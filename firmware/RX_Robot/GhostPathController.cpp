#include "GhostPathController.h"
#include "Proximity.h"
#include "MotionTof.h"
#include "CalibrationStore.h"
#include <math.h>

void GhostPathController::stop(GhostState state) {
  motion_.stop(); state_ = state; manualArmed_ = false; armed_ = false;
  tofWaitAt_ = 0;
  recordDrive_[0] = recordDrive_[1] = 0;
}
void GhostPathController::enter() {
  stop(GHOST_IDLE); lastCommand_ = GHOST_NONE; atEnd_ = false;
  CalibrationStore::poll();
  motion_.loadCalibration(CalibrationStore::current());
  imuTest_.reset(); imuPage_ = false;
}
void GhostPathController::exit() {
  if (state_ == GHOST_RECORDING || state_ == GHOST_COASTING) saved_ = false;
  stop(GHOST_STOPPED); atEnd_ = false;
}
bool GhostPathController::safe(const SensorSnapshot& s, uint32_t now) {
  bool optical = false;
  for (uint8_t i = 0; i < 5; ++i) {
    const MotionTof::Reading reading = MotionTof::classify(s, i, now);
    if (reading == MotionTof::Reading::TooClose ||
        (reading == MotionTof::Reading::Range && s.distanceMm[i] <= Proximity::stopDistance(i, 50))) {
      stop(GHOST_OBSTACLE); atEnd_ = false; return false;
    }
    if (reading == MotionTof::Reading::Connection) {
      stop(GHOST_TOF_FAULT); atEnd_ = false; return false;
    }
    optical |= reading == MotionTof::Reading::Optical;
  }
  if (optical) {
    motion_.stop(); updateAt_ = driveAt_ = now;
    recordDrive_[0] = recordDrive_[1] = 0;
    if (tofWaitAt_ == 0) tofWaitAt_ = now;
    if (!ghostMoving(state_) || state_ == GHOST_CALIBRATING || now - tofWaitAt_ >= 800) {
      stop(GHOST_TOF_QUALITY); atEnd_ = false;
    }
    return false;
  }
  tofWaitAt_ = 0;
  return true;
}
bool GhostPathController::capture(bool force) {
  const float left = motion_.travel(0) - recorded_[0];
  const float right = motion_.travel(1) - recorded_[1];
  const float length = fmaxf(fabsf(left), fabsf(right));
  if (length < 0.05f || (!force && length < 12 && fabsf(right - left) < 2.5f)) return true;
  if (!route_.append(left, right)) { stop(GHOST_FULL); atEnd_ = false; return false; }
  recorded_[0] = motion_.travel(0); recorded_[1] = motion_.travel(1);
  return true;
}
void GhostPathController::recordDrive(const TxPacket& cmd, uint32_t now) {
  const int throttle = map(cmd.joyY, -100, 100, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  const int steer = RC_STEERING_DIRECTION * map(cmd.joyX, -100, 100, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  const int target[] = {constrain(throttle + steer, -MOTOR_PWM_MAX, MOTOR_PWM_MAX),
      constrain(throttle - steer, -MOTOR_PWM_MAX, MOTOR_PWM_MAX)};
  bool changed = false;
  for (uint8_t i = 0; i < 2; ++i) {
    const int8_t direction = (target[i] > 0) - (target[i] < 0);
    changed |= direction != recordDirection_[i]; recordDirection_[i] = direction;
  }
  if (!capture(changed)) return;
  const uint32_t elapsed = now - driveAt_;
  const float step = 1.2f * (elapsed < 50U ? elapsed : 50U);
  driveAt_ = now;
  for (uint8_t i = 0; i < 2; ++i) recordDrive_[i] += constrain(target[i] - recordDrive_[i], -step, step);
  motion_.manual(lroundf(recordDrive_[0]), lroundf(recordDrive_[1]));
}
void GhostPathController::storage() {
  if (!storagePending_) return;
  const GhostStorageResult result = GhostStorage::poll(route_);
  if (result == GhostStorageResult::Pending) return;
  storagePending_ = false;
  if (result == GhostStorageResult::Loaded) { saved_ = true; atEnd_ = false; }
  if (result == GhostStorageResult::Saved) saved_ = true;
  // Completing disk I/O cannot restart motors or clear an intervening STOP.
  if (state_ != GHOST_STORAGE) return;
  stop(result == GhostStorageResult::Error ? GHOST_SD_ERROR :
      result == GhostStorageResult::Empty ? GHOST_NO_ROUTE : GHOST_READY);
}
void GhostPathController::beginRun(bool home, const SensorSnapshot& s, uint32_t now) {
  returning_ = home; step_ = 0; turnPhase_ = home ? 1 : 0;
  motion_.seed(s, now, !home); updateAt_ = runAt_ = now; elapsed_ = 0;
  if (home) {
    const float wheel = PI * DRIVE_WHEEL_TRACK_MM * 0.5f;
    motion_.startStep({-wheel, wheel}, true); state_ = GHOST_TURN;
  } else {
    motion_.startStep(route_.steps[0], true); state_ = GHOST_REPLAY;
  }
  atEnd_ = false; manualArmed_ = false;
}
void GhostPathController::command(const TxPacket& cmd, const SensorSnapshot& s, uint32_t now) {
  if (cmd.buttons == GHOST_NONE) armed_ = true;
  const bool changed = lastCommand_ != cmd.buttons;
  lastCommand_ = cmd.buttons;
  if (cmd.buttons == GHOST_STOP) {
    if (state_ == GHOST_RECORDING) { motion_.stop(); state_ = GHOST_COASTING; coastAt_ = now; }
    else if (state_ != GHOST_COASTING && state_ != GHOST_STORAGE) {
      if (ghostMoving(state_)) atEnd_ = false;
      stop(GHOST_STOPPED);
    } else if (state_ == GHOST_STORAGE) stop(GHOST_STOPPED);
    return;
  }
  if (!changed || !armed_ || ghostMoving(state_) || storagePending_ || cmd.buttons == GHOST_NONE) return;
  if (CalibrationStore::status() == CalibrationStore::Status::Saving) return;
  armed_ = false;
  if (abs(cmd.joyX) > 5 || abs(cmd.joyY) > 5) return;
  if (cmd.buttons == GHOST_IMU_ZERO) { imuTest_.reset(); return; }
  if (cmd.buttons == GHOST_LOAD || cmd.buttons == GHOST_SAVE) {
    const bool accepted = cmd.buttons == GHOST_LOAD ? GhostStorage::load() : GhostStorage::save(route_);
    if (accepted) { stop(GHOST_STORAGE); storagePending_ = true; }
    else stop(GHOST_SD_ERROR);
    return;
  }
  if (cmd.buttons == GHOST_CALIBRATE) {
    atEnd_ = false;
    if (!safe(s, now)) return;
    motion_.startCalibration(s, now); state_ = GHOST_CALIBRATING; return;
  }
  if (cmd.buttons != GHOST_RECORD && cmd.buttons != GHOST_PLAY && cmd.buttons != GHOST_HOME) return;
  if (!motion_.calibrated()) { stop(GHOST_CAL_FIRST); return; }
  if (!motion_.fresh(s, now)) { stop(GHOST_ENCODER_FAULT); return; }
  if (cmd.buttons == GHOST_RECORD) {
    route_.count = step_ = 0; saved_ = atEnd_ = false; motion_.seed(s, now, true);
    recorded_[0] = recorded_[1] = 0; runAt_ = now; elapsed_ = 0;
    driveAt_ = now; recordDrive_[0] = recordDrive_[1] = 0;
    recordDirection_[0] = recordDirection_[1] = 0;
    state_ = GHOST_RECORDING; manualArmed_ = true; return;
  }
  if (!safe(s, now)) return;
  if (!route_.valid()) { stop(GHOST_NO_ROUTE); return; }
  if (cmd.buttons == GHOST_HOME && !atEnd_) { stop(GHOST_NOT_AT_END); return; }
  beginRun(cmd.buttons == GHOST_HOME, s, now);
}
void GhostPathController::advance() {
  if (state_ == GHOST_TURN) {
    if (turnPhase_ == 2) { stop(GHOST_DONE); return; }
    turnPhase_ = 0; step_ = 0; state_ = GHOST_RETURN;
    motion_.startStep(route_.reverseStep(step_), true); return;
  }
  if (++step_ < route_.count) {
    motion_.startStep(returning_ ? route_.reverseStep(step_) : route_.steps[step_], false); return;
  }
  if (returning_) {
    const float wheel = PI * DRIVE_WHEEL_TRACK_MM * 0.5f;
    turnPhase_ = 2; state_ = GHOST_TURN; motion_.startStep({-wheel, wheel}, true);
  } else { stop(GHOST_DONE); atEnd_ = true; }
}
void GhostPathController::update(const TxPacket& cmd, const SensorSnapshot& s, uint32_t now) {
  CalibrationStore::poll();
  imuPage_ = cmd.tuneD_GP == 2;
  imuTest_.update(s, CalibrationStore::current(), now);
  if (state_ == GHOST_CAL_SAVING && CalibrationStore::status() != CalibrationStore::Status::Saving) {
    motion_.loadCalibration(CalibrationStore::current());
    stop(CalibrationStore::status() == CalibrationStore::Status::Saved ? GHOST_READY : GHOST_CAL_SAVE_ERROR);
  }
  storage();
  if (cmd.touchAmpx10 != GHOST_SIGNATURE) { stop(GHOST_STOPPED); atEnd_ = false; return; }
  if (autoLoad_) {
    autoLoad_ = false;
    if (GhostStorage::load()) { storagePending_ = true; stop(GHOST_STORAGE); }
    else stop(GHOST_SD_ERROR);
  }
  command(cmd, s, now);
  if (state_ == GHOST_CALIBRATING) {
    if (!safe(s, now)) return;
    const int result = motion_.calibrate(s, now);
    if (result < 0) stop(GHOST_ENCODER_FAULT);
    else if (result > 0) {
      CalibrationData data = CalibrationStore::current(); motion_.exportCalibration(data);
      stop(CalibrationStore::save(data) ? GHOST_CAL_SAVING : GHOST_CAL_SAVE_ERROR);
    }
    return;
  }
  if (!ghostMoving(state_)) {
    const bool manual = state_ == GHOST_IDLE || state_ == GHOST_READY || state_ == GHOST_DONE || state_ == GHOST_STOPPED;
    if (!manual || storagePending_) return;
    if (abs(cmd.joyX) <= 5 && abs(cmd.joyY) <= 5) manualArmed_ = true;
    if (!manualArmed_) return;
    const int throttle = map(cmd.joyY, -100, 100, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
    const int steer = RC_STEERING_DIRECTION * map(cmd.joyX, -100, 100, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
    motion_.manual(constrain(throttle + steer, -MOTOR_PWM_MAX, MOTOR_PWM_MAX), constrain(throttle - steer, -MOTOR_PWM_MAX, MOTOR_PWM_MAX));
    if (throttle || steer) atEnd_ = false;
    return;
  }
  elapsed_ = now - runAt_;
  if (!motion_.measure(s, now)) { stop(GHOST_ENCODER_FAULT); atEnd_ = false; return; }
  if (state_ == GHOST_COASTING) {
    if (!capture(false)) return;
    if (now - coastAt_ < 300) return;
    if (!motion_.stationary()) {
      if (now - coastAt_ >= 2000) { stop(GHOST_STALL); atEnd_ = false; }
      return;
    }
    if (!capture(true)) return;
    atEnd_ = route_.valid();
    if (!atEnd_) { stop(GHOST_NO_ROUTE); return; }
    if (GhostStorage::save(route_)) { storagePending_ = true; stop(GHOST_STORAGE); }
    else stop(GHOST_SD_ERROR);
    return;
  }
  if (elapsed_ > 600000) { stop(GHOST_TIMEOUT); atEnd_ = false; return; }
  if (state_ == GHOST_RECORDING) {
    // The operator drives recording; ToF/IR must not gate encoder capture.
    recordDrive(cmd, now);
    return;
  }
  if (!safe(s, now)) return;
  if (abs(cmd.joyX) > 15 || abs(cmd.joyY) > 15) { stop(GHOST_STOPPED); atEnd_ = false; return; }
  if (now - updateAt_ < 20) return;
  const float dt = (now - updateAt_) * 0.001f; updateAt_ = now;
  const bool finalStep = state_ == GHOST_TURN || step_ + 1 == route_.count || route_.reversalAfter(step_, returning_);
  const int result = motion_.follow(dt, constrain(cmd.speed_GP, 60, 180), now, finalStep);
  if (result < 0) { stop(GHOST_STALL); atEnd_ = false; }
  else if (result > 0) advance();
}
void GhostPathController::fillTelemetry(RxPacket& t) const {
  t.ghostState = tofWaitAt_ ? GHOST_TOF_WAIT : state_;
  t.ghostX = static_cast<int16_t>(constrain(lroundf(motion_.pose().x), -32767L, 32767L));
  t.ghostY = static_cast<int16_t>(constrain(lroundf(motion_.pose().y), -32767L, 32767L));
  t.headingDeg = static_cast<int16_t>(remainderf(motion_.pose().heading * RAD_TO_DEG, 360));
  t.ghostTimeTotal = route_.count; t.ghostTimeProgress = step_;
  t.lapTimeMs = elapsed_; t.pitchDeg = t.rollDeg = 0;
  if (motion_.calibrated()) t.flags |= GHOST_CALIBRATED;
  if (saved_) t.flags |= GHOST_SAVED;
  if (atEnd_) t.flags |= GHOST_AT_END;
  if (imuPage_) {
    imuTest_.fillTelemetry(t);
    if (ghostMoving(state_) && state_ != GHOST_CALIBRATING && motion_.gyroAssisted()) t.lapState |= GHOST_IMU_ASSIST;
  }
}
