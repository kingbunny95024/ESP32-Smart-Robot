#include "ObstacleAvoidController.h"
#include "MotionTof.h"
#include <math.h>

namespace {
constexpr int kLookaheadMm = 450;
constexpr int kReleaseMm = 20;
constexpr int kPivotMm = 35;
constexpr int kSlowFrontMm = 100;
constexpr uint32_t kEscapeTimeoutMs = 12000;
constexpr uint32_t kStartRampMs = 200;
}

void ObstacleAvoidController::stop(AvoidState state) {
  state_ = state; left_ = right_ = 0; manualArmed_ = false;
  steer_ = 0; updateAt_ = 0;
}
void ObstacleAvoidController::enter() {
  stop(AVOID_MANUAL); armed_ = false; lastCommand_ = 0; turns_ = 0; side_ = -1;
}
void ObstacleAvoidController::exit() { stop(AVOID_MANUAL); armed_ = false; }

bool ObstacleAvoidController::readRanges(const SensorSnapshot& s, uint32_t now, int (&mm)[5]) {
  for (uint8_t ray = 0; ray < 5; ++ray) {
    const auto kind = MotionTof::classify(s, ray, now);
    const bool required = (ray >= 1 && ray <= 3) || state_ == AVOID_TURN;
    if (required && kind == MotionTof::Reading::Connection) { stop(AVOID_SENSOR_FAULT); return false; }
    if (required && kind == MotionTof::Reading::Optical) { stop(AVOID_TOF_QUALITY); return false; }
    // Unknown outside rays add no steering, but must be healthy before a tight turn.
    mm[ray] = kind == MotionTof::Reading::TooClose ? 0 :
        kind == MotionTof::Reading::Range ? s.distanceMm[ray] : kLookaheadMm;
  }
  // One close ray means steer away, not "trapped". All five close rays leave
  // no observed front/side exit; do not invent a safe reverse path behind us.
  bool boxed = true;
  for (const int range : mm) boxed = boxed && range < kPivotMm;
  if (boxed) { stop(AVOID_BLOCKED); return false; }
  return true;
}

void ObstacleAvoidController::cruise(const SensorSnapshot& s, int speed, int gap,
                                    uint32_t now, float dt) {
  int mm[5];
  if (!readRanges(s, now, mm)) return;
  const float leftDanger = 1.2f * max(0, kLookaheadMm - mm[0]) + max(0, kLookaheadMm - mm[1]);
  const float rightDanger = 1.2f * max(0, kLookaheadMm - mm[4]) + max(0, kLookaheadMm - mm[3]);
  const float difference = leftDanger - rightDanger;

  const int nearestFront = min(mm[2], min(mm[1], mm[3]));
  if (state_ == AVOID_CRUISE && (mm[2] < gap || nearestFront < kPivotMm)) {
    state_ = AVOID_TURN; stateAt_ = now;
    if (!readRanges(s, now, mm)) return;
  }
  if (state_ == AVOID_TURN) {
    // Re-evaluate the free side as an irregular object's profile changes,
    // like the old controller; retain direction only in a near tie.
    if (fabsf(difference) > 30) side_ = difference > 0 ? 1 : -1;
    if (mm[2] >= gap + kReleaseMm && nearestFront >= kPivotMm + kReleaseMm) {
      state_ = AVOID_CRUISE;
      if (turns_ < UINT16_MAX) ++turns_;
    } else if (now - stateAt_ >= kEscapeTimeoutMs) { stop(AVOID_BLOCKED); return; }
  }

  // Original danger weights and 0.3 steering LPF, normalized to a 20 ms update.
  const float alpha = 1.0f - expf(-17.833747f * dt);
  steer_ += alpha * (difference - steer_);
  if (state_ == AVOID_TURN) steer_ = side_ * speed;
  // The selected PWM is a wheel ceiling: 210 reproduces the old 200/100 profile.
  const float cruiseMax = speed * (200.0f / 210.0f);
  const float cruiseMin = speed * (100.0f / 210.0f);
  const float amount = constrain(static_cast<float>(mm[2] - gap) / (kLookaheadMm - gap), 0.0f, 1.0f);
  // Below 100 mm, remove forward creep progressively. At 35 mm or a raw
  // too-close report, turn in place instead of driving further into the object.
  const float frontScale = constrain(static_cast<float>(nearestFront - kPivotMm) /
      (kSlowFrontMm - kPivotMm), 0.0f, 1.0f);
  const float forward = (cruiseMin + (cruiseMax - cruiseMin) * amount) * frontScale;
  const float limit = static_cast<float>(speed);
  // Only initial launch is ramped; ordinary avoidance never inserts a brake/pause.
  const float launch = min(1.0f, static_cast<float>(now - startedAt_) / kStartRampMs);
  left_ = static_cast<int>(lroundf(constrain(forward + steer_, -limit, limit) * launch));
  right_ = static_cast<int>(lroundf(constrain(forward - steer_, -limit, limit) * launch));
}

void ObstacleAvoidController::update(const TxPacket& cmd, const SensorSnapshot& s, uint32_t now) {
  if (cmd.touchAmpx10 != AVOID_SIGNATURE) { exit(); return; }
  const bool changed = cmd.buttons != lastCommand_;
  lastCommand_ = cmd.buttons;
  if (cmd.buttons == AVOID_CMD_NONE) armed_ = true;
  if (cmd.buttons == AVOID_CMD_STOP) { stop(AVOID_MANUAL); return; }
  if (changed && armed_ && cmd.buttons == AVOID_CMD_START && state_ == AVOID_MANUAL) {
    armed_ = false;
    if (abs(cmd.joyX) > 5 || abs(cmd.joyY) > 5) return;
    state_ = AVOID_CRUISE; manualArmed_ = false; startedAt_ = now;
  }
  if (state_ == AVOID_MANUAL) {
    if (abs(cmd.joyX) <= 5 && abs(cmd.joyY) <= 5) manualArmed_ = true;
    return;
  }
  if (!avoidRunning(state_)) return;
  if (abs(cmd.joyX) > 15 || abs(cmd.joyY) > 15) { stop(AVOID_MANUAL); return; }
  const uint32_t elapsed = now - updateAt_;
  const float dt = updateAt_ == 0 ? 0.02f : (elapsed < 50U ? elapsed : 50U) * 0.001f;
  updateAt_ = now;
  cruise(s, constrain(static_cast<int>(cmd.speed_GP), 80, 255),
      constrain(static_cast<int>(cmd.tuneP_GP), 8, 30) * 10, now, dt);
}

void ObstacleAvoidController::fillTelemetry(RxPacket& t) const {
  t.ghostState = state_; t.ghostX = side_; t.ghostTimeProgress = turns_;
}
