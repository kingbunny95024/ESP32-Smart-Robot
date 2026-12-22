#include "ShapeDrawingController.h"
#include "ShapeDrawingConfig.h"
#include "MotionTof.h"
#include <math.h>

namespace {
namespace C = ShapeDrawingConfig;
constexpr float kMmPerTick = DRIVE_WHEEL_DIAMETER_MM * PI / AS5600_COUNTS_PER_REVOLUTION;
int32_t tickDifference(int32_t value, int32_t previous) {
  return static_cast<int32_t>(static_cast<uint32_t>(value) - static_cast<uint32_t>(previous));
}
}

void ShapeDrawingController::enter() {
  stop(SHAPE_MANUAL);
  commandsArmed_ = false; lastCommand_ = SHAPE_CMD_NONE;
  pose_ = {}; elapsed_ = 0; progress_ = completed_ = 0;
}
void ShapeDrawingController::exit() { stop(SHAPE_STOPPED); commandsArmed_ = false; }
void ShapeDrawingController::stop(ShapeState state) {
  state_ = state; output_[0] = output_[1] = 0;
  calibrationOutput_[0] = calibrationOutput_[1] = 0;
  integral_[0] = integral_[1] = 0; rate_ = 0; manualArmed_ = false;
  tofPaused_ = false;
}
bool ShapeDrawingController::fresh(const SensorSnapshot& s, uint32_t now) const {
  return s.encodersReady && now - s.encoderSampleAt <= C::encoderFreshMs;
}
void ShapeDrawingController::seed(const SensorSnapshot& s, uint32_t now) {
  previous_[0] = calibrationStart_[0] = s.leftEncoderTicks;
  previous_[1] = calibrationStart_[1] = s.rightEncoderTicks;
  sampleAt_ = s.encoderSampleAt; updateAt_ = runAt_ = now;
  pose_ = {}; elapsed_ = 0; progress_ = completed_ = rate_ = 0;
  tofPaused_ = false; tofMissing_ = 0; tofPauseTotal_ = 0;
  for (uint8_t i = 0; i < 2; ++i) {
    travel_[i] = velocity_[i] = integral_[i] = goalStart_[i] = lastMotion_[i] = 0;
    motionAt_[i] = now; output_[i] = 0;
  }
}

void ShapeDrawingController::handleCommand(const TxPacket& cmd, const SensorSnapshot& s, uint32_t now) {
  if (cmd.buttons == SHAPE_CMD_NONE) commandsArmed_ = true;
  const bool changed = cmd.buttons != lastCommand_;
  lastCommand_ = cmd.buttons;
  if (cmd.buttons == SHAPE_CMD_STOP) {
    if (state_ != SHAPE_STOPPED) stop(SHAPE_STOPPED);
    return;
  }
  if (!changed || !commandsArmed_ || shapeMoving(state_)) return;
  if (cmd.buttons != SHAPE_CMD_START && cmd.buttons != SHAPE_CMD_CALIBRATE) return;
  // An explicit calibration is also the recovery action for CAL FIRST and
  // sensor/stall faults. START alone must never clear a latched fault.
  if (shapeFault(state_) && cmd.buttons != SHAPE_CMD_CALIBRATE) return;
  commandsArmed_ = false;
  if (!fresh(s, now)) { stop(SHAPE_SENSOR_FAULT); return; }
  if (abs(cmd.joyX) > 5 || abs(cmd.joyY) > 5) { stop(SHAPE_STOPPED); return; }
  if (cmd.buttons == SHAPE_CMD_CALIBRATE) {
    calibrated_ = false; seed(s, now); state_ = SHAPE_CALIBRATING; manualArmed_ = false;
    calibrationMotor_ = 0; calibrationCoasting_ = false; calibrationAt_ = now;
    calibrationOutput_[0] = calibrationOutput_[1] = 0;
    return;
  }
  if (!calibrated_) { stop(SHAPE_NEEDS_CALIBRATION); return; }
  if (!path_.build(cmd.tuneP_GP, cmd.shapeSizeCm, DRIVE_WHEEL_TRACK_MM)) {
    stop(SHAPE_BOUNDARY); return;
  }
  shape_ = cmd.tuneP_GP; size_ = cmd.shapeSizeCm;
  speed_ = constrain(cmd.speed_GP, SHAPE_MIN_SPEED, SHAPE_MAX_SPEED);
  runLimitMs_ = min(C::runTimeoutMs,
      static_cast<uint32_t>(path_.total() / SHAPE_MIN_SPEED * 4000) + 30000U);
  seed(s, now); segment_ = 0; manualArmed_ = false; beginSegment(now);
}

void ShapeDrawingController::calibrate(const SensorSnapshot& s, uint32_t now) {
  const int32_t readings[2] = {s.leftEncoderTicks, s.rightEncoderTicks};
  if (calibrationCoasting_) {
    if (now - calibrationAt_ < C::calibrationCoastMs) return;
    if (++calibrationMotor_ == 2) { calibrated_ = true; stop(SHAPE_STOPPED); return; }
    calibrationStart_[0] = readings[0]; calibrationStart_[1] = readings[1];
    calibrationCoasting_ = false; calibrationAt_ = now;
  }
  if (now - calibrationAt_ > C::calibrationTimeoutMs) { stop(SHAPE_STALLED); return; }
  const int32_t delta[] = {tickDifference(readings[0], calibrationStart_[0]),
      tickDifference(readings[1], calibrationStart_[1])};
  const uint8_t encoder = abs(delta[0]) >= abs(delta[1]) ? 0 : 1;
  if (abs(delta[encoder]) > AS5600_COUNTS_PER_REVOLUTION / 2) { stop(SHAPE_SENSOR_FAULT); return; }
  if (abs(delta[encoder]) < C::calibrationTicks) {
    calibrationOutput_[calibrationMotor_] = min(100,
        C::calibrationPwm + static_cast<int>((now - calibrationAt_) / 30));
    return;
  }
  // A single driven motor must identify one distinct encoder unambiguously.
  if (abs(delta[1 - encoder]) * 2 >= abs(delta[encoder]) ||
      (calibrationMotor_ == 1 && encoder == motorEncoder_[0])) { stop(SHAPE_SENSOR_FAULT); return; }
  motorEncoder_[calibrationMotor_] = encoder;
  sign_[encoder] = delta[encoder] >= 0 ? 1 : -1;
  calibrationOutput_[calibrationMotor_] = 0;
  calibrationCoasting_ = true; calibrationAt_ = now;
}

bool ShapeDrawingController::measure(const SensorSnapshot& s, uint32_t now) {
  if (s.encoderSampleAt == sampleAt_) return true;
  const float dt = (s.encoderSampleAt - sampleAt_) * 0.001f;
  if (dt <= 0 || dt > C::encoderFreshMs * 0.001f) { stop(SHAPE_SENSOR_FAULT); return false; }
  const int32_t readings[2] = {s.leftEncoderTicks, s.rightEncoderTicks};
  float delta[2];
  for (uint8_t i = 0; i < 2; ++i) {
    delta[i] = tickDifference(readings[i], previous_[i]) * sign_[i] * kMmPerTick;
    if (fabsf(delta[i]) > 800.0f * dt + 2.0f) { stop(SHAPE_SENSOR_FAULT); return false; }
    previous_[i] = readings[i]; travel_[i] += delta[i];
    const float alpha = dt / (0.06f + dt);
    velocity_[i] += alpha * (delta[i] / dt - velocity_[i]);
    if (fabsf(travel_[i] - lastMotion_[i]) > 0.5f || abs(output_[i]) < 45) {
      lastMotion_[i] = travel_[i]; motionAt_[i] = now;
    } else if (now - motionAt_[i] > C::stallMs) { stop(SHAPE_STALLED); return false; }
  }
  sampleAt_ = s.encoderSampleAt;
  ShapePath::advance(pose_, (delta[0] + delta[1]) * 0.5f,
      (delta[1] - delta[0]) / DRIVE_WHEEL_TRACK_MM);
  const float centerX = (path_.minX() + path_.maxX()) * 0.5f;
  const float centerY = (path_.minY() + path_.maxY()) * 0.5f;
  const float centerLimit = C::areaSpanMm * 0.5f - C::bodyRadiusMm;
  if (fabsf(pose_.x - centerX) > centerLimit || fabsf(pose_.y - centerY) > centerLimit) {
    stop(SHAPE_BOUNDARY); return false;
  }
  return true;
}

void ShapeDrawingController::beginSegment(uint32_t now) {
  const ShapeSegment& segment = path_.segment(segment_);
  goalDelta_[0] = segment.distance - segment.turn * DRIVE_WHEEL_TRACK_MM * 0.5f;
  goalDelta_[1] = segment.distance + segment.turn * DRIVE_WHEEL_TRACK_MM * 0.5f;
  progress_ = rate_ = 0; segmentAt_ = now; settledAt_ = 0; state_ = SHAPE_RUNNING;
  integral_[0] = integral_[1] = 0;
}

int ShapeDrawingController::wheelOutput(uint8_t wheel, float targetSpeed, float error, float dt) {
  if ((state_ == SHAPE_SETTLING || fabsf(targetSpeed) < 0.5f) && fabsf(error) <= C::wheelToleranceMm) {
    integral_[wheel] = 0; return 0;
  }
  const float velocityError = targetSpeed - velocity_[wheel];
  const float candidate = constrain(integral_[wheel] + velocityError * dt * C::integralGain,
      -C::integralLimit, C::integralLimit);
  const float feedForward = fabsf(targetSpeed) < 0.5f ? 0 : copysignf(38.0f, targetSpeed) + 0.25f * targetSpeed;
  const float effort = feedForward + C::velocityGain * velocityError + candidate;
  if (fabsf(effort) < C::maximumPwm || effort * velocityError < 0) integral_[wheel] = candidate;
  return constrain(static_cast<int>(lroundf(feedForward + C::velocityGain * velocityError + integral_[wheel])), -C::maximumPwm, C::maximumPwm);
}

void ShapeDrawingController::follow(float dt, uint32_t now) {
  const float length = path_.weight(segment_);
  const float remaining = fmaxf(0, length - progress_);
  const float wantedRate = fminf(speed_, sqrtf(2.0f * C::acceleration * remaining));
  rate_ += constrain(wantedRate - rate_, -C::acceleration * dt, C::acceleration * dt);
  // Keep the reference just ahead of the slower wheel. Drag slows the planned
  // trajectory instead of accumulating an ever-growing clock-based error.
  float measuredProgress = length;
  for (uint8_t i = 0; i < 2; ++i) {
    const float ratio = goalDelta_[i] / length;
    if (fabsf(ratio) > 0.01f)
      measuredProgress = fminf(measuredProgress, (travel_[i] - goalStart_[i]) / ratio);
  }
  const float next = fminf(length, progress_ + rate_ * dt);
  const float allowed = fmaxf(progress_, measuredProgress + C::lookaheadMm);
  const float previousProgress = progress_;
  progress_ = fminf(next, allowed);
  const float referenceRate = (progress_ - previousProgress) / dt;
  if (progress_ >= length) { rate_ = 0; state_ = SHAPE_SETTLING; }
  bool settled = state_ == SHAPE_SETTLING;
  for (uint8_t i = 0; i < 2; ++i) {
    const float ratio = goalDelta_[i] / length;
    const float error = goalStart_[i] + ratio * progress_ - travel_[i];
    if (fabsf(error) > C::trackingLimitMm) { stop(SHAPE_STALLED); return; }
    // The lagging wheel needs catch-up headroom above cruise speed; clamping
    // correction to cruise made a load-induced heading error persist all leg.
    const float correctionLimit = speed_ + 60.0f;
    const float targetSpeed = constrain(ratio * referenceRate + C::positionGain * error,
        -correctionLimit, correctionLimit);
    output_[i] = wheelOutput(i, targetSpeed, error, dt);
    settled = settled && fabsf(error) <= C::wheelToleranceMm && fabsf(velocity_[i]) < 8.0f;
  }
  const uint32_t segmentLimit = static_cast<uint32_t>(length / SHAPE_MIN_SPEED * 4000) + C::settleTimeoutMs;
  if (now - segmentAt_ > segmentLimit) { stop(SHAPE_TIMEOUT); return; }
  if (!settled) { settledAt_ = 0; return; }
  output_[0] = output_[1] = 0;
  if (settledAt_ == 0) settledAt_ = now;
  if (now - settledAt_ < C::settleMs) return;
  completed_ += length;
  for (uint8_t i = 0; i < 2; ++i) goalStart_[i] += goalDelta_[i];
  if (++segment_ == path_.count()) { progress_ = 0; stop(SHAPE_DONE); }
  else beginSegment(now);
}

bool ShapeDrawingController::proximitySafe(const SensorSnapshot& s, uint32_t now) {
  uint8_t missing = 0;
  for (uint8_t i = 0; i < 5; ++i) {
    const auto reading = MotionTof::classify(s, i, now);
    if (reading == MotionTof::Reading::TooClose ||
        (reading == MotionTof::Reading::Range &&
         s.distanceMm[i] <= Proximity::stopDistance(i, C::obstacleGapMm))) {
      stop(SHAPE_OBSTACLE); return false;
    }
    if (i >= 1 && i <= 3 && (reading == MotionTof::Reading::Connection ||
        reading == MotionTof::Reading::Optical)) missing |= 1U << i;
  }
  if (missing != 0) {
    tofMissing_ = missing; tofGoodAt_ = 0;
    if (!tofPaused_) { tofPaused_ = true; tofWaitAt_ = now; }
  }
  if (tofPaused_) {
    output_[0] = output_[1] = 0; integral_[0] = integral_[1] = 0; rate_ = 0;
    updateAt_ = now; settledAt_ = 0;
    if (now - tofWaitAt_ >= 1500 || tofPauseTotal_ + now - tofWaitAt_ >= 5000) {
      stop(SHAPE_TOF_FAULT); return false;
    }
    if (missing != 0) return false;
    if (tofGoodAt_ == 0) tofGoodAt_ = now;
    if (now - tofGoodAt_ < 150) return false;
    const uint32_t paused = now - tofWaitAt_;
    segmentAt_ += paused; runAt_ += paused; tofPauseTotal_ += paused;
    tofPaused_ = false; tofMissing_ = 0;
    return false; // Resume with a normal control interval on the next update.
  }
  return true;
}

void ShapeDrawingController::update(const TxPacket& cmd, const SensorSnapshot& s, uint32_t now) {
  if (cmd.touchAmpx10 != SHAPE_SIGNATURE) { stop(SHAPE_STOPPED); commandsArmed_ = false; return; }
  handleCommand(cmd, s, now);
  if (!shapeMoving(state_)) {
    if (!shapeFault(state_) && abs(cmd.joyX) <= 5 && abs(cmd.joyY) <= 5) manualArmed_ = true;
    return;
  }
  elapsed_ = now - runAt_ + tofPauseTotal_;
  if (!fresh(s, now)) { calibrated_ = false; stop(SHAPE_SENSOR_FAULT); return; }
  if (now - runAt_ > (state_ == SHAPE_CALIBRATING ? 10000U : runLimitMs_)) { stop(SHAPE_TIMEOUT); return; }
  if (state_ == SHAPE_CALIBRATING) { calibrate(s, now); return; }
  const bool protectionReady = proximitySafe(s, now);
  if (!shapeMoving(state_)) return;
  // Keep odometry current while stopped so coasting is not lost on recovery.
  if (!measure(s, now) || !protectionReady) return;
  speed_ = constrain(cmd.speed_GP, SHAPE_MIN_SPEED, SHAPE_MAX_SPEED);
  if (MotionTof::forwardClearance(s, now) < 180) speed_ = SHAPE_MIN_SPEED;
  if (now - updateAt_ < C::controlMs) return;
  const float dt = (now - updateAt_) * 0.001f;
  updateAt_ = now;
  if (dt > 0.2f) { stop(SHAPE_SENSOR_FAULT); return; }
  follow(dt, now);
}

void ShapeDrawingController::fillTelemetry(RxPacket& telemetry) const {
  telemetry.ghostState = tofPaused_ ? SHAPE_TOF_PAUSED : state_;
  telemetry.ghostX = static_cast<int16_t>(lroundf(pose_.x));
  telemetry.ghostY = static_cast<int16_t>(lroundf(pose_.y));
  telemetry.headingDeg = static_cast<int16_t>(lroundf(pose_.heading * 180.0f / PI));
  telemetry.ghostTimeTotal = size_ | (static_cast<uint16_t>(tofMissing_) << 8);
  telemetry.ghostTimeProgress = path_.total() > 0 ?
      constrain(static_cast<int>(lroundf(1000 * (completed_ + progress_) / path_.total())), 0, 1000) : 0;
  telemetry.lapState = shape_; telemetry.lapTimeMs = elapsed_;
  telemetry.pitchDeg = static_cast<int8_t>(constrain(static_cast<int>(lroundf(
      fmaxf(fabsf(velocity_[0]), fabsf(velocity_[1])) * 0.5f)), 0, 127));
  telemetry.rollDeg = static_cast<int8_t>(speed_ / 2);
  if (calibrated_) telemetry.flags |= SHAPE_FLAG_CALIBRATED;
}
