#include "GhostMotion.h"
#include <math.h>

namespace {
constexpr float kMmPerTick = DRIVE_WHEEL_DIAMETER_MM * PI / AS5600_COUNTS_PER_REVOLUTION;
int32_t difference(int32_t a, int32_t b) {
  return static_cast<int32_t>(static_cast<uint32_t>(a) - static_cast<uint32_t>(b));
}
}
void GhostMotion::loadCalibration(const CalibrationData& data) {
  calibration_ = data;
  calibrated_ = (data.flags & CAL_ENCODERS) != 0 && calibrationValid(data);
  if (!calibrated_) return;
  for (uint8_t i = 0; i < 2; ++i) { sign_[i] = data.sign[i]; map_[i] = data.encoderForMotor[i]; }
}
void GhostMotion::exportCalibration(CalibrationData& data) const {
  if (!calibrated_) return;
  data.flags |= CAL_ENCODERS;
  for (uint8_t i = 0; i < 2; ++i) { data.sign[i] = sign_[i]; data.encoderForMotor[i] = map_[i]; }
  data.checksum = calibrationChecksum(data);
}
bool GhostMotion::fresh(const SensorSnapshot& s, uint32_t now) const {
  return s.encodersReady && now - s.encoderSampleAt <= 160;
}
void GhostMotion::stop() {
  output_[0] = output_[1] = 0;
  integral_[0] = integral_[1] = 0; rate_ = 0;
}
void GhostMotion::seed(const SensorSnapshot& s, uint32_t now, bool clearPose) {
  stop(); sampleAt_ = s.encoderSampleAt;
  yaw_.reset(true);
  previous_[0] = s.leftEncoderTicks; previous_[1] = s.rightEncoderTicks;
  for (uint8_t i = 0; i < 2; ++i) {
    travel_[i] = pathTravel_[i] = velocity_[i] = goal_[i] = lastMotion_[i] = 0;
    motionAt_[i] = now;
  }
  if (clearPose) pose_ = {};
}
void GhostMotion::startCalibration(const SensorSnapshot& s, uint32_t now) {
  seed(s, now, true); calibrated_ = false; motor_ = 0; coasting_ = false;
  calibrationStart_[0] = s.leftEncoderTicks;
  calibrationStart_[1] = s.rightEncoderTicks; calibrationAt_ = now;
}
int GhostMotion::calibrate(const SensorSnapshot& s, uint32_t now) {
  if (!fresh(s, now)) { stop(); return -1; }
  const int32_t raw[] = {s.leftEncoderTicks, s.rightEncoderTicks};
  if (coasting_) {
    if (now - calibrationAt_ < 250) return 0;
    if (++motor_ == 2) { calibrated_ = true; seed(s, now, true); return 1; }
    calibrationStart_[0] = raw[0]; calibrationStart_[1] = raw[1];
    coasting_ = false; calibrationAt_ = now;
  }
  if (now - calibrationAt_ > 2500) { stop(); return -1; }
  const int32_t delta[] = {difference(raw[0], calibrationStart_[0]), difference(raw[1], calibrationStart_[1])};
  const uint8_t encoder = abs(delta[0]) >= abs(delta[1]) ? 0 : 1;
  if (abs(delta[encoder]) > 2048) { stop(); return -1; }
  if (abs(delta[encoder]) < 450) {
    output_[motor_] = min(100, 65 + static_cast<int>((now - calibrationAt_) / 30));
    return 0;
  }
  if (abs(delta[1 - encoder]) * 2 >= abs(delta[encoder]) ||
      (motor_ == 1 && encoder == map_[0])) { stop(); return -1; }
  map_[motor_] = encoder; sign_[encoder] = delta[encoder] >= 0 ? 1 : -1;
  stop(); coasting_ = true; calibrationAt_ = now;
  return 0;
}
bool GhostMotion::measure(const SensorSnapshot& s, uint32_t now) {
  if (!fresh(s, now)) return false;
  if (s.encoderSampleAt == sampleAt_) return true;
  const float dt = (s.encoderSampleAt - sampleAt_) * 0.001f;
  if (dt <= 0 || dt > 0.16f) return false;
  const int32_t raw[] = {s.leftEncoderTicks, s.rightEncoderTicks};
  float delta[2];
  for (uint8_t motor = 0; motor < 2; ++motor) {
    const uint8_t encoder = map_[motor];
    delta[motor] = difference(raw[encoder], previous_[encoder]) * sign_[encoder] * kMmPerTick;
    if (fabsf(delta[motor]) > 800 * dt + 2) return false;
  }
  for (uint8_t i = 0; i < 2; ++i) {
    travel_[i] += delta[i];
    velocity_[i] += dt / (0.06f + dt) * (delta[i] / dt - velocity_[i]);
  }
  previous_[0] = raw[0]; previous_[1] = raw[1]; sampleAt_ = s.encoderSampleAt;
  const float distance = (delta[0] + delta[1]) * 0.5f;
  const float turn = yaw_.update((delta[1] - delta[0]) / DRIVE_WHEEL_TRACK_MM, dt, s, calibration_, now);
  pathTravel_[0] += distance - turn * DRIVE_WHEEL_TRACK_MM * 0.5f;
  pathTravel_[1] += distance + turn * DRIVE_WHEEL_TRACK_MM * 0.5f;
  ShapePath::advance(pose_, distance, turn);
  return true;
}
void GhostMotion::startStep(GhostStep s, bool newRun) {
  for (uint8_t i = 0; i < 2; ++i) goal_[i] = newRun ? pathTravel_[i] : goal_[i] + delta_[i];
  delta_[0] = s.left; delta_[1] = s.right;
  length_ = fmaxf(fabsf(s.left), fabsf(s.right)); progress_ = 0; settledAt_ = 0;
  if (newRun) { stop(); lastMotion_[0] = travel_[0]; lastMotion_[1] = travel_[1]; motionAt_[0] = motionAt_[1] = 0; }
}
int GhostMotion::follow(float dt, uint8_t speed, uint32_t now, bool finalStep) {
  if (dt <= 0 || dt > 0.2f || length_ < 0.05f) return -1;
  const float wanted = finalStep ? fminf(speed, sqrtf(360 * fmaxf(0, length_ - progress_))) : speed;
  rate_ += constrain(wanted - rate_, -180 * dt, 180 * dt);
  float measured = length_;
  for (uint8_t i = 0; i < 2; ++i) {
    const float ratio = delta_[i] / length_;
    if (fabsf(ratio) > 0.01f) measured = fminf(measured, (pathTravel_[i] - goal_[i]) / ratio);
  }
  const float previous = progress_;
  progress_ = fminf(length_, fminf(progress_ + rate_ * dt, fmaxf(progress_, measured + 12)));
  const float referenceRate = (progress_ - previous) / dt;
  bool settled = progress_ >= length_;
  for (uint8_t i = 0; i < 2; ++i) {
    const float ratio = delta_[i] / length_;
    const float error = goal_[i] + ratio * progress_ - pathTravel_[i];
    if (fabsf(error) > 120) return -1;
    const float target = constrain(ratio * referenceRate + 3 * error, -speed - 60.0f, speed + 60.0f);
    const float velocityError = target - velocity_[i];
    const float candidate = constrain(integral_[i] + velocityError * dt * 1.2f, -85.0f, 85.0f);
    const float feed = fabsf(target) < 0.5f ? 0 : copysignf(38, target) + 0.25f * target;
    const float effort = feed + 0.45f * velocityError + candidate;
    if (fabsf(effort) < 200 || effort * velocityError < 0) integral_[i] = candidate;
    output_[i] = constrain(static_cast<int>(lroundf(feed + 0.45f * velocityError + integral_[i])), -200, 200);
    if (finalStep && progress_ >= length_ && fabsf(error) <= 1.5f) { output_[i] = 0; integral_[i] = 0; }
    settled = settled && fabsf(error) <= 2 && fabsf(velocity_[i]) < 8;
    if (motionAt_[i] == 0 || fabsf(travel_[i] - lastMotion_[i]) > 0.5f || abs(output_[i]) < 45) {
      motionAt_[i] = now; lastMotion_[i] = travel_[i];
    } else if (now - motionAt_[i] > 2500) return -1;
  }
  if (!finalStep && progress_ >= length_) return 1;
  if (yaw_.active() && fabsf(yaw_.rate()) > 4 * DEG_TO_RAD) settled = false;
  if (!settled) { settledAt_ = 0; return 0; }
  if (settledAt_ == 0) settledAt_ = now;
  return now - settledAt_ >= 150 ? 1 : 0;
}
