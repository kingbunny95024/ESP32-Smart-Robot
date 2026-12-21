#include "GhostImuTest.h"
#include <math.h>

void GhostImuTest::reset() { seeded_ = false; encoder_ = gyro_ = fused_ = 0; status_ = GIMU_ENCODERS; yaw_.reset(true); }
void GhostImuTest::update(const SensorSnapshot& s, const CalibrationData& data, uint32_t now) {
  if (!(data.flags & CAL_ENCODERS) || !calibrationValid(data) || !s.encodersReady || now - s.encoderSampleAt > 160) {
    status_ = GIMU_ENCODERS; seeded_ = false; return;
  }
  const int32_t raw[] = {s.leftEncoderTicks, s.rightEncoderTicks};
  if (!seeded_) {
    previous_[0] = raw[0]; previous_[1] = raw[1]; sampleAt_ = s.encoderSampleAt; seeded_ = true;
  }
  status_ = GIMU_COMPARING;
  if (!calibrationGyroMatches(data, s.imuIdentity)) status_ = GIMU_CALIBRATE;
  else if (!s.imuReady || now - s.imuSampleAt > 60 || !isfinite(s.gyroZRawDps) ||
      !isfinite(s.accelerationG) || !isfinite(s.imuTemperatureC) || fabsf(s.gyroZRawDps) >= 249) status_ = GIMU_WAIT;
  else if (fabsf(s.pitchDegrees) > 10 || fabsf(s.rollDegrees) > 10 || s.accelerationG < 0.8f || s.accelerationG > 1.2f) status_ = GIMU_TILT;
  else if (fabsf(s.imuTemperatureC - data.gyroTemperatureC) > 8) status_ = GIMU_TEMPERATURE;
  if (s.encoderSampleAt == sampleAt_) return;
  const float dt = (s.encoderSampleAt - sampleAt_) * 0.001f;
  float travel[2];
  for (uint8_t motor = 0; motor < 2; ++motor) {
    const uint8_t index = data.encoderForMotor[motor];
    const int32_t delta = static_cast<int32_t>(static_cast<uint32_t>(raw[index]) - static_cast<uint32_t>(previous_[index]));
    travel[motor] = delta * data.sign[index] * (DRIVE_WHEEL_DIAMETER_MM * PI / AS5600_COUNTS_PER_REVOLUTION);
  }
  previous_[0] = raw[0]; previous_[1] = raw[1]; sampleAt_ = s.encoderSampleAt;
  if (dt <= 0 || dt > 0.16f || fabsf(travel[0]) > 800 * dt + 2 || fabsf(travel[1]) > 800 * dt + 2) {
    status_ = GIMU_ENCODERS; return;
  }
  encoder_ += (travel[1] - travel[0]) / DRIVE_WHEEL_TRACK_MM;
  if (status_ != GIMU_COMPARING) { fused_ = encoder_; return; }
  const float wheelTurn = (travel[1] - travel[0]) / DRIVE_WHEEL_TRACK_MM;
  yaw_.update(wheelTurn, dt, s, data, now);
  status_ = yaw_.status();
  gyro_ = yaw_.gyro();
  const float turn = yaw_.active() ? yaw_.rate() * dt : wheelTurn;
  // Time-based complementary yaw filter: gyro predicts short-term turns;
  // encoder heading anchors the slow component. Acceleration cannot anchor yaw.
  const float alpha = 0.75f / (0.75f + dt);
  fused_ += turn;
  fused_ += (1 - alpha) * remainderf(encoder_ - fused_, 2 * PI);
}
void GhostImuTest::fillTelemetry(RxPacket& t) const {
  t.lapState = GHOST_IMU_PAGE | status_;
  t.ghostX = static_cast<int16_t>(lroundf(remainderf(encoder_ * RAD_TO_DEG, 360) * 100));
  t.ghostY = static_cast<int16_t>(lroundf(remainderf(gyro_ * RAD_TO_DEG, 360) * 100));
  t.headingDeg = static_cast<int16_t>(lroundf(remainderf(fused_ * RAD_TO_DEG, 360) * 100));
}
