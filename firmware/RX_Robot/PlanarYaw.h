#pragma once
#include "Sensors.h"
#include "CalibrationData.h"
#include "GhostImuProtocol.h"

// Hardware test: route/encoder yaw is clockwise-positive, IMU body yaw is
// counterclockwise-positive (X forward, Y left, Z up). Keep motors unchanged.
class PlanarYaw {
 public:
  static constexpr int8_t gyroToRoute = -1;
  void reset(bool keepDirection = false) {
    encoder_ = gyroRaw_ = fused_ = rate_ = 0;
    cross_ = wheelEnergy_ = gyroEnergy_ = turned_ = 0;
    active_ = false;
    if (!keepDirection) aligned_ = false;
  }
  float update(float wheelTurn, float dt, const SensorSnapshot& s,
               const CalibrationData& data, uint32_t now) {
    if (profile_ != data.checksum) { reset(); profile_ = data.checksum; }
    encoder_ += wheelTurn; active_ = false; rate_ = 0;
    status_ = health(s, data, now);
    if (status_ != GIMU_COMPARING || dt <= 0 || dt > 0.16f) {
      fused_ += wheelTurn;
      return wheelTurn;
    }
    const float rawRate = (s.gyroZRawDps - data.gyroBiasDps) * DEG_TO_RAD;
    const float gyroTurn = rawRate * dt;
    gyroRaw_ += gyroTurn;
    if (!aligned_ && fabsf(wheelTurn) > 0.002f && fabsf(rawRate) > 5 * DEG_TO_RAD) {
      cross_ += wheelTurn * gyroTurn;
      wheelEnergy_ += wheelTurn * wheelTurn;
      gyroEnergy_ += gyroTurn * gyroTurn;
      turned_ += fabsf(wheelTurn);
      if (turned_ >= 15 * DEG_TO_RAD && gyroEnergy_ > 0) {
        const float ratio = sqrtf(gyroEnergy_ / wheelEnergy_);
        const float correlation = fabsf(cross_) / sqrtf(wheelEnergy_ * gyroEnergy_);
        if (ratio > 0.5f && ratio < 1.8f && correlation > 0.9f && cross_ < 0) aligned_ = true;
        else { cross_ = wheelEnergy_ = gyroEnergy_ = turned_ = 0; }
      }
    }
    if (!aligned_) { status_ = GIMU_ALIGNING; fused_ += wheelTurn; return wheelTurn; }
    rate_ = gyroToRoute * rawRate;
    const float wheelRate = wheelTurn / dt;
    // Disagreement can mean clipping, lifting or a changed mount. Large errors
    // must not become positive-feedback steering corrections.
    if (fabsf(rate_ - wheelRate) > fmaxf(30 * DEG_TO_RAD, fabsf(wheelRate) * 0.8f)) {
      status_ = GIMU_DISAGREE; fused_ += wheelTurn; return wheelTurn;
    }
    active_ = true;
    const float turn = 0.75f * rate_ * dt + 0.25f * wheelTurn;
    fused_ += turn;
    return turn;
  }
  static uint8_t health(const SensorSnapshot& s, const CalibrationData& data, uint32_t now) {
    if (!calibrationValid(data) || !calibrationGyroMatches(data, s.imuIdentity)) return GIMU_CALIBRATE;
    if (!s.imuReady || !s.imuConfigOk || now - s.imuSampleAt > 60 ||
        !isfinite(s.gyroZRawDps) || !isfinite(s.accelerationG) ||
        !isfinite(s.imuTemperatureC) || fabsf(s.gyroZRawDps) >= 249) return GIMU_WAIT;
    if (!isfinite(s.pitchDegrees) || !isfinite(s.rollDegrees) || fabsf(s.pitchDegrees) > 10 ||
        fabsf(s.rollDegrees) > 10 || s.accelerationG < 0.8f || s.accelerationG > 1.2f) return GIMU_TILT;
    if (fabsf(s.imuTemperatureC - data.gyroTemperatureC) > 8) return GIMU_TEMPERATURE;
    return GIMU_COMPARING;
  }
  bool active() const { return active_; }
  int8_t direction() const { return gyroToRoute; }
  bool aligned() const { return aligned_; }
  float rate() const { return rate_; }
  float encoder() const { return encoder_; }
  float gyro() const { return gyroRaw_ * gyroToRoute; }
  float fused() const { return fused_; }
  uint8_t status() const { return status_; }
 private:
  uint32_t profile_ = 0;
  bool aligned_ = false;
  bool active_ = false;
  uint8_t status_ = GIMU_ALIGNING;
  float encoder_ = 0, gyroRaw_ = 0, fused_ = 0, rate_ = 0;
  float cross_ = 0, wheelEnergy_ = 0, gyroEnergy_ = 0, turned_ = 0;
};
