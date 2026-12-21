#include "SensorTestController.h"
#include "MotionTof.h"
#include <math.h>

namespace {
int16_t scaled(float value, float scale) {
  return isfinite(value) ? static_cast<int16_t>(lroundf(constrain(value * scale, -32767.0f, 32767.0f))) : 0;
}
}
void SensorTestController::update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now) {
  sensors_ = sensors; now_ = now;
  valid_ = command.touchAmpx10 == SENSOR_TEST_SIGNATURE;
  page_ = command.tuneD_GP < SENSOR_PAGE_COUNT ? command.tuneD_GP : 0;
}
void SensorTestController::fillTelemetry(RxPacket& t) const {
  t.ghostState = valid_ ? page_ : 255;
  t.ghostX = t.ghostY = t.headingDeg = t.pitchDeg = t.rollDeg = 0;
  t.ghostTimeTotal = t.ghostTimeProgress = 0; t.lapTimeMs = 0; t.lapState = 0;
  if (!valid_) return;
  if (page_ == SENSOR_PAGE_IMU) fillImu(t);
  else if (page_ == SENSOR_PAGE_TOF) fillTof(t);
  else fillWheels(t);
}
void SensorTestController::fillImu(RxPacket& t) const {
  const SensorSnapshot& s = sensors_;
  bool fresh = s.imuReady && s.imuSampleAt != 0 && now_ - s.imuSampleAt <= 60 && isfinite(s.imuTemperatureC);
  for (uint8_t i = 0; i < 3; ++i) fresh &= isfinite(s.accelerationAxesG[i]) && isfinite(s.gyroAxesDps[i]);
  t.lapState = (fresh ? SENSOR_IMU_FRESH : 0) | (s.imuConfigOk ? SENSOR_IMU_CONFIG : 0) |
      (s.magnetometerIdentity == 0x48 ? SENSOR_MAG_ID : 0);
  t.pitchDeg = s.imuIdentity; t.rollDeg = s.imuAddress;
  t.ghostX = scaled(s.accelerationAxesG[0], 1000); t.ghostY = scaled(s.accelerationAxesG[1], 1000);
  t.headingDeg = scaled(s.accelerationAxesG[2], 1000);
  t.ghostTimeTotal = static_cast<uint16_t>(scaled(s.gyroAxesDps[0], 100));
  t.ghostTimeProgress = static_cast<uint16_t>(scaled(s.gyroAxesDps[1], 100));
  t.lapTimeMs = static_cast<uint16_t>(scaled(s.gyroAxesDps[2], 100)) |
      (static_cast<uint32_t>(static_cast<uint16_t>(scaled(s.imuTemperatureC, 10))) << 16);
}
void SensorTestController::fillTof(RxPacket& t) const {
  const SensorSnapshot& s = sensors_;
  t.pitchDeg = static_cast<int8_t>(s.tofRangeStatus[0]); t.rollDeg = static_cast<int8_t>(s.tofRangeStatus[1]);
  t.headingDeg = s.tofRangeStatus[2]; t.ghostX = s.tofRangeStatus[3]; t.ghostY = s.tofRangeStatus[4];
  t.ghostTimeProgress = s.tofValidMask;
  for (uint8_t ray = 0; ray < 5; ++ray) {
    if (s.tofSampleAt[ray] != 0 && now_ - s.tofSampleAt[ray] <= (ray == 2 ? 180U : 350U)) t.ghostTimeTotal |= 1U << ray;
    t.lapTimeMs |= static_cast<uint32_t>(MotionTof::classify(s, ray, now_)) << (ray * 3);
  }
}
void SensorTestController::fillWheels(RxPacket& t) const {
  t.lapTimeMs = static_cast<uint32_t>(sensors_.leftEncoderTicks);
  const uint32_t right = static_cast<uint32_t>(sensors_.rightEncoderTicks);
  t.ghostTimeTotal = right & 0xFFFF; t.ghostTimeProgress = right >> 16;
  t.lapState = sensors_.encoderReadyMask;
  if (sensors_.encodersReady && sensors_.encoderSampleAt != 0 && now_ - sensors_.encoderSampleAt <= 160) t.lapState |= 4;
}
