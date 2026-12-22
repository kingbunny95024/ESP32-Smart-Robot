#pragma once
#include <Arduino.h>
#include <math.h>
#include <stddef.h>

struct TxImuCalibrationData {
  uint32_t version = 0x54494D01, flags = 0;
  float bias[3]{}, level[2]{}, temperature = 0;
  uint32_t checksum = 0;
};
inline uint32_t txImuChecksum(const TxImuCalibrationData& data) {
  const auto* bytes = reinterpret_cast<const uint8_t*>(&data);
  uint32_t hash = 2166136261U;
  for (size_t i=0;i<offsetof(TxImuCalibrationData,checksum);++i) hash=(hash^bytes[i])*16777619U;
  return hash;
}
inline bool txImuCalibrationValid(const TxImuCalibrationData& d) {
  if (d.version!=0x54494D01 || d.flags>3 || d.checksum!=txImuChecksum(d)) return false;
  for (float v:d.bias) if (!isfinite(v) || fabsf(v)>20) return false;
  for (float v:d.level) if (!isfinite(v) || fabsf(v)>180) return false;
  return isfinite(d.temperature) && d.temperature>=-40 && d.temperature<=100;
}

class TxImuCalibrator {
 public:
  enum Result { Busy, Done, Motion, AccelRange, TooFewSamples };
  void start(uint32_t now) { *this=TxImuCalibrator{}; started_=now; }
  Result add(uint32_t now, const float* accel, const float* gyro) {
    if (now-started_<700) return Busy; // Let the confirmation haptic settle.
    float norm=0;
    for (int i=0;i<3;++i) {
      if (!isfinite(accel[i]) || !isfinite(gyro[i])) return Motion;
      norm+=accel[i]*accel[i];
      if (fabsf(gyro[i])>20) return Motion;
    }
    if (norm<0.85f*0.85f || norm>1.15f*1.15f) return AccelRange;
    if (count_<600) {
      ++count_;
      for (int i=0;i<6;++i) {
        const float value=i<3 ? gyro[i] : accel[i-3];
        const float delta=value-mean_[i]; mean_[i]+=delta/count_;
        variance_[i]+=delta*(value-mean_[i]);
      }
    }
    if (now-started_<4700) return Busy;
    if (count_<300) return TooFewSamples;
    float accelVariance=0;
    for (int i=0;i<3;++i) {
      if (variance_[i]/(count_-1)>0.45f*0.45f) return Motion;
      accelVariance+=variance_[i+3]/(count_-1);
    }
    return accelVariance>0.0016f ? Motion : Done;
  }
  uint8_t progress(uint32_t now) const {
    const uint32_t elapsed=now-started_;
    return elapsed>=4700 ? 100 : static_cast<uint8_t>(elapsed*100U/4700U);
  }
  float bias(uint8_t axis) const { return axis<3 ? mean_[axis] : 0; }
 private:
  uint32_t started_=0;
  uint16_t count_=0;
  float mean_[6]{},variance_[6]{};
};
