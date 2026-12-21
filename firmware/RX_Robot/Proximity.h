#pragma once

#include "Sensors.h"

namespace Proximity {
constexpr uint8_t forwardMask = 0x0E;
// Side faces are approximately 40 mm inside the shell. Diagonal reserve is
// provisional; these are body-clearance allowances, not optical calibration.
constexpr uint16_t bodyInsetMm[5] = {40, 40, 0, 40, 40};
constexpr bool clearanceFromBody = true;
constexpr uint16_t minimumSensorStopMm = 35;

inline bool fresh(const SensorSnapshot& s, uint8_t ray, uint32_t now) {
  return (s.tofValidMask & (1U << ray)) && s.distanceMm[ray] > 0 &&
      s.distanceMm[ray] < 8190 && now - s.tofSampleAt[ray] <= (ray == 2 ? 180U : 350U);
}
inline bool forwardFresh(const SensorSnapshot& s, uint32_t now) {
  for (uint8_t ray = 1; ray <= 3; ++ray) if (!fresh(s, ray, now)) return false;
  return true;
}
inline uint16_t stopDistance(uint8_t ray, uint16_t gapMm) {
  return max(minimumSensorStopMm,
      static_cast<uint16_t>(gapMm + (clearanceFromBody ? bodyInsetMm[ray] : 0)));
}
inline bool near(const SensorSnapshot& s, uint8_t mask, uint16_t gapMm, uint32_t now) {
  for (uint8_t ray = 0; ray < 5; ++ray) {
    if ((mask & (1U << ray)) && fresh(s, ray, now) &&
        s.distanceMm[ray] <= stopDistance(ray, gapMm)) return true;
  }
  return false;
}
inline int forwardClearance(const SensorSnapshot& s) {
  int clearance = 8191;
  for (uint8_t ray = 1; ray <= 3; ++ray)
    clearance = min(clearance, static_cast<int>(s.distanceMm[ray]) -
        (clearanceFromBody ? bodyInsetMm[ray] : 0));
  return max(clearance, 0);
}
}  // namespace Proximity
