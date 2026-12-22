#pragma once
#include "Proximity.h"

// Scoped to Ghost Path and standalone avoidance; legacy modes are unchanged.
namespace MotionTof {
enum class Reading : uint8_t { Range, NoEcho, TooClose, Optical, Connection };
inline Reading classify(const SensorSnapshot& s, uint8_t ray, uint32_t now) {
  const uint8_t status = s.tofRangeStatus[ray];
  if (s.tofSampleAt[ray] == 0 || now - s.tofSampleAt[ray] > (ray == 2 ? 180U : 350U) ||
      status == 0xFF || (status >= 1 && status <= 3)) return Reading::Connection;
  // These are raw RESULT_RANGE_STATUS bits, not ST's translated API statuses.
  if (status == 8 || status == 10) return Reading::TooClose;
  if (status == 11 && Proximity::fresh(s, ray, now)) return Reading::Range;
  const bool noEcho = s.tofRawMm[ray] == 8190 || s.tofRawMm[ray] == 8191;
  if (noEcho && (status == 4 || status == 6 || status == 9 || status == 11)) return Reading::NoEcho;
  return Reading::Optical;
}
inline int clearance(const SensorSnapshot& s, uint8_t ray, uint32_t now) {
  const Reading reading = classify(s, ray, now);
  if (reading == Reading::NoEcho) return 8191;
  if (reading != Reading::Range) return 0;
  return max(0, static_cast<int>(s.distanceMm[ray]) - Proximity::bodyInsetMm[ray]);
}
inline int forwardClearance(const SensorSnapshot& s, uint32_t now) {
  int result = 8191;
  for (uint8_t ray = 1; ray <= 3; ++ray) result = min(result, clearance(s, ray, now));
  return result;
}
}
