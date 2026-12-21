#pragma once

#include "Config.h"

inline bool tofRangeValid(uint16_t rawMm) {
  return rawMm > 0 && rawMm < 8190;
}

inline uint16_t tofCorrectedRange(uint8_t channel, uint16_t rawMm) {
  if (channel >= TOF_SENSOR_COUNT || !tofRangeValid(rawMm)) return rawMm;
  const uint16_t* points = TOF_CALIBRATION_RAW_MM[channel];
  int corrected;
  if (rawMm <= points[0]) {
    corrected = static_cast<int>(rawMm) - points[0] + 100;
  } else if (rawMm >= points[2]) {
    // Outside the measured region retain only the nearest endpoint's offset;
    // extrapolating a steep fitted slope would amplify unmeasured range errors.
    corrected = static_cast<int>(rawMm) - points[2] + 300;
  } else {
    const uint8_t segment = rawMm < points[1] ? 0 : 1;
    const int span = points[segment + 1] - points[segment];
    if (span <= 0) return TOF_INVALID_DISTANCE_MM;
    corrected = (segment + 1) * 100 +
                ((rawMm - points[segment]) * 100 + span / 2) / span;
  }
  // A close obstacle must remain a valid, very short distance, not wrap or
  // become the zero/invalid sentinel used by the display.
  return static_cast<uint16_t>(constrain(corrected, 1, 8189));
}
