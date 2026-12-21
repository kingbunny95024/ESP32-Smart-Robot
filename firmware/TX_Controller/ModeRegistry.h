#pragma once

#include "Packet.h"

// Add a mode here only after its matching receiver state machine is installed.
namespace TxModeRegistry {

constexpr uint8_t kModes[] = {MODE_RC_CONTROL, MODE_LINE_FOLLOW, MODE_LINE_OBSTACLE, MODE_SHAPE_DRAWING, MODE_OBSTACLE_AVOID, MODE_GHOST_PATH, MODE_HORIZON, MODE_MOTION_CONTROL, MODE_SENSOR_TEST, MODE_SETTINGS};
constexpr uint8_t kModeCount = sizeof(kModes) / sizeof(kModes[0]);

inline uint8_t modeAt(uint8_t index) {
  return kModes[index % kModeCount];
}

inline uint8_t nextIndex(uint8_t currentIndex, int8_t direction) {
  const int16_t next = static_cast<int16_t>(currentIndex) + direction;
  if (next < 0) {
    return kModeCount - 1;
  }
  return static_cast<uint8_t>(next) % kModeCount;
}

inline bool contains(uint8_t mode) {
  for (uint8_t index = 0; index < kModeCount; ++index) {
    if (kModes[index] == mode) {
      return true;
    }
  }
  return false;
}

}  // namespace TxModeRegistry
