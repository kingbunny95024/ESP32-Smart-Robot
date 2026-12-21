#pragma once
#include <Arduino.h>

enum HapticPattern {
  HAPTIC_NONE = 0,
  HAPTIC_TICK,
  HAPTIC_CLICK,
  HAPTIC_ZOOM_IN,
  HAPTIC_ZOOM_OUT,
  HAPTIC_WARN_ORANGE,  // Soft pulsing
  HAPTIC_DANGER_RED,   // Max power continuous
  HAPTIC_STARTUP
};

void feedbackBegin();
void feedbackUpdate();
void feedbackPlay(HapticPattern pattern);
void feedbackStop();
void feedbackBeep(uint16_t durationMs);
