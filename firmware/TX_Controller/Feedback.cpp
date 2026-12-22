#include "Feedback.h"
#include "Config.h"

static HapticPattern currentPattern = HAPTIC_NONE;
static uint32_t patternStartMs = 0;
static uint32_t beepEndsAtMs = 0;

void feedbackBegin() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  ledcAttach(PIN_VIBRATION, 5000, 8);
  feedbackPlay(HAPTIC_STARTUP);
}

void feedbackPlay(HapticPattern pattern) {
  currentPattern = pattern;
  patternStartMs = millis();
}

void feedbackStop() {
  currentPattern = HAPTIC_NONE;
  ledcWrite(PIN_VIBRATION, 0);
}

void feedbackBeep(uint16_t durationMs) {
  if (durationMs == 0) {
    return;
  }

  digitalWrite(PIN_BUZZER, HIGH);
  beepEndsAtMs = millis() + durationMs;
}

void feedbackUpdate() {
  const uint32_t now = millis();
  if (beepEndsAtMs != 0 && static_cast<int32_t>(now - beepEndsAtMs) >= 0) {
    digitalWrite(PIN_BUZZER, LOW);
    beepEndsAtMs = 0;
  }

  if (currentPattern == HAPTIC_NONE) {
    ledcWrite(PIN_VIBRATION, 0);
    return;
  }

  uint32_t elapsed = now - patternStartMs;

  switch (currentPattern) {
    case HAPTIC_NONE:
      break;

    case HAPTIC_TICK:
      if (elapsed < 30) ledcWrite(PIN_VIBRATION, 150); // Soft tick
      else currentPattern = HAPTIC_NONE;
      break;

    case HAPTIC_CLICK:
      if (elapsed < 60) ledcWrite(PIN_VIBRATION, 255); // Hard click
      else currentPattern = HAPTIC_NONE;
      break;

    case HAPTIC_WARN_ORANGE:
      // SINGLE-TIME SOFT BLINK: 50% power with smooth fade out (Non-continuous)
      if (elapsed < 180) {
        int fadePwm = map(elapsed, 0, 180, 125, 0);
        ledcWrite(PIN_VIBRATION, constrain(fadePwm, 0, 125));
      } else {
        ledcWrite(PIN_VIBRATION, 0);
        currentPattern = HAPTIC_NONE; // Immediately turns off until re-triggered
      }
      break;

    case HAPTIC_DANGER_RED:
      // CONTINUOUS ZIGZAG ALERT: 100% Max Power Rapid Pulse (40ms ON @ 255, 40ms OFF)
      if ((elapsed % 80) < 40) ledcWrite(PIN_VIBRATION, 255);
      else ledcWrite(PIN_VIBRATION, 0);
      break;

    case HAPTIC_STARTUP:
    case HAPTIC_ZOOM_IN:
    case HAPTIC_ZOOM_OUT:
      if (elapsed < 350) {
        if ((elapsed % 30) < 15) ledcWrite(PIN_VIBRATION, 200);
        else ledcWrite(PIN_VIBRATION, 0);
      } else currentPattern = HAPTIC_NONE;
      break;
  }
}
