#include "Input.h"
#include "Battery.h"
#include "Config.h"
#include "NavSwitch.h"

static NavSwitch navSwitch;

static int8_t decodeLowRawIsPositive(int raw, int rawMin, int rawCenter, int rawMax) {
  if (abs(raw - rawCenter) <= JOY_RAW_DEADZONE) {
    return 0;
  }

  long decoded = 0;
  if (raw < rawCenter) {
    decoded = map(raw, rawCenter, rawMin, 0, 100);
  } else {
    decoded = map(raw, rawCenter, rawMax, 0, -100);
  }
  return static_cast<int8_t>(constrain(decoded, -100, 100));
}

static int readNavMedian() {
  int a = analogRead(PIN_NAV_ADC), b = analogRead(PIN_NAV_ADC), c = analogRead(PIN_NAV_ADC);
  if (a > b) { const int t = a; a = b; b = t; }
  if (b > c) b = c;
  return a > b ? a : b;
}

void inputBegin() {
  navSwitch = NavSwitch{};
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_JOY_X, ADC_11db);
  analogSetPinAttenuation(PIN_JOY_Y, ADC_11db);
  analogSetPinAttenuation(PIN_NAV_ADC, ADC_11db);
  batteryBegin();
}

InputState inputRead() {
  InputState state{};
  state.rawX = analogRead(PIN_JOY_X);
  state.rawY = analogRead(PIN_JOY_Y);
  state.rawNav = readNavMedian();

  state.joyX = decodeLowRawIsPositive(state.rawX, JOY_X_MIN, JOY_X_CENTER, JOY_X_MAX);
  state.joyY = decodeLowRawIsPositive(state.rawY, JOY_Y_MIN, JOY_Y_CENTER, JOY_Y_MAX);

  const uint32_t now = millis();
  state.navNewPress = navSwitch.update(state.rawNav, now);
  state.nav = navSwitch.button();

  state.txBatteryMv = readTxBatteryMv();
  state.txBatteryPct = batteryPercentFromMv(state.txBatteryMv);
  return state;
}

const char *navName(NavButton button) {
  switch (button) {
    case NAV_UP: return "UP";
    case NAV_DOWN: return "DOWN";
    case NAV_LEFT: return "LEFT";
    case NAV_RIGHT: return "RIGHT";
    case NAV_OK: return "OK";
    case NAV_NONE:
    default: return "NONE";
  }
}
