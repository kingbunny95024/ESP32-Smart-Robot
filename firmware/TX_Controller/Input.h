#pragma once

#include <Arduino.h>
#include "Packet.h"

struct InputState {
  int rawX;
  int rawY;
  int rawNav;
  int8_t joyX;
  int8_t joyY;
  NavButton nav;
  bool navNewPress;
  uint16_t txBatteryMv;
  uint8_t txBatteryPct;
};

void inputBegin();
InputState inputRead();
const char *navName(NavButton button);
