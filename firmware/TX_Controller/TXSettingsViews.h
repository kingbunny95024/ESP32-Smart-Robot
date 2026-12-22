#pragma once
#include "Input.h"
#include "TxImu.h"
#include <TFT_eSPI.h>

struct SwitchDiagnostics {
  int raw=0, low=4095, high=0;
  NavButton held=NAV_NONE, last=NAV_NONE;
  uint32_t presses[5]{};
  bool released=true;
  void update(const InputState& input);
  void clearCounts();
};
void drawTxImuSettings(TFT_eSprite& sprite, const TxImu::Snapshot& imu,
                       uint8_t selected, uint8_t confirmation);
void drawSwitchSettings(TFT_eSprite& sprite, const SwitchDiagnostics& input, bool testing);
