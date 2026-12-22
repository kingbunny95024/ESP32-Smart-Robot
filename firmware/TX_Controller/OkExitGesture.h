#pragma once
#include "Input.h"

class OkExitGesture {
 public:
  void reset() { pending_ = false; }
  bool update(const InputState& input, bool inMenu, uint32_t now) {
    if (inMenu) { reset(); return false; }
    if (!input.navNewPress || input.nav != NAV_OK) return false;
    if (pending_ && now - pressedAt_ < 400U) { reset(); return true; }
    pending_ = true; pressedAt_ = now;
    return false;
  }
 private:
  uint32_t pressedAt_ = 0;
  bool pending_ = false;
};
