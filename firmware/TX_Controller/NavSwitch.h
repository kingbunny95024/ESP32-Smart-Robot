#pragma once
#include "Config.h"
#include "Packet.h"

class NavSwitch {
 public:
  static constexpr int idleMin = 3900;
  // Leave guard bands between LEFT, OK and the unpressed pull-up voltage.
  static constexpr int okMin = (NAV_LEFT_MAX + NAV_OK_MIN) / 2 + NAV_RANGE_PAD;
  static constexpr int okMax = (NAV_OK_MAX + idleMin) / 2 - NAV_RANGE_PAD;

  static NavButton decode(int raw) {
    if (raw > idleMin) return NAV_NONE;
    if (within(raw, NAV_DOWN_MIN, NAV_DOWN_MAX)) return NAV_DOWN;
    if (within(raw, NAV_RIGHT_MIN, NAV_RIGHT_MAX)) return NAV_RIGHT;
    if (within(raw, NAV_UP_MIN, NAV_UP_MAX)) return NAV_UP;
    if (within(raw, NAV_LEFT_MIN, NAV_LEFT_MAX)) return NAV_LEFT;
    if (raw >= okMin && raw <= okMax) return NAV_OK;
    return NAV_NONE;
  }

  bool update(int raw, uint32_t now) {
    const NavButton decoded = decode(raw);
    if (decoded != candidate_) { candidate_ = decoded; changedAt_ = now; }
    if (now - changedAt_ >= NAV_DEBOUNCE_MS) stable_ = candidate_;

    // An out-of-band ADC sample is not a physical release. Require stable idle
    // before re-arming so noise cannot generate a second OK / emergency exit.
    if (raw > idleMin) {
      if (!releasing_) { releasing_ = true; releasedAt_ = now; }
      if (now - releasedAt_ >= NAV_DEBOUNCE_MS) armed_ = true;
    } else releasing_ = false;
    if (!armed_ || stable_ == NAV_NONE || stable_ != decoded) return false;
    armed_ = false;
    return true;
  }
  NavButton button() const { return stable_; }

 private:
  static bool within(int raw, int low, int high) {
    return raw >= low - NAV_RANGE_PAD && raw <= high + NAV_RANGE_PAD;
  }
  NavButton candidate_ = NAV_NONE, stable_ = NAV_NONE;
  uint32_t changedAt_ = 0, releasedAt_ = 0;
  bool releasing_ = false, armed_ = false;
};
