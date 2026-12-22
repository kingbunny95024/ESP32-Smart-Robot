#include "TXMode_ObstAvoid.h"
#include "Config.h"
#include "Feedback.h"
#include "Radio.h"
#include <math.h>

namespace { constexpr uint16_t kTheme = TFT_ORANGE, kPanel = 0x10A2; }
void TXMode_ObstAvoid::init() {
  selected_ = 2; command_ = 0; pendingOk_ = dirty_ = false;
  open_ = preferences_.begin("avoid", false);
  if (open_) {
    speed_ = constrain(preferences_.getUChar("speed2", 210), 80, 255);
    gap_ = constrain(preferences_.getUChar("gap", 18), 8, 30);
  }
}
void TXMode_ObstAvoid::save() {
  if (!open_ || !dirty_) return;
  dirty_ = !(preferences_.putUChar("speed2", speed_) == 1 && preferences_.putUChar("gap", gap_) == 1);
}
void TXMode_ObstAvoid::exit() {
  save(); if (open_) preferences_.end(); open_ = false; pendingOk_ = false; command_ = 0;
}
bool TXMode_ObstAvoid::live(const RxPacket& t) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && t.linkOk && t.activeMode == MODE_OBSTACLE_AVOID;
}
void TXMode_ObstAvoid::updateInput(const InputState& input, const RxPacket& t, TxPacket& packet) {
  const uint32_t now = millis();
  if (command_ && now - commandAt_ >= 180) command_ = 0;
  if (input.navNewPress) {
    pendingOk_ = input.nav == NAV_OK;
    if (pendingOk_) okAt_ = now;
    if (pendingOk_ && live(t) && avoidRunning(t.ghostState)) {
      command_ = AVOID_CMD_STOP; commandAt_ = now; pendingOk_ = false;
    }
    else if (input.nav == NAV_LEFT || input.nav == NAV_RIGHT)
      selected_ = constrain(static_cast<int>(selected_) + (input.nav == NAV_RIGHT ? 1 : -1), 0, 2);
    else if ((input.nav == NAV_UP || input.nav == NAV_DOWN) && selected_ < 2) {
      const int direction = input.nav == NAV_UP ? 1 : -1;
      if (selected_ == 0) speed_ = constrain(static_cast<int>(speed_) + direction * 5, 80, 255);
      else gap_ = constrain(static_cast<int>(gap_) + direction, 8, 30);
      dirty_ = true; changedAt_ = now;
    }
    feedbackPlay(HAPTIC_TICK);
  }
  if (pendingOk_ && now - okAt_ > 410) {
    pendingOk_ = false;
    if (command_ == 0 && (selected_ == 2 || (live(t) && avoidRunning(t.ghostState)))) {
      command_ = live(t) && !avoidRunning(t.ghostState) && !avoidFault(t.ghostState) ? AVOID_CMD_START : AVOID_CMD_STOP;
      commandAt_ = now;
    }
  }
  if (dirty_ && now - changedAt_ > 1200) save();
  if (!live(t)) { pendingOk_ = false; command_ = AVOID_CMD_STOP; }
  packet.mode = MODE_OBSTACLE_AVOID; packet.touchAmpx10 = AVOID_SIGNATURE;
  packet.joyX = input.joyX; packet.joyY = input.joyY;
  packet.speed_GP = speed_; packet.tuneP_GP = gap_; packet.buttons = command_;
}

void TXMode_ObstAvoid::updateDisplay(Display& display, const RxPacket& t) {
  TFT_eSprite& s = display.menuSprite;
  s.fillSprite(TFT_BLACK); s.fillRect(0, 0, 320, 27, kTheme);
  s.setTextDatum(TL_DATUM); s.setTextColor(TFT_BLACK, kTheme);
  s.drawString("OBSTACLE AVOID", 10, 5, 2);
  const char* states[] = {"MANUAL RC", "SMOOTH CRUISE", "SAFETY BRAKE", "FLOW TURN", "PATH BLOCKED", "TOF CONNECTION", "TOF QUALITY: CHECK LIGHT"};
  const char* status = !radioIsLinkFresh(LINK_TIMEOUT_MS) ? "OFFLINE" :
      !live(t) ? "WAITING FOR ROBOT" : t.ghostState <= AVOID_TOF_QUALITY ? states[t.ghostState] : "WAITING FOR ROBOT";
  s.setTextColor(live(t) && avoidFault(t.ghostState) ? TFT_RED : kTheme, TFT_BLACK);
  s.drawString(status, 10, 34, 2);
  const char* labels[] = {"L90", "L45", "FRONT", "R45", "R90"};
  for (uint8_t i = 0; i < 5; ++i) {
    const uint16_t mm = t.distanceMm[i];
    const bool valid = live(t) && mm > 0 && mm < 8190;
    const int radius = valid ? constrain(static_cast<int>(mm) / 8, 12, 83) : 83;
    const float angle = (static_cast<int>(i) * 45 - 90) * DEG_TO_RAD;
    const int x = 105 + static_cast<int>(sinf(angle) * radius);
    const int y = 151 - static_cast<int>(cosf(angle) * radius);
    const uint16_t color = !valid ? TFT_DARKGREY : mm < gap_ * 10 ? TFT_RED : kTheme;
    s.drawLine(105, 151, x, y, color); s.fillCircle(x, y, 3, color);
    s.setTextDatum(TC_DATUM); s.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    s.drawString(labels[i], 29 + i * 36, 168, 1);
    char value[8]; if (valid) snprintf(value, sizeof(value), "%u", mm); else snprintf(value, sizeof(value), "--");
    s.setTextColor(color, TFT_BLACK); s.drawString(value, 29 + i * 36, 183, 1);
  }
  for (uint8_t i = 0; i < 2; ++i) {
    const int y = 62 + i * 54;
    s.fillRoundRect(208, y, 104, 45, 4, kPanel);
    s.drawRoundRect(208, y, 104, 45, 4, selected_ == i ? TFT_WHITE : TFT_DARKGREY);
    s.setTextDatum(TC_DATUM); s.setTextColor(TFT_LIGHTGREY, kPanel);
    s.drawString(i == 0 ? "MAX PWM" : "TURN cm", 260, y + 5, 1);
    s.setTextColor(kTheme, kPanel); s.drawNumber(i == 0 ? speed_ : gap_, 260, y + 20, 2);
  }
  const bool stop = !live(t) || avoidRunning(t.ghostState);
  const bool fault = live(t) && avoidFault(t.ghostState);
  const uint16_t color = stop || fault ? TFT_RED : kTheme;
  s.fillRoundRect(208, 183, 104, 23, 4, color);
  s.drawRoundRect(208, 183, 104, 23, 4, selected_ == 2 ? TFT_WHITE : color);
  s.setTextDatum(MC_DATUM); s.setTextColor(TFT_BLACK, color);
  s.drawString(stop ? "STOP" : fault ? "RESET" : "START", 260, 194, 2);
  s.setTextDatum(TL_DATUM); display.presentContent(s);
}
