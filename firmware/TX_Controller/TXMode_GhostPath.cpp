#include "TXMode_GhostPath.h"
#include "Config.h"
#include "Feedback.h"
#include "Radio.h"
#include <math.h>

namespace { constexpr uint16_t kTheme = TFT_MAGENTA, kPanel = 0x10A2; }
void TXMode_GhostPath::init() {
  page_ = selected_ = command_ = confirm_ = 0; count_ = 0; previousState_ = 255;
  pendingOk_ = dirty_ = false;
  goSettings_ = false; lastSide_ = 0; sideAt_ = 0;
  open_ = preferences_.begin("ghost", false);
  if (open_) speed_ = constrain(preferences_.getUChar("speed", 100), 60, 180);
}
void TXMode_GhostPath::save() {
  if (open_ && dirty_) dirty_ = preferences_.putUChar("speed", speed_) != 1;
}
void TXMode_GhostPath::exit() {
  save(); if (open_) preferences_.end(); open_ = false; pendingOk_ = false; command_ = 0;
}
bool TXMode_GhostPath::live(const RxPacket& t) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && t.linkOk && t.activeMode == MODE_GHOST_PATH;
}
void TXMode_GhostPath::send(uint8_t command, uint32_t now) {
  command_ = command; commandAt_ = now; confirm_ = 0; feedbackPlay(HAPTIC_CLICK);
}
void TXMode_GhostPath::activate(const RxPacket& t, uint32_t now) {
  if (!live(t)) { send(GHOST_STOP, now); return; }
  if (ghostMoving(t.ghostState)) { send(GHOST_STOP, now); return; }
  if ((page_ != 0 && selected_ == 1) || (page_ == 0 && selected_ == 0 && t.ghostState == GHOST_CAL_FIRST)) {
    goSettings_ = true; return;
  }
  if (t.ghostState == GHOST_STORAGE) return;
  uint8_t action = GHOST_NONE;
  if (page_ == 0) {
    const uint8_t commands[] = {GHOST_RECORD, GHOST_PLAY, GHOST_HOME, GHOST_STOP};
    action = commands[selected_];
  } else if (page_ == 1) {
    const uint8_t commands[] = {GHOST_NONE, GHOST_NONE, GHOST_LOAD, GHOST_SAVE};
    action = commands[selected_];
  } else {
    if (selected_ == 2) { page_ = selected_ = 0; return; }
    action = selected_ == 0 ? GHOST_IMU_ZERO : GHOST_STOP;
  }
  if (action == GHOST_NONE) return;
  if (action == GHOST_PLAY || action == GHOST_RECORD || action == GHOST_LOAD) {
    if (confirm_ != action) { confirm_ = action; confirmAt_ = now; return; }
  }
  send(action, now);
}
void TXMode_GhostPath::trail(const RxPacket& t, uint32_t now) {
  if (!live(t) || (t.lapState & GHOST_IMU_PAGE)) return;
  if ((t.ghostState == GHOST_RECORDING || t.ghostState == GHOST_REPLAY) &&
      previousState_ != t.ghostState && previousState_ != GHOST_TOF_WAIT) {
    count_ = 1; x_[0] = y_[0] = 0; sampleAt_ = 0;
  }
  previousState_ = t.ghostState;
  if (!ghostMoving(t.ghostState) || t.ghostState == GHOST_CALIBRATING || now - sampleAt_ < 80) return;
  sampleAt_ = now;
  if (count_ && abs(static_cast<int>(t.ghostX) - x_[count_ - 1]) + abs(static_cast<int>(t.ghostY) - y_[count_ - 1]) < 4) return;
  if (count_ == 512) {
    for (uint16_t i = 1; i < 256; ++i) { x_[i] = x_[i * 2]; y_[i] = y_[i * 2]; }
    count_ = 256;
  }
  x_[count_] = t.ghostX; y_[count_++] = t.ghostY;
}
void TXMode_GhostPath::updateInput(const InputState& input, const RxPacket& t, TxPacket& packet) {
  const uint32_t now = millis();
  if (command_ && now - commandAt_ >= 200) command_ = 0;
  if (confirm_ && now - confirmAt_ > 8000) confirm_ = 0;
  if (input.navNewPress) {
    pendingOk_ = input.nav == NAV_OK; if (pendingOk_) okAt_ = now;
    if (pendingOk_ && live(t) && ghostMoving(t.ghostState)) { send(GHOST_STOP, now); pendingOk_ = false; }
    if (input.nav == NAV_LEFT || input.nav == NAV_RIGHT) {
      if (lastSide_ == input.nav && now - sideAt_ < 350) {
        page_ = static_cast<uint8_t>((page_ + (input.nav == NAV_RIGHT ? 1 : 2)) % 3);
        selected_ = page_ == 1 ? 1 : 0; lastSide_ = 0;
      } else {
        selected_ = static_cast<uint8_t>((selected_ + (input.nav == NAV_RIGHT ? 1 : 3)) % 4);
        lastSide_ = input.nav; sideAt_ = now;
      }
      confirm_ = 0;
    } else if (input.nav == NAV_UP || input.nav == NAV_DOWN) {
      if (page_ == 1 && selected_ == 0) {
        speed_ = constrain(static_cast<int>(speed_) + (input.nav == NAV_UP ? 10 : -10), 60, 180);
        dirty_ = true; changedAt_ = now;
      } else { page_ = static_cast<uint8_t>((page_ + (input.nav == NAV_UP ? 1 : 2)) % 3); selected_ = page_ == 1 ? 1 : 0; }
      confirm_ = 0;
    }
    feedbackPlay(HAPTIC_TICK);
  }
  if (pendingOk_ && now - okAt_ > 410) { pendingOk_ = false; if (!command_) activate(t, now); }
  if (!live(t)) { confirm_ = 0; if (command_ != GHOST_STOP) command_ = GHOST_NONE; }
  if (dirty_ && now - changedAt_ > 1200) save();
  trail(t, now);
  packet.mode = goSettings_ ? MODE_SETTINGS : MODE_GHOST_PATH; packet.touchAmpx10 = GHOST_SIGNATURE;
  packet.buttons = command_; packet.speed_GP = speed_;
  packet.tuneD_GP = page_;
  packet.joyX = input.joyX; packet.joyY = input.joyY;
}
void TXMode_GhostPath::updateDisplay(Display& display, const RxPacket& t) {
  TFT_eSprite& s = display.menuSprite;
  s.fillSprite(TFT_BLACK); s.setTextDatum(TL_DATUM);
  s.fillRect(0, 0, 320, 27, kTheme); s.setTextColor(TFT_BLACK, kTheme);
  s.drawString("GHOST PATH", 9, 5, 2);
  s.drawRightString(page_ == 2 ? "IMU  3/3" : page_ == 1 ? "SETUP  2/3" : "ROUTE  1/3", 311, 5, 2);
  s.setTextColor(live(t) ? kTheme : TFT_RED, TFT_BLACK);
  const char* state = !radioIsLinkFresh(LINK_TIMEOUT_MS) ? "OFFLINE" : !live(t) ? "WAITING FOR ROBOT" : ghostStateName(t.ghostState);
  if (live(t) && t.ghostState == GHOST_CAL_FIRST) state = "CAL FIRST: OPEN SETTINGS";
  if (page_ == 2 && live(t)) state = t.lapState & GHOST_IMU_PAGE ? ghostImuStatusName(t.lapState & 0x3F) : "WAITING FOR IMU DATA";
  if (confirm_) state = confirm_ == GHOST_PLAY ? "AT START, FACING FORWARD?" :
      confirm_ == GHOST_RECORD ? "REPLACE CURRENT ROUTE?" : "RELOAD SAVED ROUTE?";
  s.drawString(state, 9, 33, 2);
  if (page_ == 0) {
    float minX = -50, maxX = 50, minY = -50, maxY = 50;
    for (uint16_t i = 0; i < count_; ++i) {
      minX = fminf(minX, x_[i]); maxX = fmaxf(maxX, x_[i]); minY = fminf(minY, y_[i]); maxY = fmaxf(maxY, y_[i]);
    }
    const bool mapFrame = live(t) && !(t.lapState & GHOST_IMU_PAGE);
    if (mapFrame) {
      minX = fminf(minX, t.ghostX); maxX = fmaxf(maxX, t.ghostX);
      minY = fminf(minY, t.ghostY); maxY = fmaxf(maxY, t.ghostY);
    }
    const float scale = fmaxf((maxX - minX) / 274, (maxY - minY) / 91);
    const auto px = [&](float x) { return 160 + static_cast<int>((x - (minX + maxX) * 0.5f) / scale); };
    const auto py = [&](float y) { return 103 - static_cast<int>((y - (minY + maxY) * 0.5f) / scale); };
    s.drawRect(8, 54, 304, 101, TFT_DARKGREY);
    for (uint16_t i = 1; i < count_; ++i) s.drawLine(px(x_[i - 1]), py(y_[i - 1]), px(x_[i]), py(y_[i]), kTheme);
    s.drawCircle(px(0), py(0), 3, TFT_GREEN);
    if (mapFrame) {
      const int x = px(t.ghostX), y = py(t.ghostY);
      const float angle = t.headingDeg * DEG_TO_RAD;
      s.fillCircle(x, y, 3, TFT_CYAN);
      s.drawLine(x, y, x + static_cast<int>(cosf(angle) * 7), y - static_cast<int>(sinf(angle) * 7), TFT_WHITE);
    }
    char info[48];
    snprintf(info, sizeof(info), "%u/%u pts   %us   %s", t.ghostTimeProgress, t.ghostTimeTotal,
        static_cast<unsigned>(t.lapTimeMs / 1000), (t.flags & GHOST_SAVED) ? "SD SAVED" : "RAM");
    s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(info, 10, 158, 1);
    s.setTextColor(TFT_ORANGE, TFT_BLACK); s.drawString("REVERSE: NO REAR SENSORS", 10, 170, 1);
  } else if (page_ == 1) {
    s.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    s.drawString("REPLAY SPEED", 10, 59, 2);
    char value[24]; snprintf(value, sizeof(value), "%u mm/s", speed_);
    s.setTextColor(kTheme, TFT_BLACK); s.drawRightString(value, 308, 59, 2);
    s.drawRect(10, 85, 298, 14, selected_ == 0 ? TFT_WHITE : TFT_DARKGREY);
    s.fillRect(12, 87, map(speed_, 60, 180, 0, 294), 10, kTheme);
    s.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    s.drawString("ENCODERS", 10, 112, 2); s.drawRightString(live(t) && (t.flags & GHOST_CALIBRATED) ? "CALIBRATED" : "CAL REQUIRED", 308, 112, 2);
    s.drawString("ROUTE", 10, 139, 2); s.drawRightString(live(t) && (t.flags & GHOST_SAVED) ? "SD SAVED" : "NOT SAVED", 308, 139, 2);
    s.setTextColor(TFT_DARKGREY, TFT_BLACK); s.drawString("CALIBRATION IN SETTINGS", 10, 165, 1);
  } else {
    const char* labels[] = {"ENCODER", "GYRO", "FILTERED"};
    const int16_t values[] = {t.ghostX, t.ghostY, t.headingDeg};
    for (uint8_t i = 0; i < 3; ++i) {
      const int y = 62 + i * 29;
      s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(labels[i], 10, y, 2);
      char value[20];
      if (live(t) && (t.lapState & GHOST_IMU_PAGE)) snprintf(value, sizeof(value), "%.2f deg", values[i] / 100.0f);
      else snprintf(value, sizeof(value), "--");
      s.setTextColor(i == 2 ? TFT_CYAN : kTheme, TFT_BLACK); s.drawRightString(value, 309, y, 2);
    }
    s.setTextColor(TFT_DARKGREY, TFT_BLACK);
    s.drawString((t.lapState & GHOST_IMU_ASSIST) && live(t) ? "STEERING: ENCODERS + GYRO" : "STEERING: ENCODER / STANDBY", 10, 160, 1);
  }
  const char* routeLabels[] = {"RECORD", "REPLAY", "HOME", "STOP"};
  const char* setupLabels[] = {"SPEED", "SETTINGS", "LOAD", "SAVE"};
  const char* imuLabels[] = {"ZERO", "SETTINGS", "ROUTE", "STOP"};
  for (uint8_t i = 0; i < 4; ++i) {
    const int x = 8 + i * 77;
    const uint16_t color = selected_ == i ? kTheme : kPanel;
    s.fillRoundRect(x, 181, 73, 25, 4, color);
    s.drawRoundRect(x, 181, 73, 25, 4, selected_ == i ? TFT_WHITE : TFT_DARKGREY);
    s.setTextDatum(MC_DATUM); s.setTextColor(selected_ == i ? TFT_BLACK : TFT_LIGHTGREY, color);
    const char* label = page_ == 2 ? imuLabels[i] : page_ == 1 ? setupLabels[i] :
        (i == 0 && live(t) && t.ghostState == GHOST_CAL_FIRST) ? "SETTINGS" : routeLabels[i];
    s.drawString(confirm_ && selected_ == i ? "CONFIRM" : label, x + 36, 193, 2);
  }
  s.setTextDatum(TL_DATUM); display.presentContent(s);
}
