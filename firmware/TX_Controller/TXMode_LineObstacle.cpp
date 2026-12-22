#include "TXMode_LineObstacle.h"
#include "Config.h"
#include "Feedback.h"
#include "Radio.h"

namespace {
constexpr uint16_t kTheme = TFT_YELLOW, kPanel = 0x10A2;
constexpr uint16_t kDoubleMs = 320, kOkMs = 410, kPulseMs = 180;
uint8_t sanitized(uint8_t value, int low, int high, int step) {
  const int bounded = constrain(static_cast<int>(value), low, high);
  return static_cast<uint8_t>(low + (bounded - low) / step * step);
}
const char* sideLabel(int side) { return side < 0 ? "LEFT" : side > 0 ? "RIGHT" : "AUTO"; }
}

void TXMode_LineObstacle::init() {
  page_ = 0;
  selected_[0] = selected_[1] = 0;
  pendingHorizontal_ = held_ = NAV_NONE;
  pendingOk_ = false;
  command_ = OBS_CMD_NONE;
  loadSettings();
}

void TXMode_LineObstacle::exit() {
  saveSettings();
  if (preferencesOpen_) preferences_.end();
  preferencesOpen_ = false;
  command_ = OBS_CMD_NONE;
  pendingOk_ = false;
  pendingHorizontal_ = held_ = NAV_NONE;
}

void TXMode_LineObstacle::updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& packet) {
  const uint32_t now = millis();
  if (command_ != OBS_CMD_NONE && now - commandAt_ >= kPulseMs) command_ = OBS_CMD_NONE;
  if (input.navNewPress) press(input.nav, now);
  if (input.nav != held_) held_ = NAV_NONE;
  if ((held_ == NAV_UP || held_ == NAV_DOWN) && now - heldAt_ >= 450 && now - repeatAt_ >= 100) {
    adjust(held_ == NAV_UP ? 1 : -1, now);
    repeatAt_ = now;
  }
  if (pendingHorizontal_ != NAV_NONE && now - horizontalAt_ > kDoubleMs) selectPending();
  if (pendingOk_ && now - okAt_ > kOkMs) { pendingOk_ = false; execute(telemetry, now); }
  if (dirty_ && now - changedAt_ >= 1200) saveSettings();
  packet.mode = MODE_LINE_OBSTACLE;
  packet.joyX = input.joyX; packet.joyY = input.joyY;
  packet.tuneP_LF = p_; packet.tuneI_LF = i_; packet.tuneD_LF = d_; packet.speed_LF = speed_;
  packet.tuneP_GP = gapCm_; packet.tuneI_GP = insetMm_; packet.speed_GP = bypassSpeed_;
  packet.touchAmpx10 = LINE_OBSTACLE_SIGNATURE;
  packet.buttons = command_;
}

void TXMode_LineObstacle::press(NavButton nav, uint32_t now) {
  if (nav != NAV_OK) pendingOk_ = false;
  if (nav == NAV_LEFT || nav == NAV_RIGHT) {
    held_ = NAV_NONE;
    if (pendingHorizontal_ == nav && now - horizontalAt_ <= kDoubleMs) {
      pendingHorizontal_ = NAV_NONE;
      page_ = static_cast<uint8_t>(constrain(static_cast<int>(page_) + (nav == NAV_RIGHT ? 1 : -1), 0, 1));
      feedbackPlay(HAPTIC_CLICK);
    } else {
      selectPending(); pendingHorizontal_ = nav; horizontalAt_ = now;
    }
  } else if (nav == NAV_UP || nav == NAV_DOWN) {
    selectPending(); held_ = nav; heldAt_ = repeatAt_ = now;
    adjust(nav == NAV_UP ? 1 : -1, now);
  } else if (nav == NAV_OK) {
    selectPending(); held_ = NAV_NONE; pendingOk_ = true; okAt_ = now;
  }
}

void TXMode_LineObstacle::selectPending() {
  if (pendingHorizontal_ == NAV_NONE) return;
  selected_[page_] = static_cast<uint8_t>(constrain(
      static_cast<int>(selected_[page_]) + (pendingHorizontal_ == NAV_RIGHT ? 1 : -1),
      0, page_ == 0 ? 4 : 3));
  pendingHorizontal_ = NAV_NONE;
  feedbackPlay(HAPTIC_TICK);
}

void TXMode_LineObstacle::adjust(int direction, uint32_t now) {
  uint8_t* value = nullptr;
  int low = 0, high = 255, step = 5;
  if (page_ == 0) {
    switch (selected_[0]) {
      case 0: value = &p_; break;
      case 1: value = &i_; break;
      case 2: value = &d_; break;
      case 3: value = &speed_; high = 225; break;
      default: return;
    }
  } else {
    switch (selected_[1]) {
      case 0: value = &gapCm_; low = 8; high = 30; step = 1; break;
      case 1: value = &bypassSpeed_; low = 40; high = 140; break;
      case 2: value = &insetMm_; high = 100; break;
      default: return;
    }
  }
  const uint8_t previous = *value;
  *value = static_cast<uint8_t>(constrain(static_cast<int>(*value) + direction * step, low, high));
  if (*value != previous) { dirty_ = true; changedAt_ = now; feedbackPlay(HAPTIC_TICK); }
}

bool TXMode_LineObstacle::currentTelemetry(const RxPacket& telemetry) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && telemetry.linkOk && telemetry.activeMode == MODE_LINE_OBSTACLE;
}

void TXMode_LineObstacle::execute(const RxPacket& telemetry, uint32_t now) {
  if (selected_[page_] != (page_ == 0 ? 4 : 3)) return;
  if (!currentTelemetry(telemetry) || command_ != OBS_CMD_NONE) return;
  command_ = obstacleRunning(telemetry.ghostState) || obstacleFault(telemetry.ghostState) ? OBS_CMD_STOP : OBS_CMD_START;
  commandAt_ = now;
  feedbackPlay(HAPTIC_CLICK);
}

void TXMode_LineObstacle::loadSettings() {
  // New keys seed the repair from the proven follower once, without erasing old tuning.
  Preferences line;
  if (line.begin("linefollow", true)) {
    p_ = line.getUChar("p", p_); i_ = line.getUChar("i", i_);
    d_ = line.getUChar("d", d_); speed_ = line.getUChar("speed", speed_); line.end();
  }
  preferencesOpen_ = preferences_.begin("lineobs", false);
  if (preferencesOpen_) {
    p_ = preferences_.getUChar("trackP", p_); i_ = preferences_.getUChar("trackI", i_);
    d_ = preferences_.getUChar("trackD", d_); speed_ = preferences_.getUChar("trackSpeed", speed_);
    gapCm_ = preferences_.getUChar("gap", gapCm_);
    insetMm_ = preferences_.getUChar("inset", insetMm_);
    bypassSpeed_ = preferences_.getUChar("bypass2", bypassSpeed_);
  }
  p_ = sanitized(p_, 0, 255, 5); i_ = sanitized(i_, 0, 255, 5); d_ = sanitized(d_, 0, 255, 5);
  speed_ = sanitized(speed_, 0, 225, 5); gapCm_ = sanitized(gapCm_, 8, 30, 1);
  insetMm_ = sanitized(insetMm_, 0, 100, 5); bypassSpeed_ = sanitized(bypassSpeed_, 40, 140, 5);
  dirty_ = true; changedAt_ = millis();
}

void TXMode_LineObstacle::saveSettings() {
  if (!preferencesOpen_ || !dirty_) return;
  const bool saved = preferences_.putUChar("trackP", p_) == 1 && preferences_.putUChar("trackI", i_) == 1 &&
      preferences_.putUChar("trackD", d_) == 1 && preferences_.putUChar("trackSpeed", speed_) == 1 &&
      preferences_.putUChar("gap", gapCm_) == 1 && preferences_.putUChar("inset", insetMm_) == 1 &&
      preferences_.putUChar("bypass2", bypassSpeed_) == 1;
  dirty_ = !saved; changedAt_ = millis();
}

const char* TXMode_LineObstacle::stateLabel(const RxPacket& telemetry) const {
  if (!radioIsLinkFresh(LINK_TIMEOUT_MS)) return "OFFLINE";
  if (!currentTelemetry(telemetry)) return "WAITING FOR ROBOT";
  switch (telemetry.ghostState) {
    case OBS_MANUAL: return "MANUAL RC";
    case OBS_FOLLOW: return "FOLLOWING LINE";
    case OBS_BRAKE: return "BEGINNING BYPASS";
    case OBS_TURN_OUT: return "TURNING OUT";
    case OBS_WALL_FOLLOW: return "FOLLOWING WALL";
    case OBS_CORNER: return "ROUNDING CORNER";
    case OBS_REJOIN: return "CENTERING ON LINE";
    case OBS_BLOCKED: return "PATH BLOCKED";
    case OBS_SENSOR_FAULT: return "SENSOR WAIT";
    case OBS_TIMEOUT: return "SEARCH TIMED OUT";
    default: return "WAITING FOR ROBOT";
  }
}

void TXMode_LineObstacle::drawHeader(TFT_eSprite& s, const RxPacket& telemetry) const {
  s.setTextDatum(TL_DATUM); s.fillRect(0, 0, 320, 27, kTheme);
  s.setTextColor(TFT_BLACK, kTheme); s.drawString("LINE + OBSTACLE", 10, 5, 2);
  for (uint8_t page = 0; page < 2; ++page)
    s.fillCircle(287 + page * 16, 13, 4, page == page_ ? TFT_WHITE : TFT_DARKGREY);
  s.setTextColor(currentTelemetry(telemetry) && obstacleFault(telemetry.ghostState) ? TFT_RED : kTheme, TFT_BLACK);
  s.drawString(stateLabel(telemetry), 10, 35, 2);
  for (uint8_t n = 0; n < 5; ++n) {
    const bool black = currentTelemetry(telemetry) && ((~telemetry.irBits) & (1U << n));
    s.fillCircle(246 + n * 14, 42, 4, black ? kTheme : TFT_BLACK);
    s.drawCircle(246 + n * 14, 42, 5, TFT_DARKGREY);
  }
}

void TXMode_LineObstacle::drawPid(TFT_eSprite& s) const {
  const char* labels[] = {"P", "I", "D"};
  const uint16_t colors[] = {TFT_RED, TFT_GREEN, TFT_BLUE};
  const uint8_t values[] = {p_, i_, d_};
  for (uint8_t n = 0; n < 3; ++n) {
    const int x = 8 + n * 104;
    s.fillRoundRect(x, 58, 96, 59, 4, kPanel);
    s.drawRoundRect(x, 58, 96, 59, 4, selected_[0] == n ? TFT_WHITE : TFT_DARKGREY);
    s.setTextDatum(TL_DATUM); s.setTextColor(colors[n], kPanel); s.drawString(labels[n], x + 9, 67, 4);
    s.setTextColor(TFT_WHITE, kPanel); s.setTextDatum(MR_DATUM); s.drawNumber(values[n], x + 86, 87, 4);
  }
  s.fillRoundRect(8, 126, 304, 35, 4, kPanel);
  s.drawRoundRect(8, 126, 304, 35, 4, selected_[0] == 3 ? TFT_WHITE : TFT_DARKGREY);
  s.setTextDatum(TL_DATUM); s.setTextColor(TFT_LIGHTGREY, kPanel); s.drawString("PWM", 16, 137, 2);
  s.drawRect(64, 136, 203, 13, TFT_DARKGREY); s.fillRect(66, 138, speed_ * 199 / 225, 9, kTheme);
  s.setTextDatum(MR_DATUM); s.setTextColor(TFT_WHITE, kPanel); s.drawNumber(speed_, 302, 143, 2);
}

void TXMode_LineObstacle::drawAvoidance(TFT_eSprite& s, const RxPacket& telemetry) const {
  const char* labels[] = {"GAP cm", "BYPASS PWM", "INSET mm"};
  const uint8_t values[] = {gapCm_, bypassSpeed_, insetMm_};
  for (uint8_t n = 0; n < 3; ++n) {
    const int x = 8 + n * 104;
    s.fillRoundRect(x, 57, 96, 49, 4, kPanel);
    s.drawRoundRect(x, 57, 96, 49, 4, selected_[1] == n ? TFT_WHITE : TFT_DARKGREY);
    s.setTextDatum(TC_DATUM); s.setTextColor(TFT_LIGHTGREY, kPanel); s.drawString(labels[n], x + 48, 61, 2);
    s.setTextColor(kTheme, kPanel); s.drawNumber(values[n], x + 48, 79, 4);
  }
  const char* names[] = {"L90", "L45", "FRONT", "R45", "R90"};
  for (uint8_t n = 0; n < 5; ++n) {
    const int x = 36 + n * 62;
    s.setTextDatum(TC_DATUM); s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(names[n], x, 112, 1);
    char text[12];
    const uint16_t mm = telemetry.distanceMm[n];
    const bool valid = currentTelemetry(telemetry) && mm > 0 && mm < 8190;
    if (valid) snprintf(text, sizeof(text), "%u", mm); else snprintf(text, sizeof(text), "--");
    s.setTextColor(valid ? TFT_WHITE : TFT_DARKGREY, TFT_BLACK); s.drawString(text, x, 125, 2);
  }
  char status[44];
  if (currentTelemetry(telemetry))
    snprintf(status, sizeof(status), "SIDE %s   GAP %u mm", sideLabel(telemetry.ghostX == 0 ? telemetry.ghostY : telemetry.ghostX), telemetry.ghostTimeTotal);
  else snprintf(status, sizeof(status), "SIDE --   GAP -- mm");
  s.setTextDatum(TC_DATUM); s.setTextColor(kTheme, TFT_BLACK); s.drawString(status, 160, 148, 2);
}

void TXMode_LineObstacle::drawAction(TFT_eSprite& s, const RxPacket& telemetry) const {
  const bool selected = selected_[page_] == (page_ == 0 ? 4 : 3);
  const bool live = currentTelemetry(telemetry);
  const bool running = live && obstacleRunning(telemetry.ghostState);
  const bool fault = live && obstacleFault(telemetry.ghostState);
  const uint16_t color = running || fault ? TFT_RED : kTheme;
  s.fillRoundRect(90, 172, 140, 31, 4, selected ? color : kPanel);
  s.drawRoundRect(90, 172, 140, 31, 4, selected ? TFT_WHITE : TFT_DARKGREY);
  s.setTextDatum(MC_DATUM); s.setTextColor(selected ? TFT_BLACK : TFT_LIGHTGREY);
  s.drawString(!live ? "WAIT" : running ? "STOP" : fault ? "RESET" : "START", 160, 187, 2);
}

void TXMode_LineObstacle::updateDisplay(Display& display, const RxPacket& telemetry) {
  TFT_eSprite& sprite = display.menuSprite;
  sprite.fillSprite(TFT_BLACK); drawHeader(sprite, telemetry);
  if (page_ == 0) drawPid(sprite); else drawAvoidance(sprite, telemetry);
  drawAction(sprite, telemetry); sprite.setTextDatum(TL_DATUM); display.presentContent(sprite);
}
