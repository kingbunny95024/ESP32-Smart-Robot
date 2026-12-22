#include "TXMode_Settings.h"
#include "Config.h"
#include "Feedback.h"
#include "Radio.h"
#include "TxImu.h"

namespace { constexpr uint16_t kTheme = 0xBDF7, kPanel = 0x10A2; }
void TXMode_Settings::init() {
  page_ = selected_ = command_ = confirmation_ = 0; pendingOk_ = false;
  switch_ = {}; testingSwitch_ = false; TxImu::enable(false);
}
void TXMode_Settings::exit() {
  command_ = confirmation_ = 0; pendingOk_ = false; TxImu::enable(false);
}
bool TXMode_Settings::live(const RxPacket& t) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && t.linkOk && t.activeMode == MODE_SETTINGS;
}
void TXMode_Settings::updateInput(const InputState& input, const RxPacket& t, TxPacket& packet) {
  const uint32_t now = millis();
  if (page_ == 2) switch_.update(input);
  if (command_ && now - commandAt_ >= 200) command_ = 0;
  if (confirmation_ && now - confirmationAt_ > 8000) confirmation_ = 0;
  if (input.navNewPress) {
    pendingOk_ = input.nav == NAV_OK; if (pendingOk_) okAt_ = now;
    if (pendingOk_ && page_ == 0 && live(t) && settingsBusy(t.ghostState)) {
      command_ = SETTINGS_STOP; commandAt_ = now; pendingOk_ = false;
    }
    const bool calibrating = page_ == 1 && TxImu::snapshot().state == TxImu::State::Calibrating;
    if (pendingOk_ && calibrating) {
      TxImu::request(TxImu::Command::Cancel); pendingOk_ = false;
    }
    if (!testingSwitch_ && (input.nav == NAV_LEFT || input.nav == NAV_RIGHT))
      changePage(input.nav == NAV_RIGHT ? 1 : -1);
    if (input.nav == NAV_UP || input.nav == NAV_DOWN) {
      const uint8_t count = page_ == 0 ? 3 : page_ == 1 ? 4 : 1;
      selected_ = static_cast<uint8_t>((selected_ + (input.nav == NAV_DOWN ? 1 : count - 1)) % count);
      confirmation_ = 0;
    }
    if (!calibrating) feedbackPlay(HAPTIC_TICK);
  }
  bool ghost = false;
  if (pendingOk_ && now - okAt_ > 410) {
    pendingOk_ = false;
    ghost = acceptOk(t, now);
  }
  if (page_ == 0 && !live(t)) { confirmation_ = 0; if (command_ != SETTINGS_STOP) command_ = SETTINGS_NONE; }
  packet.mode = ghost ? MODE_GHOST_PATH : MODE_SETTINGS;
  packet.touchAmpx10 = SETTINGS_SIGNATURE; packet.buttons = page_ ? static_cast<uint8_t>(SETTINGS_STOP) : command_;
  packet.joyX = page_ ? 0 : input.joyX; packet.joyY = page_ ? 0 : input.joyY;
}
void TXMode_Settings::changePage(int direction) {
  page_ = static_cast<uint8_t>((page_ + direction + 3) % 3);
  selected_ = confirmation_ = command_ = 0; pendingOk_ = false; testingSwitch_ = false;
  TxImu::enable(page_ == 1);
}
bool TXMode_Settings::acceptOk(const RxPacket& t, uint32_t now) {
  if (page_) { localAction(now); return false; }
  if (!live(t)) { command_ = SETTINGS_STOP; commandAt_ = now; return false; }
  if (settingsBusy(t.ghostState) || command_) return false;
  if (selected_ == 2) return true;
  if (confirmation_ != selected_ + 1) { confirmation_ = selected_ + 1; confirmationAt_ = now; }
  else { command_ = selected_ == 0 ? SETTINGS_ENCODERS : SETTINGS_GYRO; commandAt_ = now; confirmation_ = 0; }
  return false;
}
void TXMode_Settings::localAction(uint32_t now) {
  if (page_ == 2) {
    testingSwitch_ = !testingSwitch_;
    if (testingSwitch_) switch_.clearCounts();
    return;
  }
  if (selected_ == 0 || selected_ == 3) {
    if (confirmation_ != selected_ + 1) {
      confirmation_ = selected_ + 1; confirmationAt_ = now; return;
    }
  }
  const TxImu::Command commands[] = {TxImu::Command::Calibrate, TxImu::Command::Level,
                                    TxImu::Command::Retry, TxImu::Command::Clear};
  confirmation_ = 0; feedbackStop(); TxImu::request(commands[selected_]);
}
void TXMode_Settings::updateDisplay(Display& display, const RxPacket& t) {
  auto& s = display.menuSprite;
  if (page_ == 0) drawRobot(s, t);
  else if (page_ == 1) drawTxImuSettings(s, TxImu::snapshot(), selected_, confirmation_);
  else drawSwitchSettings(s, switch_, testingSwitch_);
  display.presentContent(s);
}
void TXMode_Settings::drawRobot(TFT_eSprite& s, const RxPacket& t) {
  s.fillSprite(TFT_BLACK); s.fillRect(0, 0, 320, 27, kTheme);
  s.setTextDatum(TL_DATUM); s.setTextColor(TFT_BLACK, kTheme); s.drawString("SETTINGS", 9, 5, 2);
  s.drawRightString("ROBOT 1/3", 311, 5, 2);
  const char* status = !radioIsLinkFresh(LINK_TIMEOUT_MS) ? "OFFLINE" : !live(t) ? "WAITING FOR ROBOT" : settingsStateName(t.ghostState);
  if (confirmation_) status = confirmation_ == 1 ? "WHEELS WILL MOVE: CONFIRM?" : "ROBOT STILL: CONFIRM?";
  s.setTextColor(TFT_CYAN, TFT_BLACK); s.drawString(status, 9, 33, 2);
  const char* labels[] = {"ENCODER DIRECTION", "IMU GYRO ZERO", "GHOST PATH"};
  for (uint8_t i = 0; i < 3; ++i) {
    const int y = 56 + i * 33;
    s.fillRoundRect(8, y, 304, 28, 4, kPanel);
    s.drawRoundRect(8, y, 304, 28, 4, selected_ == i ? TFT_WHITE : TFT_DARKGREY);
    s.setTextColor(TFT_WHITE, kPanel); s.drawString(labels[i], 16, y + 6, 2);
    s.setTextColor(kTheme, kPanel);
    const bool saved = live(t) && (t.lapState & (1U << i));
    s.drawRightString(confirmation_ == i + 1 ? "OK?" : i == 2 ? ">" : saved ? "SAVED" : "CAL", 301, y + 6, 2);
  }
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  char text[48];
  if (live(t) && t.ghostY != -32768)
    snprintf(text, sizeof(text), "GYRO %.2f d/s   MPU %.1f C", t.ghostX / 100.0f, t.ghostY / 10.0f);
  else snprintf(text, sizeof(text), "GYRO --   MPU --");
  s.drawString(text, 10, 161, 1);
  snprintf(text, sizeof(text), "BIAS %.2f d/s   %u%%", t.headingDeg / 100.0f, t.ghostTimeProgress);
  s.drawString(text, 10, 174, 1);
  s.setTextColor(TFT_DARKGREY, TFT_BLACK);
  uint8_t validRanges = 0;
  if (live(t)) for (uint8_t i = 0; i < 5; ++i) if (t.distanceMm[i] > 0 && t.distanceMm[i] < 8190) ++validRanges;
  if (live(t) && t.ghostTimeTotal != 65535)
    snprintf(text, sizeof(text), "ACCEL %.3f g  ToF %u/5  IR %02X", t.ghostTimeTotal / 1000.0f, validRanges, t.irBits);
  else snprintf(text, sizeof(text), "ACCEL --  ToF %u/5", validRanges);
  s.drawString(text, 10, 194, 1);
}
