#include "TXMode_LineFollow.h"

#include <Arduino.h>
#include <math.h>

namespace {

constexpr uint16_t kTheme = TFT_GREEN;
constexpr uint16_t kPanel = 0x10A2;

uint8_t pageMaximumSelection(uint8_t page) {
  return page == 0 ? 4 : 1;
}

int16_t clampScreenCoordinate(float value) {
  return static_cast<int16_t>(constrain(static_cast<int>(lroundf(value)),
                                        -32767, 32767));
}

}  // namespace

void TXMode_LineFollow::init() {
  activePage_ = 0;
  selectedControl_[0] = 0;
  selectedControl_[1] = 0;
  selectedControl_[2] = 0;
  pendingHorizontal_ = NAV_NONE;
  pendingHorizontalAt_ = 0;
  pendingOk_ = false;
  pendingOkAt_ = 0;
  heldAdjustment_ = NAV_NONE;
  activeCommand_ = LINE_CMD_NONE;
  commandStartedAt_ = 0;
  openPreferences();
}

void TXMode_LineFollow::updateInput(const InputState& input,
                                    const RxPacket& telemetry,
                                    TxPacket& txPacket) {
  const uint32_t now = millis();
  if (activeCommand_ != LINE_CMD_NONE &&
      now - commandStartedAt_ >= kCommandPulseMs) {
    activeCommand_ = LINE_CMD_NONE;
  }

  if (input.navNewPress) {
    handleNewPress(input.nav, telemetry, now);
  }
  updateHeldAdjustment(input.nav, now);

  if (pendingHorizontal_ != NAV_NONE &&
      now - pendingHorizontalAt_ > kDoubleClickMs) {
    applyPendingHorizontal();
  }
  if (pendingOk_ && now - pendingOkAt_ > kOkCommitMs) {
    pendingOk_ = false;
    executeSelected(telemetry, now);
  }
  if (settingsDirty_ && now - settingsChangedAt_ >= kSettingsSaveDelayMs) {
    saveSettings();
  }

  capturePathPoint(telemetry, now);

  txPacket.mode = MODE_LINE_FOLLOW;
  txPacket.joyX = input.joyX;
  txPacket.joyY = input.joyY;
  txPacket.tuneP_LF = setP_;
  txPacket.tuneI_LF = setI_;
  txPacket.tuneD_LF = setD_;
  txPacket.speed_LF = setSpeed_;
  txPacket.buttons = static_cast<uint8_t>(activeCommand_);
}

void TXMode_LineFollow::updateDisplay(Display& display,
                                      const RxPacket& telemetry) {
  if (activePage_ == 0) {
    drawPidPage(display, telemetry);
  } else if (activePage_ == 1) {
    drawLapPage(display, telemetry);
  } else {
    drawMapPage(display, telemetry);
  }
}

void TXMode_LineFollow::exit() {
  saveSettings();
  if (preferencesOpen_) {
    preferences_.end();
    preferencesOpen_ = false;
  }
  pendingHorizontal_ = NAV_NONE;
  pendingOk_ = false;
  heldAdjustment_ = NAV_NONE;
  activeCommand_ = LINE_CMD_NONE;
}

void TXMode_LineFollow::handleNewPress(NavButton nav,
                                       const RxPacket& telemetry,
                                       uint32_t nowMs) {
  if (nav != NAV_OK) {
    pendingOk_ = false;
  }
  if (nav == NAV_LEFT || nav == NAV_RIGHT) {
    handleHorizontalPress(nav, nowMs);
    return;
  }

  if (nav == NAV_UP || nav == NAV_DOWN) {
    if (pendingHorizontal_ != NAV_NONE) {
      applyPendingHorizontal();
    }
    heldAdjustment_ = nav;
    heldAdjustmentStartedAt_ = nowMs;
    lastAdjustmentRepeatAt_ = nowMs;
    adjustSelected(nav == NAV_UP ? 1 : -1);
    return;
  }

  if (nav == NAV_OK) {
    if (pendingHorizontal_ != NAV_NONE) {
      applyPendingHorizontal();
    }
    pendingOk_ = true;
    pendingOkAt_ = nowMs;
    heldAdjustment_ = NAV_NONE;
  }

  (void)telemetry;
}

void TXMode_LineFollow::handleHorizontalPress(NavButton nav, uint32_t nowMs) {
  heldAdjustment_ = NAV_NONE;
  if (pendingHorizontal_ == nav &&
      nowMs - pendingHorizontalAt_ <= kDoubleClickMs) {
    pendingHorizontal_ = NAV_NONE;
    changePage(nav == NAV_RIGHT ? 1 : -1);
    return;
  }

  if (pendingHorizontal_ != NAV_NONE) {
    applyPendingHorizontal();
  }
  pendingHorizontal_ = nav;
  pendingHorizontalAt_ = nowMs;
}

void TXMode_LineFollow::applyPendingHorizontal() {
  if (pendingHorizontal_ == NAV_NONE) {
    return;
  }

  uint8_t& selected = selectedControl_[activePage_];
  const uint8_t maximum = pageMaximumSelection(activePage_);
  const uint8_t previous = selected;
  if (pendingHorizontal_ == NAV_LEFT && selected > 0) {
    --selected;
  } else if (pendingHorizontal_ == NAV_RIGHT && selected < maximum) {
    ++selected;
  }
  if (selected != previous) {
    feedbackPlay(HAPTIC_TICK);
  }
  pendingHorizontal_ = NAV_NONE;
}

void TXMode_LineFollow::changePage(int8_t direction) {
  const int nextPage = constrain(static_cast<int>(activePage_) + direction, 0, 2);
  if (nextPage == activePage_) {
    feedbackPlay(HAPTIC_TICK);
    return;
  }
  activePage_ = static_cast<uint8_t>(nextPage);
  pendingOk_ = false;
  feedbackPlay(HAPTIC_CLICK);
}

void TXMode_LineFollow::updateHeldAdjustment(NavButton nav, uint32_t nowMs) {
  if (nav != heldAdjustment_ || (nav != NAV_UP && nav != NAV_DOWN)) {
    heldAdjustment_ = NAV_NONE;
    return;
  }
  if (nowMs - heldAdjustmentStartedAt_ < 450 ||
      nowMs - lastAdjustmentRepeatAt_ < 100) {
    return;
  }

  adjustSelected(nav == NAV_UP ? 1 : -1);
  lastAdjustmentRepeatAt_ = nowMs;
}

void TXMode_LineFollow::adjustSelected(int8_t direction) {
  if (activePage_ != 0 || selectedControl_[0] > 3) {
    return;
  }

  uint8_t* value = nullptr;
  uint8_t maximum = 255;
  switch (selectedControl_[0]) {
    case 0: value = &setP_; break;
    case 1: value = &setI_; break;
    case 2: value = &setD_; break;
    case 3:
      value = &setSpeed_;
      maximum = 225;
      break;
    default: return;
  }

  const uint8_t previous = *value;
  if (direction > 0) {
    *value = static_cast<uint8_t>(
        constrain(static_cast<int>(*value) + 5, 0, static_cast<int>(maximum)));
  } else {
    *value = static_cast<uint8_t>(
        constrain(static_cast<int>(*value) - 5, 0, static_cast<int>(maximum)));
  }
  if (*value != previous) {
    feedbackPlay(HAPTIC_TICK);
    markSettingsChanged(millis());
  }
}

void TXMode_LineFollow::executeSelected(const RxPacket& telemetry,
                                        uint32_t nowMs) {
  if (activePage_ == 0 && selectedControl_[0] == 4) {
    sendCommand(LINE_CMD_TOGGLE_FOLLOW, nowMs);
  } else if (activePage_ == 1) {
    sendCommand(selectedControl_[1] == 0 ? LINE_CMD_TOGGLE_LAP
                                         : LINE_CMD_RESET_LAP,
                nowMs);
  } else if (activePage_ == 2) {
    if (selectedControl_[2] == 0) {
      if (telemetry.activeMode != MODE_LINE_FOLLOW ||
          telemetry.ghostState != LINE_STATE_MAP_RUNNING) {
        resetPath();
      }
      sendCommand(LINE_CMD_TOGGLE_MAP, nowMs);
    } else {
      resetPath();
      sendCommand(LINE_CMD_RESET_MAP, nowMs);
    }
  }
}

void TXMode_LineFollow::sendCommand(LineCommand command, uint32_t nowMs) {
  activeCommand_ = command;
  commandStartedAt_ = nowMs;
  feedbackPlay(HAPTIC_CLICK);
}

void TXMode_LineFollow::openPreferences() {
  if (preferencesOpen_) {
    return;
  }
  preferencesOpen_ = preferences_.begin("linefollow", false);
  if (!preferencesOpen_) {
    return;
  }

  setP_ = sanitizeSetting(preferences_.getUChar("p", setP_), 255);
  setI_ = sanitizeSetting(preferences_.getUChar("i", setI_), 255);
  setD_ = sanitizeSetting(preferences_.getUChar("d", setD_), 255);
  setSpeed_ = sanitizeSetting(preferences_.getUChar("speed", setSpeed_), 225);
}

void TXMode_LineFollow::saveSettings() {
  if (!settingsDirty_ || !preferencesOpen_) {
    return;
  }
  preferences_.putUChar("p", setP_);
  preferences_.putUChar("i", setI_);
  preferences_.putUChar("d", setD_);
  preferences_.putUChar("speed", setSpeed_);
  settingsDirty_ = false;
}

void TXMode_LineFollow::markSettingsChanged(uint32_t nowMs) {
  settingsDirty_ = true;
  settingsChangedAt_ = nowMs;
}

uint8_t TXMode_LineFollow::sanitizeSetting(uint8_t value, uint8_t maximum) {
  value = min(value, maximum);
  if (value == maximum) {
    return value;
  }
  return static_cast<uint8_t>((value / 5) * 5);
}

void TXMode_LineFollow::resetPath() {
  pathCount_ = 0;
  pathSampleIntervalMs_ = 80;
  lastPathSampleAt_ = 0;
}

void TXMode_LineFollow::capturePathPoint(const RxPacket& telemetry,
                                         uint32_t nowMs) {
  if (telemetry.ghostState != LINE_STATE_MAP_RUNNING &&
      telemetry.ghostState != LINE_STATE_MAP_SAVED) {
    return;
  }
  if (nowMs - lastPathSampleAt_ < pathSampleIntervalMs_) {
    return;
  }
  if (pathCount_ > 0 && pathX_[pathCount_ - 1] == telemetry.ghostX &&
      pathY_[pathCount_ - 1] == telemetry.ghostY) {
    return;
  }
  if (pathCount_ >= kMaximumPathPoints) {
    compactPath();
  }

  pathX_[pathCount_] = telemetry.ghostX;
  pathY_[pathCount_] = telemetry.ghostY;
  ++pathCount_;
  lastPathSampleAt_ = nowMs;
}

void TXMode_LineFollow::compactPath() {
  if (pathCount_ < 3) {
    return;
  }
  uint16_t destination = 1;
  for (uint16_t source = 2; source < pathCount_; source += 2) {
    pathX_[destination] = pathX_[source];
    pathY_[destination] = pathY_[source];
    ++destination;
  }
  pathCount_ = destination;
  pathSampleIntervalMs_ = pathSampleIntervalMs_ >= 640
                              ? 1280
                              : pathSampleIntervalMs_ * 2;
}

void TXMode_LineFollow::drawHeader(Display& display) const {
  TFT_eSprite& sprite = display.menuSprite;
  sprite.fillRect(0, 0, 320, 27, kTheme);
  sprite.setTextDatum(TL_DATUM);
  sprite.setTextColor(TFT_BLACK, kTheme);
  sprite.drawString("LINE FOLLOW", 10, 5, 2);
  for (uint8_t page = 0; page < 3; ++page) {
    sprite.fillCircle(282 + page * 14, 13, 4,
                      page == activePage_ ? TFT_WHITE : 0x43E8);
  }
}

void TXMode_LineFollow::drawLineSensors(TFT_eSprite& sprite, uint8_t lineBits,
                                        int centerX, int centerY) const {
  for (uint8_t index = 0; index < 5; ++index) {
    const int x = centerX + (static_cast<int>(index) - 2) * 16;
    const bool black = (lineBits & (1U << index)) != 0;
    sprite.fillCircle(x, centerY, 5, black ? kTheme : TFT_BLACK);
    sprite.drawCircle(x, centerY, 6, black ? TFT_WHITE : TFT_DARKGREY);
  }
}

void TXMode_LineFollow::drawPidPage(Display& display,
                                    const RxPacket& telemetry) const {
  TFT_eSprite& sprite = display.menuSprite;
  sprite.fillSprite(TFT_BLACK);
  drawHeader(display);

  sprite.setTextDatum(TL_DATUM);
  sprite.setTextColor(autonomyRunning(telemetry) ? kTheme : TFT_LIGHTGREY,
                      TFT_BLACK);
  sprite.drawString(stateLabel(telemetry), 10, 35, 2);
  drawLineSensors(sprite, telemetry.irBits, 271, 43);

  const char labels[3] = {'P', 'I', 'D'};
  const uint16_t labelColors[3] = {TFT_RED, TFT_GREEN, TFT_BLUE};
  const uint8_t values[3] = {setP_, setI_, setD_};
  for (uint8_t index = 0; index < 3; ++index) {
    const int x = 8 + index * 104;
    const bool selected = selectedControl_[0] == index;
    sprite.fillRoundRect(x, 58, 96, 59, 4, kPanel);
    sprite.drawRoundRect(x, 58, 96, 59, 4,
                         selected ? TFT_WHITE : TFT_DARKGREY);
    sprite.setTextColor(labelColors[index], kPanel);
    sprite.setTextDatum(TL_DATUM);
    char label[2] = {labels[index], '\0'};
    sprite.drawString(label, x + 9, 67, 4);
    sprite.setTextColor(TFT_WHITE, kPanel);
    sprite.setTextDatum(MR_DATUM);
    sprite.drawNumber(values[index], x + 86, 87, 4);
  }

  const bool speedSelected = selectedControl_[0] == 3;
  sprite.fillRoundRect(8, 126, 304, 35, 4, kPanel);
  sprite.drawRoundRect(8, 126, 304, 35, 4,
                       speedSelected ? TFT_WHITE : TFT_DARKGREY);
  sprite.setTextDatum(TL_DATUM);
  sprite.setTextColor(TFT_LIGHTGREY, kPanel);
  sprite.drawString("PWM", 16, 137, 2);
  sprite.drawRect(64, 136, 203, 13, TFT_DARKGREY);
  sprite.fillRect(66, 138, map(setSpeed_, 0, 225, 0, 199), 9, kTheme);
  sprite.setTextColor(TFT_WHITE, kPanel);
  char speedText[5]{};
  snprintf(speedText, sizeof(speedText), "%u", setSpeed_);
  sprite.drawRightString(speedText, 302, 135, 2);

  const bool startSelected = selectedControl_[0] == 4;
  const bool running = autonomyRunning(telemetry);
  const uint16_t actionColor = running ? TFT_RED : kTheme;
  sprite.fillRoundRect(90, 171, 140, 32, 4,
                       startSelected ? actionColor
                                     : display.blendColor(actionColor, 0.45f));
  if (startSelected) {
    sprite.drawRoundRect(88, 169, 144, 36, 6, TFT_WHITE);
  }
  sprite.setTextDatum(MC_DATUM);
  sprite.setTextColor(startSelected ? TFT_BLACK : TFT_LIGHTGREY);
  sprite.drawString(running ? "STOP" : "START", 160, 187, 2);
  sprite.setTextDatum(TL_DATUM);
  display.presentContent(sprite);
}

void TXMode_LineFollow::drawLapPage(Display& display,
                                    const RxPacket& telemetry) const {
  TFT_eSprite& sprite = display.menuSprite;
  sprite.fillSprite(TFT_BLACK);
  drawHeader(display);

  sprite.setTextDatum(TC_DATUM);
  sprite.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  sprite.drawString("LAP TIMER", 160, 35, 2);

  const uint32_t elapsed = telemetry.lapTimeMs;
  const uint32_t minutes = (elapsed / 60000UL) % 100UL;
  const uint8_t seconds = (elapsed / 1000UL) % 60UL;
  const uint16_t milliseconds = elapsed % 1000UL;
  char timerText[20]{};
  snprintf(timerText, sizeof(timerText), "%02lu:%02u.%03u",
           static_cast<unsigned long>(minutes), seconds, milliseconds);
  sprite.setTextColor(kTheme, TFT_BLACK);
  sprite.drawString(timerText, 160, 58, 6);

  const char* lapLabel = "IDLE - MANUAL RC";
  if (telemetry.lapState == LINE_LAP_RUNNING) {
    lapLabel = "RACING";
  } else if (telemetry.lapState == LINE_LAP_FINISHED) {
    lapLabel = "LAP COMPLETE";
  } else if (telemetry.lapState == LINE_LAP_STOPPED) {
    lapLabel = "STOPPED";
  }
  sprite.setTextColor(telemetry.lapState == LINE_LAP_FINISHED
                          ? TFT_YELLOW
                          : TFT_WHITE,
                      TFT_BLACK);
  sprite.drawString(lapLabel, 160, 116, 2);
  drawLineSensors(sprite, telemetry.irBits, 160, 147);

  const bool running = telemetry.activeMode == MODE_LINE_FOLLOW &&
                       telemetry.ghostState == LINE_STATE_LAP_RUNNING;
  const char* labels[2] = {running ? "STOP" : "START", "RESET"};
  const uint16_t colors[2] = {
      static_cast<uint16_t>(running ? TFT_RED : kTheme), TFT_ORANGE};
  for (uint8_t index = 0; index < 2; ++index) {
    const int x = 28 + index * 152;
    const bool selected = selectedControl_[1] == index;
    sprite.fillRoundRect(x, 171, 112, 31, 4,
                         selected ? colors[index]
                                  : display.blendColor(colors[index], 0.4f));
    if (selected) {
      sprite.drawRoundRect(x - 2, 169, 116, 35, 6, TFT_WHITE);
    }
    sprite.setTextDatum(MC_DATUM);
    sprite.setTextColor(selected ? TFT_BLACK : TFT_LIGHTGREY);
    sprite.drawString(labels[index], x + 56, 186, 2);
  }
  sprite.setTextDatum(TL_DATUM);
  display.presentContent(sprite);
}

void TXMode_LineFollow::drawMapPage(Display& display,
                                    const RxPacket& telemetry) const {
  TFT_eSprite& sprite = display.menuSprite;
  sprite.fillSprite(TFT_BLACK);
  drawHeader(display);

  constexpr int boxX = 8;
  constexpr int boxY = 34;
  constexpr int boxWidth = 304;
  constexpr int boxHeight = 135;
  const bool encodersReady = (telemetry.flags & RX_FLAG_ENCODERS_READY) != 0;
  const bool imuReady = (telemetry.flags & RX_FLAG_IMU_READY) != 0;
  sprite.fillRect(boxX, boxY, boxWidth, boxHeight, 0x0841);
  for (int x = boxX + 38; x < boxX + boxWidth; x += 38) {
    sprite.drawFastVLine(x, boxY + 1, boxHeight - 2, 0x18E3);
  }
  for (int y = boxY + 34; y < boxY + boxHeight; y += 34) {
    sprite.drawFastHLine(boxX + 1, y, boxWidth - 2, 0x18E3);
  }
  sprite.drawRect(boxX, boxY, boxWidth, boxHeight, TFT_DARKGREY);

  if (pathCount_ > 0) {
    float minimumX = pathX_[0];
    float maximumX = pathX_[0];
    float minimumY = pathY_[0];
    float maximumY = pathY_[0];
    for (uint16_t index = 1; index < pathCount_; ++index) {
      minimumX = min(minimumX, static_cast<float>(pathX_[index]));
      maximumX = max(maximumX, static_cast<float>(pathX_[index]));
      minimumY = min(minimumY, static_cast<float>(pathY_[index]));
      maximumY = max(maximumY, static_cast<float>(pathY_[index]));
    }

    const float spanX = max(maximumX - minimumX, 20.0f);
    const float spanY = max(maximumY - minimumY, 20.0f);
    const float scale = min((boxWidth - 18.0f) / spanX,
                            (boxHeight - 18.0f) / spanY);
    const float centerX = (minimumX + maximumX) * 0.5f;
    const float centerY = (minimumY + maximumY) * 0.5f;
    const float screenCenterX = boxX + boxWidth * 0.5f;
    const float screenCenterY = boxY + boxHeight * 0.5f;

    auto mapX = [&](int16_t value) {
      return clampScreenCoordinate(screenCenterX + (value - centerX) * scale);
    };
    auto mapY = [&](int16_t value) {
      return clampScreenCoordinate(screenCenterY - (value - centerY) * scale);
    };

    for (uint16_t index = 1; index < pathCount_; ++index) {
      sprite.drawLine(mapX(pathX_[index - 1]), mapY(pathY_[index - 1]),
                      mapX(pathX_[index]), mapY(pathY_[index]), kTheme);
    }
    sprite.fillCircle(mapX(pathX_[0]), mapY(pathY_[0]), 3, TFT_YELLOW);

    const int robotX = mapX(telemetry.ghostX);
    const int robotY = mapY(telemetry.ghostY);
    const float heading = telemetry.headingDeg * DEG_TO_RAD;
    const int tipX = robotX + static_cast<int>(sinf(heading) * 9.0f);
    const int tipY = robotY - static_cast<int>(cosf(heading) * 9.0f);
    const int leftX = robotX + static_cast<int>(sinf(heading - 2.4f) * 6.0f);
    const int leftY = robotY - static_cast<int>(cosf(heading - 2.4f) * 6.0f);
    const int rightX = robotX + static_cast<int>(sinf(heading + 2.4f) * 6.0f);
    const int rightY = robotY - static_cast<int>(cosf(heading + 2.4f) * 6.0f);
    sprite.fillTriangle(tipX, tipY, leftX, leftY, rightX, rightY, TFT_CYAN);
  } else {
    const bool odometryReady = encodersReady && imuReady;
    const char* readinessText = "MAP READY";
    if (!encodersReady) {
      readinessText = "WAITING FOR ENCODERS";
    } else if (!imuReady) {
      readinessText = "WAITING FOR IMU";
    }
    sprite.setTextDatum(MC_DATUM);
    sprite.setTextColor(!odometryReady ||
                                telemetry.ghostState == LINE_STATE_ODOMETRY_WAIT
                            ? TFT_ORANGE
                            : TFT_DARKGREY,
                        0x0841);
    sprite.drawString(readinessText, 160, 101, 2);
  }

  sprite.setTextDatum(TL_DATUM);
  sprite.setTextColor(TFT_WHITE, 0x0841);
  sprite.drawString(stateLabel(telemetry), 14, 40, 2);
  sprite.setTextColor(encodersReady ? kTheme : TFT_RED, 0x0841);
  sprite.drawString("ENC", 241, 40, 1);
  sprite.fillCircle(266, 44, 3, encodersReady ? kTheme : TFT_RED);
  sprite.setTextColor(imuReady ? kTheme : TFT_RED, 0x0841);
  sprite.drawString("IMU", 274, 40, 1);
  sprite.fillCircle(302, 44, 3, imuReady ? kTheme : TFT_RED);

  const bool running = telemetry.activeMode == MODE_LINE_FOLLOW &&
                       telemetry.ghostState == LINE_STATE_MAP_RUNNING;
  const char* labels[2] = {running ? "STOP" : "START", "RESET"};
  const uint16_t colors[2] = {
      static_cast<uint16_t>(running ? TFT_RED : kTheme), TFT_ORANGE};
  for (uint8_t index = 0; index < 2; ++index) {
    const int x = 28 + index * 152;
    const bool selected = selectedControl_[2] == index;
    sprite.fillRoundRect(x, 177, 112, 28, 4,
                         selected ? colors[index]
                                  : display.blendColor(colors[index], 0.4f));
    if (selected) {
      sprite.drawRoundRect(x - 2, 175, 116, 32, 6, TFT_WHITE);
    }
    sprite.setTextDatum(MC_DATUM);
    sprite.setTextColor(selected ? TFT_BLACK : TFT_LIGHTGREY);
    sprite.drawString(labels[index], x + 56, 191, 2);
  }
  sprite.setTextDatum(TL_DATUM);
  display.presentContent(sprite);
}

const char* TXMode_LineFollow::stateLabel(const RxPacket& telemetry) const {
  if (telemetry.activeMode != MODE_LINE_FOLLOW) {
    return "WAITING FOR ROBOT";
  }
  if ((telemetry.flags & RX_FLAG_IR_READY) == 0) {
    return "IR SENSOR WAIT";
  }
  switch (telemetry.ghostState) {
    case LINE_STATE_FOLLOWING: return "FOLLOWING";
    case LINE_STATE_LAP_RUNNING: return "LAP RUNNING";
    case LINE_STATE_LAP_FINISHED: return "LAP COMPLETE";
    case LINE_STATE_MAP_RUNNING: return "MAPPING";
    case LINE_STATE_MAP_SAVED: return "MAP SAVED";
    case LINE_STATE_ODOMETRY_WAIT: return "ODOMETRY WAIT";
    case LINE_STATE_MANUAL:
    default: return "MANUAL RC";
  }
}

bool TXMode_LineFollow::autonomyRunning(const RxPacket& telemetry) {
  return telemetry.activeMode == MODE_LINE_FOLLOW &&
         (telemetry.ghostState == LINE_STATE_FOLLOWING ||
          telemetry.ghostState == LINE_STATE_LAP_RUNNING ||
          telemetry.ghostState == LINE_STATE_MAP_RUNNING);
}
