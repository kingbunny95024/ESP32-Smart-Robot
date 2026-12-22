#pragma once

#include <Preferences.h>

#include "Feedback.h"
#include "TXMode.h"

class TXMode_LineFollow : public TXMode {
 public:
  TXMode_LineFollow() = default;

  void init() override;
  void updateInput(const InputState& input, const RxPacket& telemetry,
                   TxPacket& txPacket) override;
  void updateDisplay(Display& display, const RxPacket& telemetry) override;
  void exit() override;

 private:
  static constexpr uint16_t kMaximumPathPoints = 600;
  static constexpr uint16_t kDoubleClickMs = 320;
  static constexpr uint16_t kOkCommitMs = 410;
  static constexpr uint16_t kCommandPulseMs = 120;
  static constexpr uint16_t kSettingsSaveDelayMs = 1200;

  uint8_t activePage_ = 0;
  uint8_t selectedControl_[3] = {0, 0, 0};
  uint8_t setP_ = 60;
  uint8_t setI_ = 0;
  uint8_t setD_ = 80;
  uint8_t setSpeed_ = 50;

  NavButton pendingHorizontal_ = NAV_NONE;
  uint32_t pendingHorizontalAt_ = 0;
  bool pendingOk_ = false;
  uint32_t pendingOkAt_ = 0;
  NavButton heldAdjustment_ = NAV_NONE;
  uint32_t heldAdjustmentStartedAt_ = 0;
  uint32_t lastAdjustmentRepeatAt_ = 0;
  LineCommand activeCommand_ = LINE_CMD_NONE;
  uint32_t commandStartedAt_ = 0;

  Preferences preferences_;
  bool preferencesOpen_ = false;
  bool settingsDirty_ = false;
  uint32_t settingsChangedAt_ = 0;

  int16_t pathX_[kMaximumPathPoints]{};
  int16_t pathY_[kMaximumPathPoints]{};
  uint16_t pathCount_ = 0;
  uint16_t pathSampleIntervalMs_ = 80;
  uint32_t lastPathSampleAt_ = 0;

  void handleNewPress(NavButton nav, const RxPacket& telemetry, uint32_t nowMs);
  void handleHorizontalPress(NavButton nav, uint32_t nowMs);
  void applyPendingHorizontal();
  void changePage(int8_t direction);
  void updateHeldAdjustment(NavButton nav, uint32_t nowMs);
  void adjustSelected(int8_t direction);
  void executeSelected(const RxPacket& telemetry, uint32_t nowMs);
  void sendCommand(LineCommand command, uint32_t nowMs);

  void openPreferences();
  void saveSettings();
  void markSettingsChanged(uint32_t nowMs);
  static uint8_t sanitizeSetting(uint8_t value, uint8_t maximum);

  void resetPath();
  void capturePathPoint(const RxPacket& telemetry, uint32_t nowMs);
  void compactPath();

  void drawHeader(Display& display) const;
  void drawLineSensors(TFT_eSprite& sprite, uint8_t lineBits, int centerX,
                       int centerY) const;
  void drawPidPage(Display& display, const RxPacket& telemetry) const;
  void drawLapPage(Display& display, const RxPacket& telemetry) const;
  void drawMapPage(Display& display, const RxPacket& telemetry) const;
  const char* stateLabel(const RxPacket& telemetry) const;
  static bool autonomyRunning(const RxPacket& telemetry);
};
