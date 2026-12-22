#pragma once
#include <Preferences.h>
#include "TXMode.h"
#include "LineObstacleProtocol.h"

class TXMode_LineObstacle : public TXMode {
 public:
  void init() override;
  void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& packet) override;
  void updateDisplay(Display& display, const RxPacket& telemetry) override;
  void exit() override;
 private:
  uint8_t page_ = 0, selected_[2] = {0, 0};
  uint8_t p_ = 125, i_ = 0, d_ = 30, speed_ = 100;
  uint8_t gapCm_ = 10, insetMm_ = 40, bypassSpeed_ = 90;
  NavButton pendingHorizontal_ = NAV_NONE, held_ = NAV_NONE;
  bool pendingOk_ = false;
  uint32_t horizontalAt_ = 0, okAt_ = 0, heldAt_ = 0, repeatAt_ = 0;
  uint8_t command_ = OBS_CMD_NONE;
  uint32_t commandAt_ = 0;
  Preferences preferences_;
  bool preferencesOpen_ = false, dirty_ = false;
  uint32_t changedAt_ = 0;
  void press(NavButton nav, uint32_t now);
  void selectPending();
  void adjust(int direction, uint32_t now);
  void execute(const RxPacket& telemetry, uint32_t now);
  void loadSettings();
  void saveSettings();
  bool currentTelemetry(const RxPacket& telemetry) const;
  const char* stateLabel(const RxPacket& telemetry) const;
  void drawHeader(TFT_eSprite& sprite, const RxPacket& telemetry) const;
  void drawPid(TFT_eSprite& sprite) const;
  void drawAvoidance(TFT_eSprite& sprite, const RxPacket& telemetry) const;
  void drawAction(TFT_eSprite& sprite, const RxPacket& telemetry) const;
};
