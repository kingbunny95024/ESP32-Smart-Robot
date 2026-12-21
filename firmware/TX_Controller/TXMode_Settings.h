#pragma once
#include "TXMode.h"
#include "SettingsProtocol.h"
#include "TXSettingsViews.h"

class TXMode_Settings : public TXMode {
 public:
  void init() override;
  void exit() override;
  void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& packet) override;
  void updateDisplay(Display& display, const RxPacket& telemetry) override;
 private:
  uint8_t selected_ = 0, command_ = 0, confirmation_ = 0;
  uint8_t page_ = 0;
  SwitchDiagnostics switch_;
  bool pendingOk_ = false;
  bool testingSwitch_ = false;
  uint32_t commandAt_ = 0, okAt_ = 0, confirmationAt_ = 0;
  bool live(const RxPacket& telemetry) const;
  void changePage(int direction);
  bool acceptOk(const RxPacket& telemetry, uint32_t now);
  void localAction(uint32_t now);
  void drawRobot(TFT_eSprite& sprite, const RxPacket& telemetry);
};
