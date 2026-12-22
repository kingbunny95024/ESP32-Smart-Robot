#pragma once
#include "TXMode.h"
#include "ObstacleAvoidProtocol.h"
#include <Preferences.h>

class TXMode_ObstAvoid : public TXMode {
 public:
  void init() override;
  void exit() override;
  void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& packet) override;
  void updateDisplay(Display& display, const RxPacket& telemetry) override;
 private:
  Preferences preferences_;
  bool open_ = false, dirty_ = false, pendingOk_ = false;
  uint8_t selected_ = 2, speed_ = 210, gap_ = 18, command_ = 0;
  uint32_t okAt_ = 0, commandAt_ = 0, changedAt_ = 0;
  bool live(const RxPacket& telemetry) const;
  void save();
};
