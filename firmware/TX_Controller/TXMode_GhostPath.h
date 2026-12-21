#pragma once
#include "TXMode.h"
#include "GhostProtocol.h"
#include "GhostImuProtocol.h"
#include <Preferences.h>

class TXMode_GhostPath : public TXMode {
 public:
  void init() override;
  void exit() override;
  void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& packet) override;
  void updateDisplay(Display& display, const RxPacket& telemetry) override;
 private:
  Preferences preferences_;
  bool open_ = false, dirty_ = false, pendingOk_ = false;
  bool goSettings_ = false;
  uint8_t lastSide_ = 0;
  uint32_t sideAt_ = 0;
  uint8_t page_ = 0, selected_ = 0, speed_ = 100, command_ = 0, confirm_ = 0, previousState_ = 255;
  uint32_t commandAt_ = 0, okAt_ = 0, changedAt_ = 0, confirmAt_ = 0, sampleAt_ = 0;
  int16_t x_[512]{}, y_[512]{};
  uint16_t count_ = 0;
  bool live(const RxPacket& telemetry) const;
  void save();
  void send(uint8_t command, uint32_t now);
  void activate(const RxPacket& telemetry, uint32_t now);
  void trail(const RxPacket& telemetry, uint32_t now);
};
