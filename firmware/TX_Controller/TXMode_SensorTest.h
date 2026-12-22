#pragma once
#include "TXMode.h"
#include "SensorTestProtocol.h"

class TXMode_SensorTest : public TXMode {
 public:
  void init() override;
  void exit() override;
  void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& packet) override;
  void updateDisplay(Display& display, const RxPacket& telemetry) override;
 private:
  uint8_t page_ = 0, selected_ = 0;
  bool pendingOk_ = false;
  uint32_t okAt_ = 0;
  bool live(const RxPacket& telemetry) const;
  void drawImu(TFT_eSprite& sprite, const RxPacket& telemetry, bool ready);
  void drawTof(TFT_eSprite& sprite, const RxPacket& telemetry, bool ready);
  void drawWheels(TFT_eSprite& sprite, const RxPacket& telemetry, bool ready);
};
