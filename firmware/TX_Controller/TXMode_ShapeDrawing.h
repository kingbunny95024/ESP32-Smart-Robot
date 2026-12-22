#pragma once
#include <Preferences.h>
#include "TXMode.h"
#include "ShapePath.h"

class TXMode_ShapeDrawing : public TXMode {
 public:
  void init() override;
  void exit() override;
  void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& packet) override;
  void updateDisplay(Display& display, const RxPacket& telemetry) override;
 private:
  uint8_t shape_ = SHAPE_SQUARE, size_ = 60, speed_ = 100, selected_ = 3;
  uint8_t command_ = SHAPE_CMD_NONE;
  NavButton held_ = NAV_NONE;
  uint32_t heldAt_ = 0, repeatAt_ = 0, okAt_ = 0, commandAt_ = 0, changedAt_ = 0;
  bool pendingOk_ = false, dirty_ = false, preferencesOpen_ = false;
  Preferences preferences_;
  ShapePath preview_;
  uint8_t previewShape_ = 255, previewSize_ = 0;
  struct Point { int16_t x, y; };
  Point trail_[192]{};
  uint16_t trailCount_ = 0;
  uint32_t telemetryAt_ = UINT32_MAX, elapsed_ = 0;
  bool wasRunning_ = false;
  bool showResult_ = false;
  bool live(const RxPacket& telemetry) const;
  bool moving(const RxPacket& telemetry) const;
  void adjust(int direction, uint32_t now);
  void execute(const RxPacket& telemetry, uint32_t now);
  void save();
  void recordTrail(const RxPacket& telemetry);
  const char* status(const RxPacket& telemetry) const;
  void drawPreview(TFT_eSprite& sprite, const RxPacket& telemetry);
  void drawControls(TFT_eSprite& sprite, const RxPacket& telemetry) const;
};
