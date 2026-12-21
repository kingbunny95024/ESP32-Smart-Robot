#pragma once

#include "TXMode.h"
#include "Feedback.h"

class TXMode_RC : public TXMode {
public:
    void init() override;
    void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& txPacket) override;
    void updateDisplay(Display& display, const RxPacket& telemetry) override;
    void exit() override;

private:
    InputState lastInput{};
    uint8_t alert_ = 0;
    bool moving_ = false;
    uint32_t pulseAt_ = 0;
    bool live(const RxPacket& telemetry) const;
    void updateFeedback(const RxPacket& telemetry);
    void drawStick(TFT_eSprite& surface) const;
    void drawRadar(TFT_eSprite& surface, const RxPacket& telemetry, bool online) const;
    static uint16_t distanceColor(uint16_t mm);
};
