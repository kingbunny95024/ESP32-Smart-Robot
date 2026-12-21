#pragma once
#include "TXMode.h" // Removed the ../

class TXMode_MainMenu : public TXMode {
public:
    void init() override;
    void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& txPacket) override;
    void updateDisplay(Display& display, const RxPacket& telemetry) override;
    void exit() override;

private:
    float currentView = 0.0f;
    uint8_t selectedIndex = 0;
    unsigned long lastScrollTime = 0;
    bool redraw_ = true;
};
