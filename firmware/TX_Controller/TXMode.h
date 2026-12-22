#pragma once
#include "Packet.h"
#include "Input.h"
#include "Display.h"

#ifndef TXMODE_TFT
#define TXMODE_TFT(displayRef) ((displayRef).tft)
#endif

class TXMode {
public:
    virtual ~TXMode() {}

    // Called when the user selects this mode
    virtual void init() {}

    // Handles button clicks, joysticks, PID tuning, and sets TX Packet data
    virtual void updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& txPacket) = 0;

    // Tells the Display what UI to draw for this specific mode
    virtual void updateDisplay(Display& display, const RxPacket& telemetry) = 0;

    // Called when exiting back to the main menu
    virtual void exit() {}
};
