#include <Arduino.h>
#include "Config.h"
#include "Packet.h"
#include "Input.h"
#include "Radio.h"
#include "Display.h"
#include "Feedback.h"

#include "TXMode.h"
#include "TXMode_MainMenu.h"
#include "TXMode_RC.h"
#include "TXMode_LineFollow.h"
#include "TXMode_LineObstacle.h"
#include "TXMode_ShapeDrawing.h"
#include "TXMode_ObstAvoid.h"
#include "TXMode_GhostPath.h"
#include "TXMode_Settings.h"
#include "TXMode_SensorTest.h"
#include "TXMode_Horizon.h"
#include "TXMode_MotionControl.h"
#include "ModeRegistry.h"
#include "OkExitGesture.h"

TXMode_MainMenu txMainMenu;
TXMode_RC txRC;
TXMode_LineFollow txLineFollow;
TXMode_LineObstacle txLineObstacle;
TXMode_ShapeDrawing txShapeDrawing;
TXMode_ObstAvoid txObstacleAvoid;
TXMode_GhostPath txGhostPath;
TXMode_Settings txSettings;
TXMode_SensorTest txSensorTest;
TXMode_Horizon txHorizon;
TXMode_MotionControl txMotionControl;

TXMode* currentTXMode = nullptr;
constexpr uint8_t NO_ACTIVE_TX_MODE = 0xFF;
uint8_t activeTXModeID = NO_ACTIVE_TX_MODE;

Display display;
TxPacket txPacket;
RxPacket telemetry;

unsigned long lastSendAt = 0;
unsigned long lastDisplayAt = 0;
OkExitGesture okExit;
bool radioReady = false;

void setup() {
    Serial.begin(115200);

    feedbackBegin();
    inputBegin();
    initTxPacket(txPacket);
    initRxPacket(telemetry);

    display.begin();
    radioReady = radioBegin();
    switchTXMode(0);
}

void switchTXMode(uint8_t newModeID) {
    if (newModeID != 0 && !TxModeRegistry::contains(newModeID)) {
        newModeID = 0;
    }
    if (currentTXMode != nullptr && activeTXModeID == newModeID) {
        return;
    }

    const bool leavingExistingMode = currentTXMode != nullptr;
    if (currentTXMode != nullptr) {
        currentTXMode->exit();
    }

    if (leavingExistingMode) {
        feedbackPlay(newModeID == 0 ? HAPTIC_ZOOM_OUT : HAPTIC_ZOOM_IN);
    }
    display.tft.fillScreen(TFT_BLACK);
    display.invalidateRegions();

    activeTXModeID = newModeID;
    okExit.reset();
    txPacket.mode = newModeID;
    txPacket.joyX = 0;
    txPacket.joyY = 0;
    txPacket.nav = NAV_NONE;
    txPacket.buttons = 0;

    switch (newModeID) {
        case 0: currentTXMode = &txMainMenu; break;
        case MODE_RC_CONTROL: currentTXMode = &txRC; break;
        case MODE_LINE_FOLLOW: currentTXMode = &txLineFollow; break;
        case MODE_LINE_OBSTACLE: currentTXMode = &txLineObstacle; break;
        case MODE_SHAPE_DRAWING: currentTXMode = &txShapeDrawing; break;
        case MODE_OBSTACLE_AVOID: currentTXMode = &txObstacleAvoid; break;
        case MODE_GHOST_PATH: currentTXMode = &txGhostPath; break;
        case MODE_SETTINGS: currentTXMode = &txSettings; break;
        case MODE_SENSOR_TEST: currentTXMode = &txSensorTest; break;
        case MODE_HORIZON: currentTXMode = &txHorizon; break;
        case MODE_MOTION_CONTROL: currentTXMode = &txMotionControl; break;
        default:
            currentTXMode = &txMainMenu;
            activeTXModeID = 0;
            txPacket.mode = 0;
            break;
    }

    if (currentTXMode != nullptr) {
        currentTXMode->init();
    }
}

void loop() {
    feedbackUpdate();
    InputState input = inputRead();
    uint32_t now = millis();

    RxPacket incoming;
    if (radioReady && radioGetTelemetry(incoming)) {
        telemetry = incoming;
    }

    logMenuInput(input, now);

    // If Double Clicked, EXIT immediately and skip mode logic!
    if (okExit.update(input, activeTXModeID == 0, now)) {
        switchTXMode(0);
    }
    else if (currentTXMode != nullptr) {
        // Only run mode logic if we didn't just double click
        currentTXMode->updateInput(input, telemetry, txPacket);

        if (txPacket.mode != activeTXModeID) {
            switchTXMode(txPacket.mode);
        }
    }

    txPacket.txBatteryMv = input.txBatteryMv;
    txPacket.uptimeMs = now;
    txPacket.nav = static_cast<uint8_t>(input.nav);

    if (now - lastSendAt >= TX_SEND_INTERVAL_MS) {
        if (radioReady) {
            ++txPacket.seq;
            radioSendControl(txPacket);
        }
        lastSendAt = now;
    }

    if (now - lastDisplayAt >= TX_DISPLAY_INTERVAL_MS) {

        if (currentTXMode != nullptr) {
            currentTXMode->updateDisplay(display, telemetry);
        }
        display.drawSystemStatus(input, telemetry, radioReady,
                                 radioIsLinkFresh(LINK_TIMEOUT_MS), radioLastSendOk());
        lastDisplayAt = now;
    }
}

void logMenuInput(const InputState& input, uint32_t now) {
    static uint32_t loggedAt = 0;
    if (activeTXModeID != 0 || input.rawNav > 3900) return;
    if (!input.navNewPress && now - loggedAt < 250U) return;
    char line[80];
    const int length = snprintf(line, sizeof(line), "MENU ADC=%d NAV=%s PRESS=%u\n",
        input.rawNav, navName(input.nav), input.navNewPress ? 1U : 0U);
    if (length > 0 && length < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= length) {
        Serial.write(reinterpret_cast<const uint8_t*>(line), length);
        loggedAt = now;
    }
}
