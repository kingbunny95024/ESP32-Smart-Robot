#include "TXMode_MainMenu.h"
#include "Feedback.h"
#include "ModeRegistry.h"

void TXMode_MainMenu::init() {
    if (selectedIndex >= TxModeRegistry::kModeCount) {
        selectedIndex = 0;
    }
    currentView = selectedIndex;
    lastScrollTime = 0;
    redraw_ = true;
}

void TXMode_MainMenu::updateInput(const InputState& input, const RxPacket& telemetry, TxPacket& txPacket) {
    (void)telemetry;
    // The menu never inherits motion or an action from the previous mode.
    txPacket.mode = 0;
    txPacket.joyX = txPacket.joyY = 0;
    txPacket.buttons = 0;
    if (input.navNewPress && input.nav == NAV_OK) {
        txPacket.mode = TxModeRegistry::modeAt(selectedIndex);
        feedbackPlay(HAPTIC_CLICK);
        return;
    }
    uint32_t now = millis();

    if (abs(input.joyY) > 20) {
        int scrollDelay = map(100 - abs(input.joyY), 0, 80, 40, 500);
        if (now - lastScrollTime >= constrain(scrollDelay, 40, 500)) {
            const uint8_t nextIndex = TxModeRegistry::nextIndex(
                selectedIndex, input.joyY > 0 ? -1 : 1);
            if (nextIndex != selectedIndex) {
                selectedIndex = nextIndex;
                feedbackPlay(HAPTIC_TICK);
            }
            lastScrollTime = now;
        }
    }

    if (input.navNewPress && (input.nav == NAV_UP || input.nav == NAV_DOWN)) {
        const uint8_t nextIndex = TxModeRegistry::nextIndex(
            selectedIndex, input.nav == NAV_UP ? -1 : 1);
        if (nextIndex != selectedIndex) {
            selectedIndex = nextIndex;
            feedbackPlay(HAPTIC_TICK);
        }
    }

}

void TXMode_MainMenu::updateDisplay(Display& display, const RxPacket& telemetry) {
    (void)telemetry;
    const float diff = selectedIndex - currentView;
    if (abs(diff) < 0.01f && !redraw_) return;
    currentView += diff * 0.25;
    if (abs(selectedIndex - currentView) < 0.01f) currentView = selectedIndex;
    redraw_ = false;

    display.menuSprite.fillSprite(TFT_BLACK);
    display.menuSprite.fillRect(0, 0, 320, 24, TFT_DARKGREY);
    display.menuSprite.setTextColor(TFT_WHITE);
    display.menuSprite.drawCentreString("SELECT MODE", 160, 4, 2);

    for (uint8_t index = 0; index < TxModeRegistry::kModeCount; ++index) {
        const float dist = index - currentView;
        if (abs(dist) > 2.5) continue;
        const uint8_t mode = TxModeRegistry::modeAt(index);
        const int y = 120 + (dist * 50);
        const float scale = 1.0f - (abs(dist) / 3.0f);
        const int w = 220 + (60 * scale);
        const int h = 24 + (16 * scale);
        const int x = 160 - (w / 2);
        const uint16_t color = display.modeColor(mode);

        if (abs(dist) < 0.1) {
            display.menuSprite.fillRoundRect(x, y - h/2, w, h, 8, color);
            display.menuSprite.drawRoundRect(x+2, y - (h/2)+2, w-4, h-4, 6, TFT_WHITE);
            display.menuSprite.setTextColor(TFT_BLACK);
            display.menuSprite.setTextDatum(MC_DATUM);
            display.menuSprite.drawString(display.modeName(mode), 160, y, 4);
            display.menuSprite.setTextDatum(TL_DATUM);
        } else {
            display.menuSprite.drawRoundRect(x, y - h/2, w, h, 6, TFT_DARKGREY);
            display.menuSprite.setTextColor(color);
            display.menuSprite.setTextDatum(MC_DATUM);
            display.menuSprite.drawString(display.modeName(mode), 160, y, 2);
            display.menuSprite.setTextDatum(TL_DATUM);
        }
    }
    // Draw the fixed header last so animated items cannot paint through it.
    display.menuSprite.fillRect(0, 0, 320, 24, TFT_DARKGREY);
    display.menuSprite.setTextDatum(TL_DATUM);
    display.menuSprite.setTextColor(TFT_WHITE);
    display.menuSprite.drawCentreString("SELECT MODE", 160, 4, 2);
    display.presentContent(display.menuSprite);
}

void TXMode_MainMenu::exit() {
}
