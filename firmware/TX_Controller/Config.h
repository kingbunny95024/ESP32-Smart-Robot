#pragma once

#include <Arduino.h>

constexpr uint8_t ROBOT_MAC[6] = {0,0,0,0,0,0}; // Replace locally with RX station MAC.

constexpr uint8_t PIN_JOY_X = 34;
constexpr uint8_t PIN_JOY_Y = 35;
constexpr uint8_t PIN_NAV_ADC = 32;
constexpr uint8_t PIN_TX_BATTERY = 36;
constexpr uint8_t PIN_VIBRATION = 26;
constexpr uint8_t PIN_BUZZER = 25;
constexpr uint8_t PIN_TX_IMU_SDA = 21;
constexpr uint8_t PIN_TX_IMU_SCL = 22;

// 1 = landscape, USB/FPC side depends on your exact module.
// If the screen is upside down in the transmitter body, change this to 3.
constexpr uint8_t TFT_SCREEN_ROTATION = 1;

constexpr int JOY_X_MIN = 1456;     // Full physical right, lower raw value.
constexpr int JOY_X_CENTER = 1801;
constexpr int JOY_X_MAX = 2170;     // Full physical left, higher raw value.
constexpr int JOY_Y_MIN = 1475;     // Full physical up/forward, lower raw value.
constexpr int JOY_Y_CENTER = 1828;
constexpr int JOY_Y_MAX = 2139;     // Full physical down/backward, higher raw value.
constexpr int JOY_RAW_DEADZONE = 35;

constexpr int NAV_UP_MIN = 2236;
constexpr int NAV_UP_MAX = 2283;
constexpr int NAV_DOWN_MIN = 198;
constexpr int NAV_DOWN_MAX = 208;
constexpr int NAV_LEFT_MIN = 2766;
constexpr int NAV_LEFT_MAX = 2774;
constexpr int NAV_RIGHT_MIN = 1535;
constexpr int NAV_RIGHT_MAX = 1582;
constexpr int NAV_OK_MIN = 3151;
constexpr int NAV_OK_MAX = 3167;
constexpr int NAV_RANGE_PAD = 40;
constexpr uint16_t NAV_DEBOUNCE_MS = 45;

constexpr float TX_BATTERY_DIVIDER_RATIO = 2.0f; // 100k high side, 100k low side.
constexpr uint16_t TX_BATTERY_EMPTY_MV = 3200;
constexpr uint16_t TX_BATTERY_FULL_MV = 4200;

constexpr uint16_t TX_SEND_INTERVAL_MS = 30;
constexpr uint16_t TX_DISPLAY_INTERVAL_MS = 25;
constexpr uint16_t LINK_TIMEOUT_MS = 650;

constexpr uint8_t VIB_LVL1 = 75;
constexpr uint8_t VIB_LVL2 = 155;
constexpr uint8_t VIB_LVL3 = 255;
constexpr uint16_t VIB_WARN1_MM = 120;
constexpr uint16_t VIB_WARN2_MM = 60;
constexpr uint16_t VIB_WARN3_MM = 36;

// Add to Config.h if not present
constexpr uint16_t SCREEN_WIDTH  = 320;
constexpr uint16_t SCREEN_HEIGHT = 240;

constexpr uint16_t COLOR_SAFE    = 0xFFE0; // Yellow
constexpr uint16_t COLOR_ALERT   = 0xFD20; // Orange
constexpr uint16_t COLOR_WARNING = 0xF800; // Red

constexpr uint16_t ZONE_SAFE_MM    = 600;
constexpr uint16_t ZONE_ALERT_MM   = 300;
