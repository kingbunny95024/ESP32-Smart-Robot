#pragma once
#include <stdint.h>

namespace ShapeDrawingConfig {
constexpr uint16_t encoderFreshMs = 160;
constexpr uint16_t controlMs = 20;
constexpr uint16_t calibrationTimeoutMs = 2500;
constexpr uint16_t calibrationCoastMs = 250;
constexpr int calibrationPwm = 65;
constexpr int calibrationTicks = 450;
constexpr uint16_t stallMs = 2500;
constexpr uint16_t settleMs = 120;
constexpr uint16_t settleTimeoutMs = 10000;
constexpr uint32_t runTimeoutMs = 600000;
constexpr int maximumPwm = 200;
constexpr float acceleration = 180.0f;
constexpr float positionGain = 3.0f;
constexpr float velocityGain = 0.45f;
constexpr float integralGain = 1.2f;
constexpr float integralLimit = 85.0f;
constexpr float lookaheadMm = 12.0f;
constexpr float wheelToleranceMm = 1.5f;
constexpr float trackingLimitMm = 120.0f;
constexpr float areaSpanMm = 2000.0f;
constexpr float bodyRadiusMm = 220.0f;
constexpr uint16_t obstacleGapMm = 20;
}
