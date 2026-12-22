#pragma once

#include <stdint.h>

namespace LineObstacleConfig {
constexpr uint16_t tofArcRadiusMm = 60;
constexpr uint16_t bodyOuterWidthMm = 195;
constexpr uint16_t bodyRearFromArcCenterMm = 130;
// Round the measured 37.5 mm shell overhang up to a whole 5 mm setting.
constexpr uint8_t defaultInsetMm = 40;
constexpr uint16_t controlMs = 5;
constexpr uint16_t frontFreshMs = 180;
constexpr uint16_t sideFreshMs = 350;
constexpr uint16_t brakeMs = 100;
constexpr uint16_t curveConfirmMs = 180;
constexpr uint32_t bypassTimeoutMs = 90000;
constexpr uint16_t cornerTimeoutMs = 6000;
constexpr uint16_t rejoinTimeoutMs = 6000;
constexpr uint16_t lineLostTimeoutMs = 5000;
constexpr uint16_t lineClearMs = 80;
constexpr uint16_t lineConfirmMs = 20;
constexpr uint16_t centeredMs = 100;
constexpr uint16_t minimumBypassMs = 400;
constexpr uint16_t minimumWallMs = 100;
constexpr uint16_t hardClearanceMm = 20;
// Encounter/release distances are measured from the forward sensor faces.
constexpr uint16_t obstacleTriggerMm = 40;
constexpr uint16_t turnClearanceMm = 60;
constexpr uint16_t minimumTurnMs = 250;
constexpr uint16_t maximumFollowPwm = 225;
constexpr uint8_t maximumBypassPwm = 140;
constexpr uint8_t maximumPivotPwm = 120;
constexpr float curveFilterMs = 120.0f;
constexpr float curveBiasThreshold = 0.10f;
constexpr float wallGain = 0.35f;
constexpr float wallAngleGain = 0.45f;
}  // namespace LineObstacleConfig
