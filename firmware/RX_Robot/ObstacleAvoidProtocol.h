#pragma once
#include <stdint.h>

constexpr uint8_t AVOID_SIGNATURE = 0xC4;
enum AvoidCommand : uint8_t { AVOID_CMD_NONE, AVOID_CMD_START = 0x51, AVOID_CMD_STOP };
enum AvoidState : uint8_t { AVOID_MANUAL, AVOID_CRUISE, AVOID_BRAKE, AVOID_TURN,
  AVOID_BLOCKED, AVOID_SENSOR_FAULT, AVOID_TOF_QUALITY };
inline bool avoidRunning(uint8_t state) { return state >= AVOID_CRUISE && state <= AVOID_TURN; }
inline bool avoidFault(uint8_t state) { return state >= AVOID_BLOCKED; }
// TX speed_GP=wheel PWM ceiling (80..255), tuneP_GP=front turn distance cm (8..30).
// Face distances; 210 PWM / 18 cm reproduces the old 200/100 cruise profile.
// AVOID_BRAKE is retained for wire compatibility but is no longer emitted.
// RX ghostState=state, ghostX=turn side (-1 left), ghostTimeProgress=turn count.
