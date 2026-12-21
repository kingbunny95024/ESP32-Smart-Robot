#pragma once

#include <stdint.h>

// Mode 3 reuses packet fields; the wire layout and other modes stay compatible.
// TX: tuneP_GP = body gap (cm), tuneI_GP = sensor inset (mm), speed_GP = bypass PWM.
// RX: ghostState = state, ghostX = bypass side, ghostY = last curve side,
// ghostTimeTotal = sensor clearance (mm), ghostTimeProgress = completed bypasses.
constexpr uint8_t LINE_OBSTACLE_SIGNATURE = 0xA3;
enum ObstacleCommand : uint8_t { OBS_CMD_NONE = 0, OBS_CMD_START = 0x31, OBS_CMD_STOP = 0x32 };
enum ObstacleState : uint8_t {
  OBS_MANUAL = 0, OBS_FOLLOW, OBS_BRAKE, OBS_TURN_OUT, OBS_WALL_FOLLOW,
  OBS_CORNER, OBS_REJOIN, OBS_BLOCKED, OBS_SENSOR_FAULT, OBS_TIMEOUT
};
inline bool obstacleRunning(uint8_t state) {
  return state >= OBS_FOLLOW && state <= OBS_REJOIN;
}
inline bool obstacleFault(uint8_t state) {
  return state >= OBS_BLOCKED && state <= OBS_TIMEOUT;
}
