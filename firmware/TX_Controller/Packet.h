#pragma once
#include <Arduino.h>
#include <stddef.h>

constexpr uint16_t SCR_PACKET_MAGIC = 0x51C3;
constexpr uint8_t SCR_PACKET_VERSION = 2; // Incremented for safety
constexpr uint16_t SCR_INVALID_DISTANCE_MM = 8191;

enum RobotMode : uint8_t {
  MODE_RC_CONTROL = 1,
  MODE_LINE_FOLLOW = 2,
  MODE_LINE_OBSTACLE = 3,
  MODE_OBSTACLE_AVOID = 4,
  MODE_GHOST_PATH = 5,
  MODE_HAND_FOLLOW = 6,
  // Wire ID 7 is retired. Do not renumber the remaining modes.
  MODE_SPEED_TEST = 8,
  MODE_SENSOR_TEST = 9,
  MODE_SETTINGS = 10,
  MODE_TOUCH_CONTROL = 11,
  MODE_SHAPE_DRAWING = 12,
  MODE_HORIZON = 13,
  MODE_WALL_FOLLOW = 14,
  MODE_MOTION_CONTROL = 15
};

enum NavButton : uint8_t { NAV_NONE=0, NAV_UP=1, NAV_DOWN=2, NAV_LEFT=3, NAV_RIGHT=4, NAV_OK=5 };
enum RxFlags : uint8_t {
  RX_FLAG_TOF_READY = 1 << 0,
  RX_FLAG_IR_READY = 1 << 1,
  RX_FLAG_FAILSAFE = 1 << 2,
  RX_FLAG_ENCODERS_READY = 1 << 3,
  RX_FLAG_IMU_READY = 1 << 4
};

enum LineCommand : uint8_t {
  LINE_CMD_NONE = 0,
  LINE_CMD_TOGGLE_FOLLOW = 1,
  LINE_CMD_TOGGLE_LAP = 2,
  LINE_CMD_RESET_LAP = 3,
  LINE_CMD_TOGGLE_MAP = 4,
  LINE_CMD_RESET_MAP = 5
};

enum LineRunState : uint8_t {
  LINE_STATE_MANUAL = 0,
  LINE_STATE_FOLLOWING = 1,
  LINE_STATE_LAP_RUNNING = 2,
  LINE_STATE_LAP_FINISHED = 3,
  LINE_STATE_MAP_RUNNING = 4,
  LINE_STATE_MAP_SAVED = 5,
  LINE_STATE_ODOMETRY_WAIT = 6
};

enum LineLapState : uint8_t {
  LINE_LAP_IDLE = 0,
  LINE_LAP_RUNNING = 1,
  LINE_LAP_FINISHED = 2,
  LINE_LAP_STOPPED = 3
};

struct __attribute__((packed)) TxPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t mode;
  int8_t joyX;
  int8_t joyY;
  uint8_t nav;
  uint8_t buttons;

  // Separated PID Memories
  uint8_t tuneP_LF, tuneI_LF, tuneD_LF, speed_LF;
  uint8_t tuneP_GP, tuneI_GP, tuneD_GP, speed_GP;

  uint8_t shapeSizeCm;
  uint8_t touchAmpx10;

  uint16_t seq;
  uint16_t txBatteryMv;
  uint32_t uptimeMs;
};

struct __attribute__((packed)) RxPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t activeMode;
  uint8_t linkOk;
  uint16_t seqAck;
  uint16_t rxBatteryMv;
  uint16_t distanceMm[5];
  uint8_t irBits;
  uint8_t flags;      // RESTORED! Fixes Sensors.cpp error

  int16_t ghostX;
  int16_t ghostY;
  int16_t headingDeg; // Absolute Gyro Compass Heading for perfectly stable UI Arrow
  int8_t pitchDeg;    // Artificial Horizon Pitch
  int8_t rollDeg;     // Artificial Horizon Roll

  uint8_t ghostState;
  uint16_t ghostTimeTotal;
  uint16_t ghostTimeProgress;

  uint8_t lapState;
  uint32_t lapTimeMs;

  uint32_t uptimeMs;
};

static_assert(sizeof(TxPacket) == 26, "TxPacket layout changed; update both radio endpoints.");
static_assert(sizeof(RxPacket) == 43, "RxPacket layout changed; update both radio endpoints.");
static_assert(offsetof(TxPacket, buttons) == 7, "TxPacket command offset changed.");
static_assert(offsetof(TxPacket, tuneP_LF) == 8, "TxPacket line tuning offset changed.");
static_assert(offsetof(TxPacket, seq) == 18, "TxPacket sequence offset changed.");
static_assert(offsetof(RxPacket, distanceMm) == 9, "RxPacket distance offset changed.");
static_assert(offsetof(RxPacket, irBits) == 19, "RxPacket line sensor offset changed.");
static_assert(offsetof(RxPacket, ghostX) == 21, "RxPacket map offset changed.");
static_assert(offsetof(RxPacket, lapState) == 34, "RxPacket lap offset changed.");
static_assert(offsetof(RxPacket, uptimeMs) == 39, "RxPacket uptime offset changed.");

inline void initTxPacket(TxPacket &packet) {
  memset(&packet, 0, sizeof(packet));
  packet.magic = SCR_PACKET_MAGIC;
  packet.version = SCR_PACKET_VERSION;
  packet.tuneP_LF = 60; packet.tuneI_LF = 0; packet.tuneD_LF = 80; packet.speed_LF = 50;
  packet.tuneP_GP = 60; packet.tuneI_GP = 0; packet.tuneD_GP = 80; packet.speed_GP = 50;
  packet.shapeSizeCm = 40; packet.touchAmpx10 = 15;
}

inline void initRxPacket(RxPacket &packet) {
  memset(&packet, 0, sizeof(packet));
  packet.magic = SCR_PACKET_MAGIC;
  packet.version = SCR_PACKET_VERSION;
  for (uint8_t i=0; i<5; i++) packet.distanceMm[i] = SCR_INVALID_DISTANCE_MM;
}

inline bool isValidTxPacket(const TxPacket &packet) { return packet.magic == SCR_PACKET_MAGIC && packet.version == SCR_PACKET_VERSION; }
inline bool isValidRxPacket(const RxPacket &packet) { return packet.magic == SCR_PACKET_MAGIC && packet.version == SCR_PACKET_VERSION; }
