#pragma once
#include <stdint.h>

// Mode 12 is the fourth enabled menu entry; existing radio IDs stay unchanged.
// TX: tuneP_GP=shape, speed_GP=mm/s, shapeSizeCm=path span, touchAmpx10=signature.
// RX: ghostX/Y=odometry mm, headingDeg=encoder heading, ghostState=state,
// ghostTimeTotal=latched size cm, ghostTimeProgress=0..1000, lapState=shape.
// In this mode only: pitchDeg=measured faster-wheel speed/2, rollDeg=cruise speed/2.
constexpr uint8_t SHAPE_SIGNATURE = 0xB4;
constexpr uint8_t SHAPE_FLAG_CALIBRATED = 1U << 5;
constexpr uint8_t SHAPE_MAX_SIZE_CM = 150;
constexpr uint8_t SHAPE_MIN_SPEED = 60;
constexpr uint8_t SHAPE_MAX_SPEED = 180;
enum ShapeKind : uint8_t { SHAPE_SQUARE, SHAPE_CIRCLE, SHAPE_TRIANGLE,
  SHAPE_EIGHT, SHAPE_HEXAGON, SHAPE_STAR, SHAPE_COUNT };
enum ShapeCommand : uint8_t { SHAPE_CMD_NONE, SHAPE_CMD_START = 0x41,
  SHAPE_CMD_STOP, SHAPE_CMD_CALIBRATE };
enum ShapeState : uint8_t { SHAPE_MANUAL, SHAPE_CALIBRATING, SHAPE_RUNNING,
  SHAPE_SETTLING, SHAPE_DONE, SHAPE_STOPPED, SHAPE_SENSOR_FAULT,
  SHAPE_STALLED, SHAPE_TIMEOUT, SHAPE_BOUNDARY, SHAPE_NEEDS_CALIBRATION,
  SHAPE_OBSTACLE, SHAPE_TOF_FAULT, SHAPE_TOF_PAUSED };
inline bool shapeMoving(uint8_t state) {
  return state == SHAPE_CALIBRATING || state == SHAPE_RUNNING || state == SHAPE_SETTLING || state == SHAPE_TOF_PAUSED;
}
inline bool shapeFault(uint8_t state) { return state >= SHAPE_SENSOR_FAULT && state <= SHAPE_TOF_FAULT; }
inline uint8_t shapeMinimumSize(uint8_t shape) { return shape == SHAPE_EIGHT ? 60 : 30; }
inline const char* shapeName(uint8_t shape) {
  switch (shape) {
    case SHAPE_SQUARE: return "SQUARE";
    case SHAPE_CIRCLE: return "CIRCLE";
    case SHAPE_TRIANGLE: return "TRIANGLE";
    case SHAPE_EIGHT: return "FIGURE 8";
    case SHAPE_HEXAGON: return "HEXAGON";
    case SHAPE_STAR: return "STAR";
    default: return "--";
  }
}
