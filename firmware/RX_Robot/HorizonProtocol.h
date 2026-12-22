#pragma once
#include "Packet.h"
#include "AttitudeMath.h"

// Mode-scoped overlay: keep the existing 43-byte radio contract unchanged.
constexpr uint8_t HORIZON_SIGNATURE = 0xA9, HORIZON_TELEMETRY = 0xD0;
constexpr uint8_t HORIZON_SPEED_TRIAL = 1;
enum HorizonTrial : uint8_t { HORIZON_TRIAL_IDLE, HORIZON_TRIAL_ZEROING, HORIZON_TRIAL_RUNNING,
  HORIZON_TRIAL_EXPIRED, HORIZON_TRIAL_RETRY, HORIZON_TRIAL_WAIT };
inline const char* horizonTrialName(uint8_t state) {
  const char* const names[]={"READY", "KEEP STILL", "RUNNING", "3s COMPLETE", "RETRY AT REST", "SENSOR WAIT"};
  return state<=HORIZON_TRIAL_WAIT ? names[state] : "--";
}
enum HorizonFlags : uint8_t {
  HORIZON_ATTITUDE = 1, HORIZON_WHEELS = 2, HORIZON_CALIBRATED = 4,
  HORIZON_STILL = 8, HORIZON_CLIPPED = 16, HORIZON_ARMED = 32,
  HORIZON_YAW_ALIGNED = 64, HORIZON_RANGES = 128
};
// User's independent wheel test: motor-order telemetry is reversed relative
// to physical left/right. This changes only Horizon labels and animation.
constexpr uint8_t HORIZON_LEFT_MOTOR = 1, HORIZON_RIGHT_MOTOR = 0;
constexpr uint16_t HORIZON_RANGE_UNKNOWN = 65535;
inline bool horizonHasMotion(const RxPacket& t) { return !(t.ghostState&HORIZON_RANGES); }
inline uint16_t horizonRange(const RxPacket& t,uint8_t i) {
  if (!(t.ghostState&HORIZON_RANGES) || i>=5) return HORIZON_RANGE_UNKNOWN;
  switch (i) {
    case 0: return t.distanceMm[4];
    case 1: return static_cast<uint16_t>(t.ghostX);
    case 2: return static_cast<uint16_t>(t.ghostY);
    case 3: return static_cast<uint16_t>(t.headingDeg);
    default: return static_cast<uint16_t>(t.lapTimeMs);
  }
}
inline uint8_t horizonRangeMask(const RxPacket& t) { return (t.ghostState&HORIZON_RANGES) ? (t.lapTimeMs>>16)&31 : 0; }
inline uint8_t horizonNoEchoMask(const RxPacket& t) { return (t.ghostState&HORIZON_RANGES) ? (t.lapTimeMs>>21)&31 : 0; }
inline int16_t horizonSigned(uint16_t value) {
  return value <= 32767 ? static_cast<int16_t>(value) : static_cast<int16_t>(static_cast<int32_t>(value)-65536);
}
inline Attitude::Quat horizonQuaternion(const RxPacket& t) {
  return Attitude::normalized({horizonSigned(t.distanceMm[0])/16384.0f,
    horizonSigned(t.distanceMm[1])/16384.0f, horizonSigned(t.distanceMm[2])/16384.0f,
    horizonSigned(t.distanceMm[3])/16384.0f});
}
