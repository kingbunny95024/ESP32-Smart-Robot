#ifndef SCR_MOTION_CONTROL_PROTOCOL_H
#define SCR_MOTION_CONTROL_PROTOCOL_H
#include "Packet.h"

namespace MotionControl {
// New markers fail closed when only one endpoint has been upgraded.
constexpr uint8_t signature=0xD8, telemetry=0xD9;
constexpr uint8_t imuValid=1, arm=2, joystick=4;
constexpr uint32_t commandTimeoutMs=160, neutralTimeMs=400;
constexpr int maxCommand=60; // Commissioning limit, independent of other modes.
enum class State : uint8_t { Stopped, Ready, Armed, Fault, Joystick };
inline uint16_t challenge(const TxPacket& p) {
  return static_cast<uint16_t>(p.tuneP_GP)|(static_cast<uint16_t>(p.tuneI_GP)<<8);
}
inline void challenge(TxPacket& p,uint16_t token) {
  p.tuneP_GP=token&255; p.tuneI_GP=token>>8;
}
inline bool neutral(const TxPacket& p) { return p.joyX==0 && p.joyY==0; }
inline bool valid(const TxPacket& p) {
  return p.mode==MODE_MOTION_CONTROL && p.touchAmpx10==signature &&
    !(p.buttons&~(imuValid|arm|joystick)) &&
    !((p.buttons&arm) && (!(p.buttons&imuValid) || (p.buttons&joystick))) &&
    p.joyX>=-maxCommand && p.joyX<=maxCommand && p.joyY>=-maxCommand && p.joyY<=maxCommand;
}
}
#endif
