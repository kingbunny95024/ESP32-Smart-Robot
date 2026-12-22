#include "ModeDiagnostics.h"

#include <stdio.h>
#include "ShapeProtocol.h"

void modeDiagnosticsUpdate(const TxPacket& cmd, const RxPacket& t,
                           const SensorSnapshot& s, bool linkFresh) {
  static uint8_t previousMode = 0, previousState = 0, previousCommand = 0, row = 8;
  static uint32_t reportAt = 0;
  if (cmd.mode != MODE_LINE_OBSTACLE && cmd.mode != MODE_SHAPE_DRAWING &&
      cmd.mode != MODE_OBSTACLE_AVOID && cmd.mode != MODE_GHOST_PATH) {
    previousMode = 0; row = 8; return;
  }
  const uint32_t now = millis();
  if (cmd.mode != previousMode || t.ghostState != previousState ||
      cmd.buttons != previousCommand || (row == 8 && now - reportAt >= 2000)) {
    row = 0; reportAt = now;
    previousMode = cmd.mode; previousState = t.ghostState; previousCommand = cmd.buttons;
  }
  if (row == 8) return;
  char message[112];
  int length;
  if (row == 0) {
    length = snprintf(message, sizeof(message),
        "MODE wire=%u state=%u cmd=%02X link=%u joy=%d,%d LFpwm=%u shapeSpeed=%u\n",
        cmd.mode, t.ghostState, cmd.buttons, linkFresh, cmd.joyX, cmd.joyY,
        cmd.speed_LF, cmd.speed_GP);
  } else if (row == 1) {
    length = snprintf(message, sizeof(message),
        "ENC CH5=%u CH6=%u age=%lu ticks=%ld,%ld calibrated=%u\n",
        (s.encoderReadyMask & 1) != 0, (s.encoderReadyMask & 2) != 0,
        static_cast<unsigned long>(now - s.encoderSampleAt),
        static_cast<long>(s.leftEncoderTicks), static_cast<long>(s.rightEncoderTicks),
        (t.flags & SHAPE_FLAG_CALIBRATED) != 0);
  } else if (row == 2) {
    length = snprintf(message, sizeof(message), "IMU ready=%u age=%lu IR ready=%u raw=%02X\n",
        s.imuReady, static_cast<unsigned long>(now - s.imuSampleAt), s.lineReady, s.lineBits);
  } else {
    const uint8_t index = row - 3;
    length = snprintf(message, sizeof(message),
        "TOF CH%u raw=%u mm=%u valid=%u status=%u age=%lu\n", index,
        s.tofRawMm[index], s.distanceMm[index], (s.tofValidMask & (1U << index)) != 0,
        s.tofRangeStatus[index], static_cast<unsigned long>(now - s.tofSampleAt[index]));
  }
  if (length <= 0 || length >= static_cast<int>(sizeof(message))) { ++row; return; }
  if (Serial.availableForWrite() < length) return;
  Serial.write(reinterpret_cast<const uint8_t*>(message), length);
  ++row;
}
