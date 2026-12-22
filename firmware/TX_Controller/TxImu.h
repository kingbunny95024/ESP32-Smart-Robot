#pragma once
#include <Arduino.h>
#include "AttitudeMath.h"

namespace TxImu {
enum class State : uint8_t {
  Off, Starting, Missing, Unsupported, ConfigFault, Ready, Calibrating,
  Motion, AccelRange, TooFewSamples, SaveError, Saved, LevelSaved, TaskError, MountAngle
};
enum class Command : uint8_t { None, Calibrate, Level, Retry, Clear, Cancel };
struct Snapshot {
  State state=State::Off;
  uint8_t address=0,identity=0,progress=0;
  bool gyroSaved=false,levelSaved=false;
  uint32_t sampleAt=0;
  float accel[3]{},gyro[3]{},bias[3]{},temperature=0,norm=0;
  float roll=0,pitch=0,level[2]{};
  Attitude::Quat orientation;
  bool attitudeReady=false;
};
// TX-local only: never sends a robot calibration or motion command.
void enable(bool active);
bool request(Command command);
Snapshot snapshot();
const char* stateName(State state);
inline bool fresh(const Snapshot& s,uint32_t now) { return s.sampleAt && now-s.sampleAt<=250; }
}
