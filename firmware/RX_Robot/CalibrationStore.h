#pragma once
#include "CalibrationData.h"

namespace CalibrationStore {
enum class Status : uint8_t { Idle, Saving, Saved, Error };
bool begin();
const CalibrationData& current();
bool save(CalibrationData data);
void poll();
Status status();
}
