#pragma once

#include "Sensors.h"

// Opportunistic Serial output only; never wait for UART space in the drive loop.
void modeDiagnosticsUpdate(const TxPacket& command, const RxPacket& telemetry,
                           const SensorSnapshot& sensors, bool linkFresh);
