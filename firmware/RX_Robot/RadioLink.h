#pragma once

#include <Arduino.h>

#include "Packet.h"

bool radioLinkBegin();
bool radioLinkReadCommand(TxPacket& command, uint32_t& ageMs);
void radioLinkSendTelemetry(const RxPacket& snapshot, uint8_t activeMode,
                            bool linkFresh);
