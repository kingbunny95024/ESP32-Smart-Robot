#pragma once

#include <Arduino.h>
#include "Packet.h"

bool radioBegin();
bool radioSendControl(const TxPacket &packet);
bool radioGetTelemetry(RxPacket &packet);
bool radioIsLinkFresh(uint16_t timeoutMs);
bool radioLastSendOk();
