#pragma once

#include <Arduino.h>

void batteryBegin();
uint16_t readTxBatteryMv();
uint8_t batteryPercentFromMv(uint16_t millivolts);
